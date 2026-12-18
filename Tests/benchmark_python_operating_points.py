"""Experimental constant-speed cornering trim using the exported full MBD FMU.

This is a feasibility benchmark, not a GGV/YMD generator. It supports only the
49-state, XYZ-angle, flat-road, rotor-enabled plate-differential export audited
here. It preserves the default flat 0.85 sliding/static friction calibration.
The solve fixes SOC, equilibrates battery polarization, allows cyclic motion,
and enforces constant world-vertical yaw rate. Nonzero longitudinal acceleration
and nonzero yaw acceleration need different quasi-steady constraints.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import sys
import time
from ctypes import POINTER, c_double
from pathlib import Path

import numpy as np
from fmpy import extract, instantiate_fmu, simulate_fmu
from scipy.optimize import least_squares, root

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'Tools'))
from python_system import System

OUTPUTS = ['velX', 'velY', 'accX', 'accY', 'yawVel', 'Fz_FL', 'Fz_FR', 'Fz_RL', 'Fz_RR',
           'driveline.differential.T_lock', 'driveline.differential.capacity',
           'driveline.differential.dw']
SHAFTS = [f'der(driveline.{side}Halfshaft.compliance.phi_rel)' for side in ('left', 'right')]
LOCKED = 'driveline.differential.locked'


def yaw_rates(q, rate):
    """XYZ intrinsic angle rates for rotation about the fixed world Z axis."""
    a, b, _ = q
    return np.array([-np.cos(a)*np.tan(b), np.sin(a), np.cos(a)/np.cos(b)])*rate


def check_state_layout(state_names):
    """Reject any state ordering different from this experimental formulation."""
    expected = ['battery.battery.SOC_state', 'battery.battery.v_rc']
    for field in ('phi', 'phi_d', 'r_rel_a', 'v_rel_a'):
        expected += [f'chassis.cgFreeMotion.{field}[{i}]' for i in (1, 2, 3)]
    for axle in ('fr', 'rr'):
        for side in ('left', 'right'):
            prefix = f'chassis.{axle}AxleDW.{side}'
            expected += [prefix+'Tire.slipModel.u', prefix+'Tire.slipModel.v',
                         prefix+'Tire.wheelModel.hubAxis.phi', prefix+'Tire.wheelModel.hubAxis.w',
                         prefix+'WishboneUprightLoop.lowerJoint_i.phi',
                         prefix+'WishboneUprightLoop.lowerJoint_i.w']
    expected += ['chassis.spaceFrame.torsionalRevolute.phi', 'chassis.spaceFrame.torsionalRevolute.w',
                 'driveline.differential.clutch.phi_rel', 'driveline.differential.clutch.w_rel',
                 'driveline.leftHalfshaft.spatialRotor.phi', 'driveline.leftHalfshaft.spatialRotor.w',
                 'driveline.leftHalfshaft.transport.articulationAngle',
                 'driveline.rightHalfshaft.transport.articulationAngle',
                 'driverEnvironment.steeringPosition.phi', 'driverEnvironment.steeringPosition.w',
                 'motor.motor.tau_act']
    if tuple(expected) != tuple(state_names):
        raise ValueError('Unsupported state layout; derive and audit new trim constraints')


def check_layout(system):
    check_state_layout(system.state_names)
    config = system.metadata['configuration']
    if config.get('differential') != 'ClutchLSD':
        raise ValueError('This benchmark requires the plate-differential export')


def commands(z):
    return dict(acceleratorPedalCommand=float(z[49]), brakePedalCommand=0.,
                steeringAngleCommand=float(z[50]))


def update_mode(point):
    """Run FMI event iteration; do not write hidden discrete states."""
    point._fmu.enterEventMode()
    for _ in range(100):
        info = point._fmu.newDiscreteStates()
        if info[1] or info[4]:
            raise RuntimeError('Termination/scheduled events unsupported by this trim probe')
        if not info[0]:
            break
    else:
        raise RuntimeError('Discrete iteration failed')
    point._fmu.enterContinuousTimeMode()


def locked(point):
    return bool(point._fmu.getBoolean([point.variables[LOCKED].valueReference])[0])


class CornerTrim:
    def __init__(self, point, speed, budget):
        self.point, self.speed, self.budget = point, speed, budget
        self.reference = point.initial_state.copy()
        self.scale = np.ones(52)
        self.scale[[2, 3, 4, 18, 24, 30, 36, 38, 40, 42, 46]] = .05
        self.scale[[17, 23, 29, 35, 43]] = speed/.2045
        self.scale[[11, 12, 13]] = speed
        self.scale[[14, 15, 20, 21, 26, 27, 32, 33]] = .1
        self.scale[48] = 10
        self.scale[49:] = .1

    def residual(self, y):
        self.calls += 1
        if time.perf_counter()-self.started > self.budget:
            raise TimeoutError('Operating-point wall budget exceeded')
        z = y*self.scale
        x, rate = z[:49], z[51]
        f = self.point.rhs(0., x, commands(z))
        out = self.point.read(OUTPUTS+SHAFTS)
        qdot = yaw_rates(x[2:5], rate)
        qddot = (yaw_rates(x[2:5]+1e-5*qdot, rate)
                 - yaw_rates(x[2:5]-1e-5*qdot, rate))/2e-5
        f[2:5] -= qdot
        f[5:8] -= qddot
        f[11:14] -= np.cross([0, 0, rate], x[11:14])
        # SOC and phase/position gauges replace equations for cyclic motion.
        # Two remaining driveline phase freedoms determine halfshaft twists.
        for i in (0, 4, 8, 9, 16, 22, 28, 40, 44, 45):
            f[i] = x[i]-self.reference[i]
        f[34], f[42] = (out[n] for n in SHAFTS)
        if self.is_locked:
            f[41] = x[41]  # The locked acceleration equation is identically zero.
        return np.r_[f, out['velX']-self.speed, out['accY']-self.ay, x[7]-qdot[2]]

    def jacobian(self, y):
        base = self.residual(y)
        result = np.empty((52, 52))
        for k in range(52):
            shifted = y.copy()
            shifted[k] += 1e-4  # absolute scaled step avoids tiny relative perturbations
            result[:, k] = (self.residual(shifted)-base)/1e-4
        return result

    def solve(self, seed, ay, cold=False):
        self.ay, self.calls = ay, 0
        self.is_locked = locked(self.point)
        self.started = time.perf_counter()
        if cold:
            result = root(self.residual, seed/self.scale, method='hybr',
                          options={'eps': 1e-10, 'xtol': 1e-7, 'maxfev': 3000})
        else:
            result = least_squares(self.residual, seed/self.scale, jac=self.jacobian,
                                   x_scale='jac', max_nfev=100, ftol=1e-10,
                                   xtol=1e-10, gtol=1e-9)
        z = result.x*self.scale
        residual = self.residual(result.x)
        out = self.point.read(OUTPUTS)
        torque, capacity, slip = (out['driveline.differential.'+n]
                                  for n in ('T_lock', 'capacity', 'dw'))
        mode_valid = ((abs(torque) <= capacity+1e-5 and abs(slip) < 1e-6) if self.is_locked
                      else torque*slip <= 0 and abs(abs(torque)-.85*capacity) < 1e-4)
        accepted = bool(max(abs(residual)) < 1e-6 and mode_valid and 0 <= z[49] <= 1
                        and min(out[n] for n in ('Fz_FL', 'Fz_FR', 'Fz_RL', 'Fz_RR')) > 0)
        return z, dict(speed=self.speed, ay=ay, wall_s=time.perf_counter()-self.started,
                       evaluations=self.calls, solver_success=bool(result.success),
                       residual_max=float(max(abs(residual))), locked=self.is_locked,
                       mode_valid=bool(mode_valid), accepted=accepted,
                       commands=commands(z), outputs=out, state=z.tolist())


def validate(system, z, speed, release, perturbation, budget):
    """One-second event-aware transient; a local check, not a stability proof.

    FMI lacks checkpoint support here. Establish sliding via a separately solved
    over-capacity locked point before injecting the sliding state. Continuous
    state injection alone cannot reconstruct the friction state machine.
    """
    directory = extract(str(system.archive))
    instance = instantiate_fmu(directory, system.description, fmi_type='ModelExchange')
    enter, update = instance.enterContinuousTimeMode, instance.newDiscreteStates
    seeded = False
    expected_locked = release is None

    def restart_on_event():
        info = list(update())
        info[3] = True
        return tuple(info)

    def seed_state(x):
        values = np.ascontiguousarray(x)
        instance.setContinuousStates(values.ctypes.data_as(POINTER(c_double)), 49)
        dx = np.empty(49)
        instance.getDerivatives(dx.ctypes.data_as(POINTER(c_double)), 49)
        instance.enterEventMode()
        for _ in range(100):
            info = update()
            if info[1] or info[4]:
                raise RuntimeError('Unsupported event while injecting operating point')
            if not info[0]:
                break
        else:
            raise RuntimeError('Mode iteration failed')
        enter()

    def enter_and_seed():
        nonlocal seeded
        enter()
        if seeded:
            return
        seeded = True
        if release is not None:
            seed_state(release[:49])
        seed_state(z[:49])
        actual = bool(instance.getBoolean([system.variables[LOCKED].valueReference])[0])
        if actual != expected_locked:
            raise RuntimeError('Injected point has incorrect friction mode')
        if perturbation:
            x = z[:49].copy()
            x[29] += perturbation  # rear-left wheel angular speed, rad/s
            seed_state(x)

    instance.enterContinuousTimeMode = enter_and_seed
    instance.newDiscreteStates = restart_on_event
    started = time.perf_counter()
    try:
        result = simulate_fmu(directory, model_description=system.description, fmu_instance=instance,
                              fmi_type='ModelExchange', solver='CVode', start_time=0., stop_time=1.,
                              start_values={'initialVel': speed, **commands(z)},
                              output=OUTPUTS+[LOCKED], output_interval=.01,
                              relative_tolerance=1e-7, timeout=budget)
        row = dict(wall_s=time.perf_counter()-started, end_time=float(result['time'][-1]),
                   rear_left_speed_perturbation=perturbation,
                   initial={n: float(result[n][0]) for n in OUTPUTS+[LOCKED]},
                   final={n: float(result[n][-1]) for n in OUTPUTS+[LOCKED]},
                   ranges={n: float(np.ptp(result[n].astype(float))) for n in OUTPUTS+[LOCKED]})
        return row, result
    finally:
        instance.freeInstance()
        shutil.rmtree(directory)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--system', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--speeds', type=float, nargs='+', default=[10., 15., 20.])
    parser.add_argument('--ay', type=float, nargs='+', default=[0., .5, 1., 2., 4., 8., 12., 16.])
    parser.add_argument('--budget', type=float, default=20.)
    parser.add_argument('--validate-ay', type=float, nargs='*', default=[2., 8.])
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    system = System(args.system)
    check_layout(system)
    report = dict(scope=__doc__, system_manifest_sha256=hashlib.sha256(
        (args.system/'system.json').read_bytes()).hexdigest(),
        fmu_sha256=system.metadata['files']['model.fmu'],
        runner_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        arguments={**vars(args), 'system': str(args.system), 'output': str(args.output)},
        cases=[], validations=[])
    total_start = time.perf_counter()
    for speed in args.speeds:
        pending = []
        with system.initialize(start_values={'initialVel': speed}) as point:
            calibration = point.read(['pVehicle.driveline.differential.slidingFrictionRatio',
                                      'pVehicle.driveline.differential.slidingFrictionShape[1,2]'])
            if list(calibration.values()) != [.85, 1.]:
                raise ValueError('Benchmark requires unchanged flat reference friction')
            trim = CornerTrim(point, speed, args.budget)
            z = np.r_[point.initial_state, .06, 0., 0.]
            release = None
            for ay in args.ay:
                try:
                    z, row = trim.solve(z, ay, cold=ay == 0.)
                    report['cases'].append(row)
                    print(json.dumps({k: v for k, v in row.items() if k not in ('state', 'outputs')}), flush=True)
                    if row['residual_max'] < 1e-6 and row['locked'] and not row['mode_valid']:
                        release = z.copy()
                        point.rhs(0., z[:49], commands(z))
                        update_mode(point)
                        if locked(point):
                            raise RuntimeError('Over-capacity branch did not release')
                        z, row = trim.solve(z, ay)
                        report['cases'].append(row)
                        print(json.dumps({k: v for k, v in row.items() if k not in ('state', 'outputs')}), flush=True)
                    if not row['accepted']:
                        break  # Failure is not an envelope boundary.
                    if ay in args.validate_ay:
                        pending.append((ay, z.copy(), None if release is None else release.copy()))
                except Exception as error:
                    report['cases'].append(dict(speed=speed, ay=ay, accepted=False, error=str(error)))
                    break
        for ay, state, release_state in pending:
            for perturbation in (0., .01):
                try:
                    row, trace = validate(system, state, speed, release_state, perturbation, args.budget)
                    row.update(speed=speed, ay=ay)
                    report['validations'].append(row)
                    np.savez(args.output/f'transient-v{speed}-ay{ay}-p{perturbation}.npz', result=trace)
                    print(f"Validation v={speed}, ay={ay}, perturb={perturbation}: {row['wall_s']:.3f}s", flush=True)
                except Exception as error:
                    report['validations'].append(dict(speed=speed, ay=ay, perturbation=perturbation, error=str(error)))
        report['total_wall_s'] = time.perf_counter()-total_start
        (args.output/'report.json').write_text(json.dumps(report, indent=2)+'\n')


if __name__ == '__main__':
    main()
