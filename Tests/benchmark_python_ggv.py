"""Experimental full-MBD quasi-steady GGV boundary search.

Accelerations are resolved along/across horizontal travel, not the tilted body.
At each frozen speed, SOC and curvature: body velocity and wheel/driveline speeds
scale at ax/V, world yaw rate scales at ax/V, and suspension/tire-relaxation/motor
actuator/polarization states equilibrate. This is an instantaneous quasi-steady
closure, not a trajectory with all state derivatives zero. It retains compiled
MBD loads, rotational inertia, tire forces and discrete friction modes.

Results are local radial optima of the audited configuration and selected branch.
Missing/failed directions remain gaps. Search caps are not vehicle limits. No
symmetry, ellipse fitting, interpolation across gaps or hardware calibration is
implied. Standstill and cold-start reachability require separate models/checks.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import time
from pathlib import Path

import numpy as np
from benchmark_python_operating_points import (
    OUTPUTS,
    SHAFTS,
    CornerTrim,
    System,
    check_layout,
    locked,
    update_mode,
    yaw_rates,
)
from scipy.optimize import minimize, root

LOADS = ['Fz_FL', 'Fz_FR', 'Fz_RL', 'Fz_RR']
DEFAULT_HANDWHEEL = np.deg2rad(120.)


def commands(z):
    """A signed pedal selects mutually exclusive propulsion or mechanical braking."""
    return dict(acceleratorPedalCommand=float(max(z[49], 0.)),
                brakePedalCommand=float(max(-z[49], 0.)),
                steeringAngleCommand=float(z[50]))


def acceleration_targets(state, speed, ax, yaw_rate):
    """Constant-curvature, constant-sideslip instantaneous kinematic derivatives."""
    growth = ax/speed
    qdot = yaw_rates(state[2:5], yaw_rate)
    qddot = ((yaw_rates(state[2:5]+1e-5*qdot, yaw_rate)
              - yaw_rates(state[2:5]-1e-5*qdot, yaw_rate))/2e-5 + growth*qdot)
    acceleration = np.cross([0., 0., yaw_rate], state[11:14])+growth*state[11:14]
    return qdot, qddot, acceleration


def path_accelerations(state, derivative):
    vx, vy = state[11:13]
    speed = np.hypot(vx, vy)
    return np.array([vx*derivative[11]+vy*derivative[12],
                     vx*derivative[12]-vy*derivative[11]])/speed


class GGVTrim(CornerTrim):
    """Solve at specified acceleration, then maximize radius on a G-G ray."""

    def __init__(self, point, speed, budget, max_handwheel=DEFAULT_HANDWHEEL):
        super().__init__(point, speed, budget)
        self.max_handwheel = max_handwheel
        self.max_motor_rpm = point.read(['pVehicle.motor.rpm_max_peak'])['pVehicle.motor.rpm_max_peak']
        self.max_drive_power = point.read(['pVehicle.controller.P_max_mot'])['pVehicle.controller.P_max_mot']

    def begin(self):
        self.calls = 0
        self.started = time.perf_counter()
        self.is_locked = locked(self.point)
        self._jacobian_point = None
        if not self.is_locked:
            out = self.point.read(['driveline.differential.dw', 'driveline.differential.T_lock'])
            slip = out['driveline.differential.dw']
            self.slip_direction = float(np.sign(slip) if abs(slip) > 1e-8
                                        else -np.sign(out['driveline.differential.T_lock']))

    def residual(self, y):
        self.calls += 1
        if time.perf_counter()-self.started > self.budget:
            raise TimeoutError('GGV solve wall budget exceeded')
        z = y*self.scale
        x, rate = z[:49], z[51]
        raw = self.point.rhs(0., x, commands(z))
        out = self.point.read(OUTPUTS+SHAFTS)
        f = raw.copy()
        qdot, qddot, acceleration = acceleration_targets(x, self.speed, self.ax, rate)
        f[2:5] -= qdot
        f[5:8] -= qddot
        f[11:14] -= acceleration
        # Wheel spin and relative shaft spin accelerate at fixed slip/curvature.
        for i in (17, 23, 29, 35, 41, 43):
            f[i] -= self.ax/self.speed*x[i]
        for i in (0, 4, 8, 9, 16, 22, 28, 40, 44, 45):
            f[i] = x[i]-self.reference[i]
        f[34], f[42] = (out[n] for n in SHAFTS)
        if self.is_locked:
            f[41] = x[41]
        return np.r_[f, np.linalg.norm(x[11:13])-self.speed,
                     path_accelerations(x, raw)[1]-self.ay, x[7]-qdot[2]]

    def describe(self, z, residual, success):
        raw = self.point.rhs(0., z[:49], commands(z))
        out = self.point.read(OUTPUTS+['motor.motor.rpm', 'vcu.P_req', 'motor.P_mech'])
        torque, capacity, slip = (out['driveline.differential.'+n]
                                  for n in ('T_lock', 'capacity', 'dw'))
        mode_valid = ((abs(torque) <= capacity+1e-5 and abs(slip) < 1e-6) if self.is_locked
                      else torque*slip <= 1e-8 and abs(abs(torque)-.85*capacity) < 1e-4)
        equation_valid = bool(max(abs(residual)) < 1e-6)
        physical = bool(mode_valid and abs(z[49]) <= 1+1e-7
                        and min(z[i] for i in (17, 23, 29, 35)) >= -1e-6
                        and z[11] > 0 and min(out[n] for n in LOADS) >= -1e-5
                        and abs(z[50]) <= self.max_handwheel+1e-7
                        and abs(out['motor.motor.rpm']) <= self.max_motor_rpm+1e-3)
        return dict(ax=float(self.ax), ay=float(self.ay),
                    actual_accelerations=path_accelerations(z[:49], raw).tolist(),
                    speed=self.speed, wall_s=time.perf_counter()-self.started,
                    evaluations=self.calls, solver_success=bool(success),
                    residual_max=float(max(abs(residual))), equation_valid=equation_valid,
                    locked=self.is_locked, mode_valid=bool(mode_valid),
                    accepted=equation_valid and physical, commands=commands(z),
                    outputs=out, state=z.tolist())

    def activate_brakes(self, seed):
        """Establish forward-sliding brake modes before a braking branch solve."""
        trial = seed.copy()
        trial[49] = -.01
        self.point.rhs(0., trial[:49], commands(trial))
        update_mode(self.point)

    def solve_point(self, seed, ax, ay):
        self.ax, self.ay = ax, ay
        if ax < 0 and seed[49] >= 0:
            self.activate_brakes(seed)
        self.begin()
        result, residual, failures = None, np.full(52, np.inf), []
        # Retry both pedal sides across the command dead zone. Tire scrub can
        # require positive drive even with a negative acceleration target.
        for pedal in ([seed[49], -.05, .05] if ax < 0 else [seed[49]]):
            branch_seed = seed.copy()
            branch_seed[49] = pedal
            try:
                trial = root(self.residual, branch_seed/self.scale, jac=self.jacobian,
                              options={'xtol': 1e-10, 'maxfev': 350})
                trial_residual = self.residual(trial.x)
                if max(abs(trial_residual)) < max(abs(residual)):
                    result, residual = trial, trial_residual
                if max(abs(residual)) < 1e-6:
                    break
            except TimeoutError:
                raise
            except Exception as error:
                failures.append(str(error))
        if result is None:
            raise RuntimeError('; '.join(failures))
        z = result.x*self.scale
        row = self.describe(z, residual, result.success)
        row['seed_failures'] = failures
        return z, row

    def ray_residual(self, y):
        self.ax, self.ay = y[52]*10*self.direction
        return self.residual(y[:52])

    def ray_constraints(self, y):
        equations = self.ray_residual(y)
        z = y[:52]*self.scale
        out = self.point.read(LOADS+['motor.motor.rpm', 'driveline.differential.dw'])
        loads = np.array([out[n] for n in LOADS])/1000.
        constraints = np.r_[loads, z[[17, 23, 29, 35]]/100., z[11]/self.speed,
                            (self.max_motor_rpm-out['motor.motor.rpm'])/1000.]
        if not self.is_locked:
            constraints = np.r_[constraints, self.slip_direction*out['driveline.differential.dw']/10.]
        return equations, constraints

    def ray_jacobian(self, y):
        # Both constraint Jacobians share the same expensive compiled evaluations.
        if self._jacobian_point is not None and np.array_equal(y, self._jacobian_point):
            return self._equation_jacobian
        base, inequalities = self.ray_constraints(y)
        result = np.empty((52, 53))
        inequality_jacobian = np.empty((len(inequalities), 53))
        for k in range(53):
            shifted = y.copy()
            # Differentiate inward at full throttle: outside [0,1] the actual
            # pedal is clipped, producing a false zero sensitivity.
            step = -1e-5 if k == 49 and y[k] >= 10-1e-4 else 1e-5
            shifted[k] += step
            equations, limits = self.ray_constraints(shifted)
            result[:, k] = (equations-base)/step
            inequality_jacobian[:, k] = (limits-inequalities)/step
        self._jacobian_point = y.copy()
        self._equation_jacobian = result
        self._inequality_jacobian = inequality_jacobian
        return result

    def ray_loads(self, y):
        return self.ray_constraints(y)[1]

    def ray_limit_jacobian(self, y):
        self.ray_jacobian(y)
        return self._inequality_jacobian

    def maximize(self, seed, radius, direction, cap):
        self.direction = np.asarray(direction)
        self.point.rhs(0., seed[:49], commands(seed))
        slip = self.point.read(['driveline.differential.dw'])['driveline.differential.dw']
        torque = self.point.read(['driveline.differential.T_lock'])['driveline.differential.T_lock']
        self.slip_direction = float(np.sign(slip) if abs(slip) > 1e-8 else -np.sign(torque))
        self.begin()
        y = np.r_[seed/self.scale, radius/10]
        bounds = [(None, None)]*53
        bounds[49] = (-10., 10.)  # signed physical pedal [-1,1], scale=0.1
        bounds[50] = (-self.max_handwheel/self.scale[50], self.max_handwheel/self.scale[50])
        bounds[52] = (0., cap/10.)
        gradient = np.zeros(53)
        gradient[52] = -1
        result = minimize(lambda v: -v[52], y, jac=lambda v: gradient,
                          method='SLSQP', bounds=bounds,
                          constraints=[dict(type='eq', fun=self.ray_residual, jac=self.ray_jacobian),
                                       dict(type='ineq', fun=self.ray_loads, jac=self.ray_limit_jacobian)],
                          options={'maxiter': 80, 'ftol': 1e-9, 'eps': 1e-5})
        z = result.x[:52]*self.scale
        residual = self.ray_residual(result.x)
        row = self.describe(z, residual, result.success)
        radius = float(result.x[52]*10)
        row.update(radius=radius, optimizer_message=result.message,
                   boundary_kind='unresolved', boundary_verified=False)
        if row['accepted']:
            if radius >= cap-1e-4:
                row['boundary_kind'] = 'search_cap'
            elif not self.is_locked and abs(row['outputs']['driveline.differential.dw']) < 1e-5:
                row['boundary_kind'] = 'friction_transition'
            elif abs(row['outputs']['motor.motor.rpm']) >= self.max_motor_rpm-.01:
                row.update(boundary_kind='motor_speed_limit', boundary_verified=True)
            elif abs(z[50]) >= self.max_handwheel-1e-5:
                row.update(boundary_kind='handwheel_limit', boundary_verified=True)
            elif z[49] > 0 and abs(row['outputs']['vcu.P_req']-self.max_drive_power) < .1:
                row['boundary_kind'] = 'power_request_candidate'
            elif abs(z[49]) >= 1-1e-5:
                row.update(boundary_kind='pedal_limit', boundary_verified=True)
            elif min(z[i] for i in (17, 23, 29, 35)) < 1e-4:
                row.update(boundary_kind='wheel_lock_limit', boundary_verified=True)
            elif min(row['outputs'][n] for n in LOADS) < .01:
                row.update(boundary_kind='normal_load_limit', boundary_verified=True)
            else:
                row['boundary_kind'] = 'stationary_candidate'
        return z, row

    def check_local_maximum(self, z, radius, allow_plateau=False):
        """Trace both sides of the local equilibrium branch through a candidate peak."""
        self.begin()
        center = np.r_[z/self.scale, radius/10]
        jacobian = self.ray_jacobian(center)
        _, singular, vh = np.linalg.svd(jacobian, full_matrices=True)
        tangent = vh[-1]
        results = []
        for sign in (-1., 1.):
            offset = .04*sign

            def equations(y, offset=offset):
                return np.r_[self.ray_residual(y), np.dot(y-center, tangent)-offset]

            def derivative(y):
                return np.vstack([self.ray_jacobian(y), tangent])

            result = root(equations, center+offset*tangent, jac=derivative,
                          options={'xtol': 1e-10, 'maxfev': 200})
            residual = equations(result.x)
            validity = self.describe(result.x[:52]*self.scale, residual[:52], result.success)
            results.append(dict(radius=float(result.x[52]*10),
                                residual_max=float(max(abs(residual))),
                                accepted=validity['accepted'], solver_success=bool(result.success)))
        verified = all(r['accepted'] and r['residual_max'] < 1e-6
                       and (r['radius'] <= radius+1e-7 if allow_plateau else r['radius'] < radius-1e-7)
                       for r in results)
        self.ray_residual(center)
        return dict(verified=verified, neighbors=results, jacobian_smallest_singular=float(singular[-1]),
                    radial_tangent=float(tangent[-1]), wall_s=time.perf_counter()-self.started)


    def check_active_bound(self, z, radius, kind):
        """Check that increasing radius points outside an active operating bound."""
        self.begin()
        center = np.r_[z/self.scale, radius/10]
        jacobian = self.ray_jacobian(center)
        _, _, vh = np.linalg.svd(jacobian, full_matrices=True)
        tangent = vh[-1]
        if kind == 'pedal_limit':
            outward = np.sign(z[49])*tangent[49]*self.scale[49]
        elif kind == 'handwheel_limit':
            outward = np.sign(z[50])*tangent[50]*self.scale[50]
        else:
            constraints = self.ray_loads(center)
            index = (9 if kind == 'motor_speed_limit' else
                     int(np.argmin(constraints[:4])) if kind == 'normal_load_limit' else
                     4+int(np.argmin(constraints[4:8])))
            outward = -float(self._inequality_jacobian[index]@tangent)
        slope = float(tangent[52]*10/outward) if abs(outward) > 1e-10 else 0.
        self.ray_residual(center)
        return dict(verified=bool(slope > 1e-5), outward_radius_slope=slope,
                    wall_s=time.perf_counter()-self.started)


def run_ray(system, speed, angle, origin, budget, cap, max_handwheel=DEFAULT_HANDWHEEL,
            continuation_radius=6.):
    """Independent mode history per ray; never reflect another turn direction."""
    direction = np.array([np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))])
    direction[abs(direction) < 1e-12] = 0.
    record = dict(speed=speed, angle_degrees=angle, direction=direction.tolist(), attempts=[],
                  boundary=None, release_states=[])
    started = time.perf_counter()
    with system.initialize(start_values={'initialVel': speed}) as point:
        trim = GGVTrim(point, speed, budget, max_handwheel)
        z = np.array(origin)
        radius, step = 0., min(2., .1*speed**2)
        minimum_step = min(.125, .005*speed**2)
        while radius < cap and (radius < continuation_radius or (direction[0] < 0 and z[49] >= 0)):
            target = (min(cap, radius+step, continuation_radius) if radius < continuation_radius
                      else min(cap, radius+step))
            try:
                trial, row = trim.solve_point(z, *(target*direction))
                record['attempts'].append(row)
                if (row['locked'] and not row['mode_valid']
                        and abs(row['outputs']['driveline.differential.T_lock'])
                        > row['outputs']['driveline.differential.capacity']):
                    # Even a failed locked root may seed the sliding branch.
                    # Only the subsequent converged, physical solve is accepted.
                    record['release_states'].append(trial.tolist())
                    point.rhs(0., trial[:49], commands(trial))
                    update_mode(point)
                    trial, row = trim.solve_point(trial, *(target*direction))
                    record['attempts'].append(row)
                if not row['accepted']:
                    step /= 2
                    if step < minimum_step:
                        break
                    continue
                z, radius = trial, target
                # Commit the sliding mode, not just the breakaway start flag,
                # before continuing to another operating point.
                point.rhs(0., z[:49], commands(z))
                update_mode(point)
                step = min(2., step*1.5)
            except Exception as error:
                record['attempts'].append(dict(error=str(error), target_radius=target))
                break
        if radius >= 0:
            stage_step = 4.
            for _ in range(24):
                try:
                    # Advance the numerical radius ceiling in small stages. A
                    # single unconstrained leap can take the MBD assembly solve
                    # outside its configuration domain before line search starts.
                    stage_cap = min(cap, radius+stage_step)
                    trial, row = trim.maximize(z, radius, direction, stage_cap)
                    record['attempts'].append(row)
                    if row['boundary_kind'] == 'search_cap' and stage_cap < cap:
                        z, radius = trial, row['radius']
                        point.rhs(0., z[:49], commands(z))
                        update_mode(point)
                        continue
                    if row['equation_valid'] and row['locked'] and not row['mode_valid']:
                        record['release_states'].append(trial.tolist())
                        point.rhs(0., trial[:49], commands(trial))
                        update_mode(point)
                        z, radius = trial, row['radius']
                        continue
                    if not row['accepted'] and stage_step > .5:
                        stage_step /= 2
                        point.rhs(0., z[:49], commands(z))
                        continue
                    if row['boundary_kind'] == 'friction_transition':
                        # A zero-slip solution with torque below static capacity
                        # admits the locked branch. Initialize that discrete mode
                        # afresh instead of importing unexported pre(mode) history.
                        # This enumerates equilibria; it does not prove reachability.
                        trial[41] = 0.
                        point.close()
                        point.initialize(start_values={'initialVel': speed})
                        if trial[49] < 0:
                            trim.activate_brakes(trial)
                        trial, locked_row = trim.solve_point(trial, row['ax'], row['ay'])
                        record['attempts'].append(locked_row)
                        if not locked_row['accepted'] or not locked_row['locked']:
                            raise RuntimeError('Zero-slip point has no verified locked branch')
                        z, radius = trial, row['radius']
                        continue
                    if row['boundary_kind'] in ('stationary_candidate', 'power_request_candidate'):
                        plateau = row['boundary_kind'] == 'power_request_candidate'
                        check = trim.check_local_maximum(trial, row['radius'], allow_plateau=plateau)
                        row['local_maximum_check'] = check
                        if check['verified']:
                            row.update(boundary_kind='power_request_limit' if plateau else 'local_stationary_maximum',
                                       boundary_verified=True)
                    elif row['boundary_verified']:
                        check = trim.check_active_bound(trial, row['radius'], row['boundary_kind'])
                        row['active_bound_check'] = check
                        row['boundary_verified'] = check['verified']
                    record['boundary'] = row
                    break
                except Exception as error:
                    record['attempts'].append(dict(error=str(error), stage='boundary'))
                    if stage_step > .5:
                        stage_step /= 2
                        try:
                            point.rhs(0., z[:49], commands(z))
                            continue
                        except Exception as restore_error:
                            record['attempts'].append(dict(error=str(restore_error), stage='restore_seed'))
                    break
        record['last_continuation_point'] = dict(radius=radius, state=z.tolist())
    record['wall_s'] = time.perf_counter()-started
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--system', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--speeds', type=float, nargs='+',
                        default=[1., 2.5, 5., 10., 15., 20., 25., 30., 35., 40., 41., 41.5])
    parser.add_argument('--angles', type=float, nargs='+', default=list(np.arange(0., 360., 22.5)))
    parser.add_argument('--budget', type=float, default=20.)
    parser.add_argument('--continuation-radius', type=float, default=6.,
                        help='Continue in acceleration before optimization; larger values can resolve mode changes')
    parser.add_argument('--resume-report', type=Path, help='Reuse verified rays from the identical binary and operating bounds')
    parser.add_argument('--acceleration-cap', type=float, default=40.)
    parser.add_argument('--max-handwheel-deg', type=float, default=120.,
                        help='Operational bound; default matches Drivers.Internal.Maneuver')
    args = parser.parse_args()
    if any(not np.isfinite(v) or v <= 0 for v in args.speeds):
        parser.error('Positive speeds required; this tire model does not represent standstill contact')
    if any(not np.isfinite(v) or v <= 0 for v in
           (args.budget, args.acceleration_cap, args.continuation_radius, args.max_handwheel_deg)):
        parser.error('Budgets and operating/search limits must be finite and positive')
    if any(not np.isfinite(a) or not 0 <= a < 360 for a in args.angles):
        parser.error('Directions must be finite angles in [0, 360) degrees')
    args.output.mkdir(parents=True, exist_ok=False)
    system = System(args.system)
    check_layout(system)
    prior_bytes = args.resume_report.read_bytes() if args.resume_report else None
    prior = json.loads(prior_bytes) if prior_bytes is not None else None
    if prior is not None and (prior['fmu_sha256'] != system.metadata['files']['model.fmu']
                              or prior['arguments']['acceleration_cap'] != args.acceleration_cap
                              or prior['arguments']['max_handwheel_deg'] != args.max_handwheel_deg):
        raise ValueError('Resume requires the same binary and physical/search bounds')
    prior_rays = {(r['speed'], r['angle_degrees']): r for r in prior['rays']} if prior else {}
    report = dict(scope=__doc__, source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  dependency_sha256=hashlib.sha256(Path(__file__).with_name(
                      'benchmark_python_operating_points.py').read_bytes()).hexdigest(),
                  fmu_sha256=system.metadata['files']['model.fmu'],
                  manifest_sha256=hashlib.sha256((args.system/'system.json').read_bytes()).hexdigest(),
                  arguments={**vars(args), 'system': str(args.system), 'output': str(args.output),
                             'resume_report': str(args.resume_report) if args.resume_report else None},
                  origins=[], rays=[])
    if prior is not None:
        report['prior_report_sha256'] = hashlib.sha256(prior_bytes).hexdigest()
        report['prior_source_sha256'] = prior['source_sha256']
    previous_origin = None
    started = time.perf_counter()
    for speed in args.speeds:
        try:
            with system.initialize(start_values={'initialVel': speed}) as point:
                calibration = point.read(['pVehicle.driveline.differential.slidingFrictionRatio',
                                          'pVehicle.driveline.differential.slidingFrictionShape[1,2]'])
                if list(calibration.values()) != [.85, 1.]:
                    raise ValueError('Requires unchanged flat reference friction')
                trim = GGVTrim(point, speed, args.budget, np.deg2rad(args.max_handwheel_deg))
                cached = next((r for r in (prior or {}).get('origins', [])
                               if r.get('accepted') and r['speed'] == speed), None)
                seed = (np.array(cached['state']) if cached else previous_origin.copy()
                        if previous_origin is not None else np.r_[point.initial_state, .06, 0., 0.])
                origin, row = trim.solve_point(seed, 0., 0.)
                report['origins'].append(row)
                if not row['accepted']:
                    raise RuntimeError('Origin solve did not find a feasible zero-acceleration point')
                previous_origin = origin.copy()
            for angle in args.angles:
                old = prior_rays.get((speed, angle))
                if old and (old['boundary'] or {}).get('boundary_verified'):
                    ray = dict(old, reused=True)
                else:
                    ray = run_ray(system, speed, angle, origin, args.budget, args.acceleration_cap,
                                  np.deg2rad(args.max_handwheel_deg), args.continuation_radius)
                    if old:
                        ray['previous_attempt'] = old
                report['rays'].append(ray)
                boundary = ray['boundary'] or {}
                print(json.dumps(dict(speed=speed, angle=angle, radius=boundary.get('radius'),
                                      kind=boundary.get('boundary_kind'),
                                      verified=boundary.get('boundary_verified', False),
                                      wall_s=ray['wall_s'])), flush=True)
                report['wall_s'] = time.perf_counter()-started
                (args.output/'report.tmp').write_text(json.dumps(report, indent=2)+'\n')
                (args.output/'report.tmp').replace(args.output/'report.json')
        except Exception as error:
            report['origins'].append(dict(speed=speed, error=str(error)))
            print(f'Speed {speed}: {error}', flush=True)
        report['wall_s'] = time.perf_counter()-started
        (args.output/'report.tmp').write_text(json.dumps(report, indent=2)+'\n')
        (args.output/'report.tmp').replace(args.output/'report.json')


if __name__ == '__main__':
    main()
