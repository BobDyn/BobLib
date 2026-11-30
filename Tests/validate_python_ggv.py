"""Short event-aware MBD transients from selected quasi-steady GGV boundaries.

These are local consistency checks with constant commands. They do not establish
cold-start reachability, global stability, or a constant-acceleration trajectory.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import time
from ctypes import POINTER, c_double
from pathlib import Path

import numpy as np
from benchmark_python_ggv import LOADS, System, commands
from benchmark_python_operating_points import LOCKED, OUTPUTS
from fmpy import extract, instantiate_fmu, simulate_fmu

VELOCITY = [f'chassis.cgFreeMotion.v_rel_a[{i}]' for i in (1, 2)]
ACCELERATION = [f'der({name})' for name in VELOCITY]


def validate(system, ray, budget=20., tolerance=1e-7, speed_fraction=.05):
    target = ray['boundary']
    z = np.array(target['state'])
    expected_locked = target['locked']
    releases = [np.array(s) for s in ray['release_states']]
    speed = ray['speed']
    # Limit the expected speed change to 5%; also cap time at 0.1 s.
    horizon = min(.1, speed_fraction*speed/max(abs(target['ax']), .01))
    directory = extract(str(system.archive))
    instance = instantiate_fmu(directory, system.description, fmi_type='ModelExchange')
    enter, update = instance.enterContinuousTimeMode, instance.newDiscreteStates
    seeded = False

    def seed_state(state):
        values = np.ascontiguousarray(state[:49])
        inputs = commands(state)
        instance.setReal([system.variables[n].valueReference for n in inputs], list(inputs.values()))
        instance.setContinuousStates(values.ctypes.data_as(POINTER(c_double)), 49)
        dx = np.empty(49)
        instance.getDerivatives(dx.ctypes.data_as(POINTER(c_double)), 49)
        instance.enterEventMode()
        for _ in range(100):
            info = update()
            if info[1] or info[4]:
                raise RuntimeError('Unsupported event while initializing validation point')
            if not info[0]:
                break
        else:
            raise RuntimeError('Event iteration failed')
        enter()

    def enter_and_seed():
        nonlocal seeded
        enter()
        if seeded:
            return
        seeded = True
        if not expected_locked:
            if not releases:
                raise RuntimeError('Missing discrete release history for sliding point')
            # Replay solved branch points to establish forward/backward history,
            # including the breakaway point before jumping to the boundary.
            for attempt in ray['attempts']:
                is_release_seed = ('state' in attempt and any(
                    np.array_equal(attempt['state'], release) for release in releases))
                if attempt.get('equation_valid') or is_release_seed:
                    state = np.array(attempt['state'])
                    seed_state(state)
                    seed_state(state)
        seed_state(z)
        actual = bool(instance.getBoolean([system.variables[LOCKED].valueReference])[0])
        if actual != expected_locked:
            raise RuntimeError('Validation point has incorrect differential mode')

    def restart_on_event():
        info = list(update())
        info[3] = True
        return tuple(info)

    instance.enterContinuousTimeMode = enter_and_seed
    instance.newDiscreteStates = restart_on_event
    outputs = list(dict.fromkeys(OUTPUTS+[LOCKED, 'motor.motor.rpm']+VELOCITY+ACCELERATION))
    started = time.perf_counter()
    try:
        result = simulate_fmu(directory, model_description=system.description, fmu_instance=instance,
                              fmi_type='ModelExchange', solver='CVode', start_time=0., stop_time=horizon,
                              start_values={'initialVel': speed, **commands(z)},
                              output=outputs, output_interval=horizon/50,
                              relative_tolerance=tolerance, timeout=budget)
        velocity = np.array([result[n] for n in VELOCITY]).T
        acceleration = np.array([result[n] for n in ACCELERATION]).T
        speeds = np.linalg.norm(velocity, axis=1)
        ax = np.sum(velocity*acceleration, axis=1)/speeds
        ay = (velocity[:, 0]*acceleration[:, 1]-velocity[:, 1]*acceleration[:, 0])/speeds
        expected = np.array([target['ax'], target['ay']])
        initial_error = np.array([ax[0], ay[0]])-expected
        last_error = np.array([ax[-1], ay[-1]])-expected
        completed = bool(result['time'][-1] >= horizon-1e-10)
        rpm_limit = instance.getReal([system.variables['pVehicle.motor.rpm_max_peak'].valueReference])[0]
        minimum_load = float(min(np.min(result[n]) for n in LOADS))
        maximum_rpm = float(np.max(abs(result['motor.motor.rpm'])))
        row = dict(speed=speed, angle_degrees=ray['angle_degrees'], target=expected.tolist(),
                   horizon=horizon, end_time=float(result['time'][-1]), completed=completed,
                   wall_s=time.perf_counter()-started, initial_error=initial_error.tolist(),
                   endpoint_error=last_error.tolist(), initial_speed=float(speeds[0]),
                   final_speed=float(speeds[-1]), tolerance=tolerance,
                   requested_speed_fraction=speed_fraction,
                   min_normal_load=minimum_load, max_motor_rpm=maximum_rpm,
                   load_rpm_bounds_respected=bool(minimum_load >= -1e-5 and maximum_rpm <= rpm_limit+1e-3),
                   mode_changes=int(np.count_nonzero(np.diff(result[LOCKED].astype(int)))),
                   local_consistency=bool(completed and max(abs(initial_error)) < 1e-4
                                          and np.linalg.norm(last_error) < .05*max(1., np.linalg.norm(expected))))
        return row, result
    finally:
        instance.freeInstance()
        shutil.rmtree(directory)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--system', type=Path, required=True)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--speeds', type=float, nargs='+', default=[15.])
    parser.add_argument('--angles', type=float, nargs='+', default=[0., 45., 90., 135., 180., 270., 315.])
    parser.add_argument('--tolerance', type=float, default=1e-7)
    parser.add_argument('--speed-fraction', type=float, default=.05,
                        help='Expected fractional speed change defining the horizon (also capped at 0.1 s)')
    args = parser.parse_args()
    if not 0 < args.speed_fraction <= 1:
        parser.error('Speed fraction must be in (0, 1]')
    args.output.mkdir(parents=True, exist_ok=False)
    system = System(args.system)
    source_bytes = args.report.read_bytes()
    source = json.loads(source_bytes)
    if source['fmu_sha256'] != system.metadata['files']['model.fmu']:
        raise ValueError('Validation requires the same compiled binary as the map')
    report = dict(scope=__doc__, source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  fmu_sha256=system.metadata['files']['model.fmu'],
                  map_sha256=hashlib.sha256(source_bytes).hexdigest(), cases=[])
    for ray in source['rays']:
        if ray['speed'] not in args.speeds or ray['angle_degrees'] not in args.angles:
            continue
        if not (ray['boundary'] or {}).get('boundary_verified'):
            continue
        try:
            row, trace = validate(system, ray, tolerance=args.tolerance, speed_fraction=args.speed_fraction)
            np.savez(args.output/f"v{ray['speed']}-angle{ray['angle_degrees']}.npz", result=trace)
        except Exception as error:
            row = dict(speed=ray['speed'], angle_degrees=ray['angle_degrees'], error=str(error))
        report['cases'].append(row)
        print(json.dumps(row), flush=True)
        (args.output/'report.json').write_text(json.dumps(report, indent=2)+'\n')


if __name__ == '__main__':
    main()
