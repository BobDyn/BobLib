"""Compare native BobDIL replay traces with a matched full-equation reference.

Passing this recorded workload is a screen, not a worst-case timing guarantee.
The limits are the existing engineering screen from benchmark_full_vehicle_fmu.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from lite_buffer_metrics import buffer_metrics

LIMITS = {'velX': .02, 'velY': .02, 'yawVel': .005, 'roll': .002,
          'handwheelTorque': .1}
LIMITS.update({f'chassis.normalLoads[{i}]': 2.0 for i in range(1, 5)})
LIMITS.update({f'chassis.chassisFrame.r_0[{i}]': .02 for i in range(1, 4)})


def compare(reference, candidate, approximation_parameters=()):
    reports = [json.loads((path/'report.json').read_text()) for path in (reference, candidate)]
    baseline, result = reports
    result = dict(result)
    result['reference'] = str(reference)
    result['accuracy_screen_passed'] = None
    result['real_time_qualified'] = False
    if baseline.get('failure'):
        raise ValueError('Reference replay did not complete')
    if approximation_parameters:
        result['approximation_parameter_changes'] = {
            name: {'reference': baseline.get('parameters', {}).get(name),
                   'candidate': result.get('parameters', {}).get(name)}
            for name in approximation_parameters}
    for key, default in [('dynamic_inputs', False), ('cycles', 1), ('parameters', {})]:
        left, right = baseline.get(key, default), result.get(key, default)
        if key == 'parameters':
            left = {k: v for k, v in left.items() if k not in approximation_parameters}
            right = {k: v for k, v in right.items() if k not in approximation_parameters}
        if left != right:
            result['comparison_unavailable'] = f'Mismatched {key}'
            return result
    with np.load(reference/'trajectory.npz') as ref, np.load(candidate/'trajectory.npz') as trial:
        if not np.array_equal(ref['names'], trial['names']):
            raise ValueError('Output inventories differ')
        count = len(trial['values'])
        if count == 0 or count > len(ref['values']) or not np.array_equal(trial['time'], ref['time'][:count]):
            result['comparison_unavailable'] = 'No aligned trajectory samples'
            return result
        error = np.abs(trial['values']-ref['values'][:count])
        if not np.isfinite(error).all():
            raise ValueError('Nonfinite trajectory')
        names = trial['names'].tolist()
        result['maximum_absolute_errors'] = dict(zip(names, error.max(axis=0).tolist(), strict=True))
        result['rms_errors'] = dict(zip(names, np.sqrt(np.mean(error*error, axis=0)).tolist(), strict=True))
        result['accuracy_limits'] = LIMITS
        complete = not result.get('failure') and count == len(ref['values'])
        result['accuracy_screen_passed'] = complete and all(
            result['maximum_absolute_errors'][name] <= limit for name, limit in LIMITS.items())
        result['recorded_deadline_screen_passed'] = complete and bool(np.all(trial['latency'] <= 1/120))
        paced_lateness = trial['completion_lateness'] if result.get('paced') else None
        result['buffer_screen'] = buffer_metrics(trial['latency'], completion_lateness=paced_lateness)
        result['recorded_buffer_screen_passed'] = {
            delay: complete and misses == 0
            for delay, misses in result['buffer_screen']['late_states_by_buffer_ms'].items()
        }
        result['recorded_prediction_window_screen_passed'] = complete and result['maximum_accumulated_lag_ms'] < 100
        result['complete_reference_comparison'] = complete
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path)
    parser.add_argument('candidates', type=Path, nargs='+')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--approximation-parameter', action='append', default=[],
                        help='Explicitly report this parameter difference as the approximation under test')
    args = parser.parse_args()
    payload = {'scope': 'Full Lite through the native BobDIL plugin at 120 Hz',
               'real_time_qualified': False,
               'trials': {str(path): compare(args.reference, path, args.approximation_parameter) for path in args.candidates}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2)+'\n')
