"""Extract compiler equations and independently integrate the differential mode.

The reduction is a diagnostic approximation of the tire-coupled isolation rig,
not a substitute for the MBD vehicle. Outputs are written to a new directory.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp


def read_trace(path):
    rows = []
    discarded = 0
    with path.open() as stream:
        for raw in csv.DictReader(stream):
            try:
                row = {key: float(value) for key, value in raw.items()}
            except (TypeError, ValueError):
                discarded += 1
                continue
            if not all(np.isfinite(value) for value in row.values()):
                raise ValueError('Nonfinite complete trace row')
            rows.append(row)
    if not rows:
        raise ValueError('No complete trace rows')
    return rows, discarded


def event_summary(path):
    rows, discarded = read_trace(path)
    prefix = 'driveline.differential.'
    tail = [row for row in rows if row['time'] >= rows[-1]['time'] - 0.5]
    events = []
    for before, after in zip(tail, tail[1:], strict=False):
        if before[prefix+'locked'] == after[prefix+'locked']:
            continue
        events.append({
            'time': after['time'], 'locked_after': bool(after[prefix+'locked']),
            'time_gap': after['time'] - before['time'],
            'torque_before': before[prefix+'T_lock'],
            'torque_after': after[prefix+'T_lock'],
            'capacity_before': before[prefix+'capacity'],
            'capacity_after': after[prefix+'capacity'],
            'slip_before': before[prefix+'dw'], 'slip_after': after[prefix+'dw'],
        })
    releases = [event for event in events if not event['locked_after']]
    periods = np.diff([event['time'] for event in releases])
    dwell = {'locked': [], 'sliding': []}
    for first, second in zip(events, events[1:], strict=False):
        dwell['locked' if first['locked_after'] else 'sliding'].append(second['time']-first['time'])
    return {
        'csv_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
        'discarded_incomplete_rows': discarded, 'last_complete_time': rows[-1]['time'],
        'events': events, 'dwell_seconds': dwell,
        'cycle_frequency_hz': float(1/np.mean(periods)) if len(periods) else None,
        'release_sliding_to_static_ratios': [event['torque_after']/event['capacity_after'] for event in releases],
        'release_threshold_errors_Nm': [abs(event['torque_before'])-event['capacity_before'] for event in releases],
    }


def extract_equations(info_path):
    info = json.loads(info_path.read_text())
    equations = {equation['eqIndex']: equation for equation in info['equations']}
    prefixes = ('driveline.differential.', 'driveline.leftHalfshaft.compliance.',
                'driveline.rightHalfshaft.compliance.',
                'chassis.rrAxleDW.leftTire.slipModel.',
                'chassis.rrAxleDW.rightTire.slipModel.')
    selected = {index for index, equation in equations.items()
                if equation.get('section') == 'regular'
                and any(any(prefix in name for prefix in prefixes)
                        for name in equation.get('defines', []))}
    # Retain complete enclosing solver systems, including residual equations.
    while True:
        expanded = selected | {equations[index]['parent'] for index in selected
                               if 'parent' in equations[index]}
        expanded |= {index for index, equation in equations.items()
                     if equation.get('parent') in expanded}
        if expanded == selected:
            break
        selected = expanded
    return {
        'source': str(info_path), 'sha256': hashlib.sha256(info_path.read_bytes()).hexdigest(),
        'total_compiler_equation_records': len(equations),
        'states': [name for name, variable in info['variables'].items() if variable.get('kind') == 'state'],
        'equations': [equations[index] for index in sorted(selected)],
        'note': 'Compiler records include initialization, parameter and Jacobian equations; their count is not a physical DOF count.',
    }


def reduced_mode(start, tolerance):
    # Shipped isolation-rig calibration. K is the previously measured local MF
    # longitudinal slope at 721 N; freezing it is the reduction's approximation.
    k, js, jw, radius, stiffness, sigma = 15000., .02, .02, .2045, 38605., .5
    damping = 2*np.sqrt(k*js)
    speed, split, capacity, ratio = 12.5, .45, 26.0375, .85
    decay = np.sqrt(speed**2 + .5**2)/sigma
    sliding_torque = ratio*capacity
    equilibrium = np.array([
        2*sliding_torque/k,
        -split + 2*sliding_torque*decay*sigma/(radius**2*stiffness),
        -split + 2*sliding_torque*decay*sigma/(radius**2*stiffness),
        2*sliding_torque*sigma/(radius*stiffness),
    ])
    matrix = np.array([
        [0, 1, -1, 0],
        [-k/js, -damping/js, damping/js, 0],
        [k/jw, damping/jw, -damping/jw, -radius*stiffness/(sigma*jw)],
        [0, 0, radius, -decay],
    ])
    locked = start == 'equal_speeds'
    y = np.array([0., 0., 0., radius*split/decay]) if locked else equilibrium.copy()
    # A small admissible perturbation tests attraction, rather than merely
    # starting exactly at a stationary algebraic solution.
    if not locked:
        y[1] -= .001
    time = 0.
    events, samples = [], []

    def hold_torque(z):
        return (k*z[0]-damping*z[2])/2

    while time < 1:
        if len(events) >= 1000:
            raise RuntimeError('Unexpected event accumulation')
        if locked:
            def derivative(t, z):
                return [-z[2], 0., (k*z[0]-damping*z[2]-radius*stiffness*z[3]/sigma)/jw,
                        radius*z[2]+radius*split-decay*z[3]]

            def boundary(t, z):
                return capacity-abs(hold_torque(z))
        else:
            direction = -np.sign(hold_torque(y)) if y[1] == 0 else np.sign(y[1])
            # Depart the zero-speed event into the selected slip mode without
            # triggering the same terminal root again. This seed is tested at
            # two solver tolerances and is tiny compared with measured slip.
            if y[1] == 0:
                y[1] = direction*1e-12

            def derivative(t, z, direction=direction):
                shaft = k*z[0]+damping*(z[1]-z[2])
                return [z[1]-z[2], (-shaft-direction*2*sliding_torque)/js,
                        (shaft-radius*stiffness*z[3]/sigma)/jw,
                        radius*z[2]+radius*split-decay*z[3]]

            def boundary(t, z, direction=direction):
                return direction*z[1]

        boundary.direction = -1
        boundary.terminal = True
        solution = solve_ivp(derivative, [time, 1], y, rtol=tolerance,
                             atol=tolerance*.01, events=boundary, max_step=.0005,
                             dense_output=True)
        if not solution.success:
            raise RuntimeError(solution.message)
        sample_times = np.linspace(time, solution.t[-1], max(2, int((solution.t[-1]-time)*10000)+1))
        samples.extend(zip(sample_times.tolist(), solution.sol(sample_times)[1].tolist(), strict=True))
        time, y = solution.t[-1], solution.y[:, -1]
        if len(solution.t_events[0]):
            locked = not locked
            if locked and abs(hold_torque(y)) > capacity*(1+1e-8):
                raise RuntimeError('Recapture exceeds static capacity; reduction needs reverse-slip branch')
            y[1] = 0.
            events.append({'time': float(time), 'locked_after': locked})
        else:
            break
    late = [event for event in events if event['time'] >= .5]
    release_times = [event['time'] for event in late if not event['locked_after']]
    periods = np.diff(release_times)
    eigenvalues = np.linalg.eigvals(matrix)
    final_slips = [slip for t, slip in samples if t >= .5]
    return {
        'initialization': start, 'tolerance': tolerance,
        'parameters': dict(shaft_stiffness=k, shaft_inertia=js, wheel_inertia=jw,
                           shaft_damping=float(damping), radius=radius, tire_slope=stiffness,
                           relaxation_length=sigma, road_speed=speed, road_speed_split_rad_s=split,
                           capacity=capacity, sliding_ratio=ratio),
        'state_order': ['shaft_twist_difference', 'shaft_speed_difference', 'wheel_speed_difference', 'tire_deformation_difference'],
        'sliding_jacobian': matrix.tolist(),
        'eigenvalues': [[float(value.real), float(value.imag)] for value in eigenvalues],
        'sliding_equilibrium': equilibrium.tolist(),
        'final_state': y.tolist(), 'late_event_count': len(late),
        'late_slip_range': [min(final_slips), max(final_slips)],
        'cycle_frequency_hz': float(1/np.mean(periods)) if len(periods) else None,
        'events': events,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--info', type=Path, required=True)
    parser.add_argument('--trace', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    dump = extract_equations(args.info)
    (args.output/'equations.json').write_text(json.dumps(dump, indent=2)+'\n')
    with (args.output/'equations.txt').open('w') as stream:
        for equation in dump['equations']:
            stream.write(f"[{equation['eqIndex']}] {equation['tag']} {equation.get('defines', [])}\n")
            stream.write(json.dumps(equation.get('equation', []))+'\n\n')
    report = {
        'scope': 'Exact compiler block/event extraction plus approximate antisymmetric tire/shaft reduction; no production calibration changes.',
        'compiler_dump_sha256': dump['sha256'],
        'event_trace': event_summary(args.trace),
        'reduced_cases': [reduced_mode(start, tolerance)
                          for start in ('equal_speeds', 'near_sliding_equilibrium')
                          for tolerance in (1e-8, 1e-10)],
    }
    (args.output/'analysis.json').write_text(json.dumps(report, indent=2)+'\n')
    print('Selected compiler records:', len(dump['equations']))
    print('Full-vehicle cycle Hz:', report['event_trace']['cycle_frequency_hz'])
    for case in report['reduced_cases']:
        print(case['initialization'], case['tolerance'], case['late_event_count'],
              case['cycle_frequency_hz'], case['late_slip_range'])


if __name__ == '__main__':
    main()
