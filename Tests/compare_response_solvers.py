#!/usr/bin/env python3
"""Compare native maneuver traces on a common 100 Hz grid.

These numerical regression bounds are not measured vehicle validation. Event
counts and outcomes remain in the benchmark reports and must also be reviewed.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

LIMITS = {'accY': .02, 'accX': .02, 'velX': .005, 'yawVel': .002,
          'roll': .0002, 'sideslip': .0002,
          **{f'Fz_{wheel}': 1. for wheel in ('FL', 'FR', 'RL', 'RR')}}


def compare(reference: Path, candidate: Path, *, force_discontinuities=()) -> dict:
    traces = []
    for path in (reference, candidate):
        data = np.atleast_1d(np.genfromtxt(path, delimiter=',', names=True))
        if not {'time', *LIMITS} <= set(data.dtype.names or ()):
            raise ValueError(f'Missing comparison signals: {path}')
        if len(data) < 2 or any(not np.isfinite(data[name]).all() for name in ('time', *LIMITS)):
            raise ValueError(f'Incomplete or nonfinite trace: {path}')
        if (np.diff(data['time']) < 0).any():
            raise ValueError(f'Nonmonotonic trace: {path}')
        traces.append(data)
    a, b = traces
    grid = np.arange(max(a['time'][0], b['time'][0]), min(a['time'][-1], b['time'][-1]), .01)
    if len(grid) < 2:
        raise ValueError('Insufficient overlapping simulation time')
    force_mask = np.ones(len(grid), dtype=bool)
    for event in force_discontinuities:
        force_mask &= ~np.isclose(grid, event, atol=1e-9, rtol=0)
    if not force_mask.any():
        raise ValueError('No wheel-load samples away from protocol discontinuities')
    metrics = {}
    for name, limit in LIMITS.items():
        error = np.interp(grid, b['time'], b[name]) - np.interp(grid, a['time'], a[name])
        checked = error[force_mask] if name.startswith('Fz_') else error
        metrics[name] = dict(max_abs=float(np.max(np.abs(checked))),
                             rms=float(np.sqrt(np.mean(checked**2))), limit=limit,
                             full_grid_max_abs=float(np.max(np.abs(error))))
    end_difference = float(abs(a['time'][-1] - b['time'][-1]))
    start_difference = float(abs(a['time'][0] - b['time'][0]))
    return dict(metrics=metrics, end_difference_s=end_difference,
                start_difference_s=start_difference,
                force_excluded_times_s=grid[~force_mask].tolist(),
                passed=bool(start_difference < 1e-9 and end_difference < .01 and
                            all(v['max_abs'] < v['limit'] for v in metrics.values())))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', required=True, type=Path)
    parser.add_argument('--candidate', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    cases = json.loads((args.candidate / 'report.json').read_text())['cases']
    rows = []
    for case in cases:
        name = case['name']
        jumps = ()
        if case.get('kind') == 'step' and '-noEventEmit' in case.get('command', []):
            start = case['overrides']['driver.steerStart']
            jumps = (start, start + case['overrides']['driver.stepDuration'])
        result = compare(args.reference / name / 'result.csv', args.candidate / name / 'result.csv',
                         force_discontinuities=jumps)
        result['passed'] &= bool(case['solver_completed'])
        rows.append(dict(name=name, **result))
        print(name, result['passed'])
    args.output.write_text(json.dumps(dict(grid_step_s=.01, cases=rows), indent=2) + '\n')
    raise SystemExit(0 if rows and all(row['passed'] for row in rows) else 1)
