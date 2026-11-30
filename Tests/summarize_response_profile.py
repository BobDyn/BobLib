#!/usr/bin/env python3
"""Summarize opt-in native solver timers without adding overlapping buckets."""
from __future__ import annotations

import argparse
import hashlib
import json
import re
from pathlib import Path


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def summarize(run: Path, model_info: Path, reference: Path) -> dict:
    report = json.loads((run / 'report.json').read_text())
    equations = {e['eqIndex']: e for e in json.loads(model_info.read_text())['equations']}
    result = dict(
        scope='Native accelerated ramp/sine; monotonic elapsed timers; serial runs',
        accounting=(
            'Phase timers are inclusive. cached_residual, lu_factor and lu_backsolve '
            'overlap cached_attempt/rebuild. Native event time overlaps solver phases. '
            'Only exclusive_wall_breakdown_s may be added. Outside-solver time is a '
            'remainder, not a measured equation-evaluation bucket.'),
        outer_jacobian_timing=(
            'Unavailable in DASSL internalNumerical mode. A trial callback hook recorded '
            'zero calls and was removed; zero is not a measurement of Jacobian cost.'),
        solver_cache=report.get('solver_cache'),
        binary_sha256=report['binary_sha256'], cases=[])
    for case in report['cases']:
        log = (run / case['name'] / 'run.log').read_text()
        phases = {name: dict(calls=int(calls), seconds=float(seconds))
                  for name, calls, seconds in re.findall(
                      r'CACHED_NLS_PROFILE (\w+) calls=(\d+) seconds=([\d.]+)', log)
                  if name != 'dassl_jacobian'}
        if not phases:
            raise ValueError(f'No profile counters for {case["name"]}')
        systems = []
        for equation, size, calls, seconds in re.findall(
                r'CACHED_NLS_SYSTEM equation=(\d+) size=(\d+) calls=(\d+) seconds=([\d.]+)', log):
            index = int(equation)
            systems.append(dict(equation=index, size=int(size), calls=int(calls),
                                seconds=float(seconds), variables=equations.get(index, {}).get('defines', [])))
        systems.sort(key=lambda row: row['seconds'], reverse=True)
        names = ('cached_attempt', 'rebuild', 'original_continuous',
                 'original_event_initial', 'original_other')
        exclusive = {name: phases[name]['seconds'] for name in names}
        exclusive['solver_dispatch_and_instrumentation'] = (
            phases['solve_total']['seconds'] - sum(exclusive.values()))
        exclusive['outside_hybrid_solver'] = case['wall_s'] - phases['solve_total']['seconds']
        actual = run / case['name'] / 'result.csv'
        expected = reference / case['name'] / 'result.csv'
        counts = {}
        for name, pattern in (
            ('ode_calls', r'(\d+) calls of functionODE'),
            ('outer_jacobian_evaluations', r'(\d+) evaluations of jacobian'),
            ('integration_steps', r'(\d+) steps taken')):
            match = re.search(pattern, log)
            counts[name] = int(match[1]) if match else None
        native_timers = {name: float(seconds) for seconds, name in re.findall(
            r'\|\s*([\d.eE+-]+)s(?:\s*\[[^\]]*\])?\s+(reading init.xml|reading info.xml|'
            r'initialization|solver \(excl. callbacks\)|creating output-file|event-handling|'
            r'simulation|total)\s*$', log, re.M)}
        result['cases'].append(dict(
            name=case['name'], wall_s=case['wall_s'], solver_completed=case['solver_completed'],
            outcome=case['termination_reason'], state_events=case['state_events'],
            convergence_failures=case['convergence_failures'], **counts,
            csv_sha256=sha(actual), csv_identical_to_uninstrumented=sha(actual) == sha(expected),
            inclusive_phases=phases, exclusive_wall_breakdown_s=exclusive,
            original_solver_by_system=systems, native_timers_s=native_timers))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', required=True, type=Path)
    parser.add_argument('--model-info', required=True, type=Path)
    parser.add_argument('--reference', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    result = summarize(args.run, args.model_info, args.reference)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    for case in result['cases']:
        print(case['name'], round(case['wall_s'], 3),
              'identical CSV:', case['csv_identical_to_uninstrumented'])
        print(json.dumps(case['exclusive_wall_breakdown_s'], indent=2))
