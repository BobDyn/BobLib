"""Serial full-MBD reference/candidate benchmark with native acceptance checks.

Consumes a freshly built GeneralCurveVehicle using the public friction record.
The candidate is diagnostic; this runner does not change the production default.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import re
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path

from investigate_vehicle_perturbations import summarize


def run(build, base_overrides, output, tolerance=1e-6, only_case=None):
    output.mkdir(parents=True, exist_ok=False)
    binary = build/'GeneralCurveVehicle'
    variables = {v.attrib['name']: v for v in ET.parse(build/'GeneralCurveVehicle_init.xml').findall('.//ScalarVariable')}
    common = dict(line.split('=', 1) for line in base_overrides.read_text().splitlines() if line.strip())
    common['enableSteadyStateSequence'] = 'true'
    report = {'scope': 'Full Modelica MBD cold starts; unchanged native acceptance. Unmeasured candidate, reference ratio 0.85.',
              'source_revision': subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
              'binary_sha256': hashlib.sha256(binary.read_bytes()).hexdigest(),
              'fixture': (build/'GeneralCurveVehicle.mo').read_text(),
              'build_script': (build/'build.mos').read_text(), 'cases': []}
    cases = [('candidate-v15-ay2', 1, 15, [2], 60),
             ('reference-v15-ay2', 0, 15, [2], 60),
             ('candidate-v17.5-ay2', 1, 17.5, [2], 60),
             ('reference-v17.5-ay2', 0, 17.5, [2], 60),
             ('candidate-return-v15', 1, 15, [4, 2, 1, 2], 180),
             ('reference-return-v15', 0, 15, [4, 2, 1, 2], 180)]
    if only_case is not None:
        cases = [case for case in cases if case[0] == only_case]
        if not cases:
            raise ValueError(f'Unknown case: {only_case}')
    for name, gain, speed, targets, budget in cases:
        work = output/name
        work.mkdir()
        overrides = {**common, 'frictionGain': str(gain), 'initialVel': str(speed),
                     'driver.targetAy': str(targets[-1]), 'steadyStatePointCount': str(len(targets)),
                     **{f'steadyStateTargets[{i+1}]': str(value) for i, value in enumerate(targets)}}
        for key in overrides:
            if key not in variables or variables[key].attrib.get('isValueChangeable') != 'true':
                raise RuntimeError(f'Override is not changeable: {key}')
        (work/'overrides.txt').write_text(''.join(f'{key}={value}\n' for key, value in overrides.items()))
        command = [str(binary), f'-r={work}/result.csv', f'-overrideFile={work}/overrides.txt',
                   '-startTime=0', '-stopTime=60', '-stepSize=0.001', '-s=dassl', f'-tolerance={tolerance}',
                   '-lv=LOG_STATS', '-jacobian=internalNumerical', '-ls=totalpivot', '-emit_protected',
                   '-variableFilter=time|terminationStatus|accY|velX|yawVel|steadyState.*|frictionProbe|ratioProbe|driveline.differential.(dw|T_lock|capacity|locked|lossPower)']
        case = {'name': name, 'gain': gain, 'speed': speed, 'targets': targets,
                'command': command, 'overrides': overrides, 'wall_budget_s': budget, 'tolerance': tolerance}
        print(f'Starting {name}; wall budget {budget}s', flush=True)
        start = time.monotonic()
        with (work/'run.log').open('w') as stream:
            try:
                case['exit_code'] = subprocess.run(command, cwd=build, stdout=stream,
                                                   stderr=subprocess.STDOUT, timeout=budget).returncode
            except subprocess.TimeoutExpired:
                case['timed_out'] = True
        case['wall_s'] = time.monotonic()-start
        log = (work/'run.log').read_text()
        if 'override variable name not found' in log:
            raise RuntimeError(f'Override ignored: {name}')
        case['point_markers'] = re.findall(r'BOBLIB_STEADY_POINT:[^\n]+', log)
        trace = work/'result.csv'
        if trace.exists():
            with trace.open() as stream:
                first = next(csv.DictReader(stream))
            case['initial_probes'] = {key: float(first[key]) for key in ('frictionProbe', 'ratioProbe')}
            if not math.isclose(case['initial_probes']['frictionProbe'], 1+gain*(1/0.85-1), abs_tol=1e-10):
                raise RuntimeError('Friction curve override did not apply')
            if not math.isclose(case['initial_probes']['ratioProbe'], .85, abs_tol=1e-10):
                raise RuntimeError('Reference breakaway ratio changed')
            case['trace_summary'] = summarize(trace)
            final = case['trace_summary']['final']
            case['accepted'] = (case.get('exit_code') == 0 and final is not None
                                and final['terminationStatus'] == 1
                                and final['steadyStateCompletedPoints'] == len(targets))
        else:
            case['accepted'] = False
        for key, pattern in [('state_events', r'(\d+) state events'),
                             ('convergence_failures', r'(\d+) convergence test failures')]:
            match = re.search(pattern, log)
            case[key] = int(match[1]) if match else None
        report['cases'].append(case)
        (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps({k: case.get(k) for k in ('name', 'wall_s', 'accepted', 'timed_out', 'point_markers')}), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, required=True)
    parser.add_argument('--base-overrides', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--tolerance', type=float, default=1e-6)
    parser.add_argument('--only-case')
    args = parser.parse_args()
    if not math.isfinite(args.tolerance) or args.tolerance <= 0:
        parser.error('Tolerance must be finite and positive')
    run(args.build.resolve(), args.base_overrides.resolve(), args.output.resolve(), args.tolerance, args.only_case)
