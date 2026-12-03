"""Compare two VehicleFMI exports under the same sampled driver inputs.

This checks one default-vehicle maneuver. It does not establish full vehicle
validation or reproduce the Orion calibration used in lhre PR 369.
"""
import argparse
import csv
import hashlib
import json
import math
import platform
import re
import statistics
import tempfile
import time
import zipfile
from pathlib import Path

import numpy as np
from fmpy import extract, read_model_description
from fmpy.fmi2 import FMU2Slave

DT = .02


def run(path, output, variant, trial, steps):
    md = read_model_description(path)
    variables = {v.name: v for v in md.modelVariables}
    inputs = ['steeringAngleCommand', 'acceleratorPedalCommand', 'brakePedalCommand']
    outputs = ['velX', 'velY', 'yawVel', 'accX', 'accY', 'roll', 'handwheelAngle',
               'Fz_FL', 'Fz_FR', 'Fz_RL', 'Fz_RR']
    wheels = sorted(name for name in variables if name.endswith('wheelModel.hubAxis.w'))
    if len(wheels) != 4:
        raise RuntimeError(f'Expected four wheel speed variables, found {wheels}')
    outputs += wheels
    with tempfile.TemporaryDirectory() as directory:
        extract(path, unzipdir=directory)
        slave = FMU2Slave(guid=md.guid, unzipDirectory=directory,
                         modelIdentifier=md.coSimulation.modelIdentifier, instanceName='bench')
        slave.instantiate()
        rows = []
        try:
            slave.setupExperiment(tolerance=1e-6)
            slave.setReal([variables[n].valueReference for n in inputs], [0., 0., 0.])
            slave.enterInitializationMode()
            slave.exitInitializationMode()
            for step in range(steps):
                t = step * DT
                steering = 0. if t < 2. else .4 * math.sin(2*math.pi*(t-2.)/3.)
                accelerator = .15 if t < 6. else 0.
                brake = 0. if t < 6. else .1
                slave.setReal([variables[n].valueReference for n in inputs],
                              [steering, accelerator, brake])
                begin = time.perf_counter()
                slave.doStep(currentCommunicationPoint=t, communicationStepSize=DT)
                elapsed = time.perf_counter()-begin
                values = slave.getReal([variables[n].valueReference for n in outputs])
                if not np.isfinite(values).all():
                    raise RuntimeError('Nonfinite output')
                rows.append([t+DT, elapsed*1000, *values])
            slave.terminate()
        finally:
            slave.freeInstance()
    with (output / f'{variant}-{trial}.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time', 'wall_ms', *outputs])
        writer.writerows(rows)
    return np.array(rows), outputs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--candidate', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--steps', type=int, default=400)
    args = parser.parse_args()
    if args.steps < 400:
        parser.error('--steps must be at least 400 to include acceleration, steering and braking')
    args.output.mkdir(parents=True, exist_ok=True)
    paths = {'baseline': args.baseline, 'candidate': args.candidate}
    timings = {variant: [] for variant in paths}
    traces = {}
    expected_outputs = None
    for trial, order in enumerate([('baseline', 'candidate'), ('candidate', 'baseline')]):
        for variant in order:
            rows, outputs = run(paths[variant], args.output, variant, trial, args.steps)
            if expected_outputs is not None and outputs != expected_outputs:
                raise ValueError('The FMUs expose different measurement names')
            expected_outputs = outputs
            traces[variant] = rows
            timings[variant].append(float(rows[:, 1].mean()))
            print(variant, trial, timings[variant][-1], flush=True)
    diffs = {n: float(d) for n, d in zip(outputs,
             np.max(np.abs(traces['baseline'][:, 2:] - traces['candidate'][:, 2:]), axis=0), strict=True)}
    details = {}
    for variant in timings:
        path = paths[variant]
        with zipfile.ZipFile(path) as archive:
            sources = [p for p in archive.namelist() if p.startswith('sources/') and p.endswith('.c')]
            linear = archive.read('sources/VehicleFMI_03lsy.c')
            jacobian = archive.read('sources/VehicleFMI_12jac.c')
            sizes = re.findall(rb'linearSystemData\[\d+\]\.size = (\d+)', linear)
            details[variant] = {'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                'generated_c_bytes': sum(archive.getinfo(p).file_size for p in sources),
                'linear_system_c_bytes': len(linear), 'jacobian_c_bytes': len(jacobian),
                'largest_linear_system': max(map(int, sizes), default=0)}
    report = {'host': platform.platform(), 'machine': platform.machine(),
              'dt_s': DT, 'duration_s': args.steps*DT, 'relative_tolerance': 1e-6,
              'timing_mean_ms': timings, 'max_absolute_output_difference': diffs,
              'generated_code': details,
              'speedup': statistics.mean(timings['baseline'])/statistics.mean(timings['candidate'])}
    (args.output / 'results.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()
