"""Inspect and exercise a compact vehicle FMU in two isolated instances."""
import argparse
import hashlib
import json
import math
import subprocess
import tempfile
import zipfile
from pathlib import Path

from fmpy import extract, read_model_description
from fmpy.fmi2 import FMU2Slave

INPUTS = ('steeringAngleCommand', 'acceleratorPedalCommand', 'brakePedalCommand')
OUTPUTS = ('velX', 'velY', 'yawVel', 'roll', 'handwheelTorque',
           'Fz_FL', 'Fz_FR', 'Fz_RL', 'Fz_RR')
MASS = 'pVehicle.chassis.frame.driverMass.m'
TOTAL_MASS = 'pVehicle.chassis.frame.mass.m'


def check(path):
    description = read_model_description(path)
    assert description.fmiVersion == '2.0' and description.coSimulation
    variables = {v.name: v for v in description.modelVariables}
    assert all(variables[n].causality == 'input' for n in INPUTS)
    assert all(variables[n].causality == 'output' for n in OUTPUTS)
    for name in ('initialVel', MASS, 'pVehicle.chassis.frontAxle.geometry.lower_o[1]'):
        assert variables[name].causality == 'parameter'
        assert variables[name].variability == 'fixed'
    assert variables[TOTAL_MASS].causality == 'calculatedParameter'
    with zipfile.ZipFile(path) as archive:
        manifest = json.loads(archive.read('resources/boblib-build.json'))
        headers = manifest['native_headers']
        assert headers
        for name, digest in headers.items():
            assert hashlib.sha256(archive.read('sources/' + name)).hexdigest() == digest
        cmake = archive.read('sources/CMakeLists.txt').decode()
        assert '${CMAKE_CURRENT_SOURCE_DIR}/boblib_include' in cmake
    report = {'artifact_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
              'parameters': {n: {'causality': variables[n].causality,
                                'variability': variables[n].variability}
                             for n in ('initialVel', MASS, TOTAL_MASS)},
              'native_headers': headers, 'instances': [], 'passed': False}
    with tempfile.TemporaryDirectory(prefix='boblib-compact-check-') as directory:
        extract(path, unzipdir=directory)
        if description.coSimulation.modelIdentifier:
            binary = Path(directory) / 'binaries/linux64' / (description.coSimulation.modelIdentifier + '.so')
            if binary.exists():
                result = subprocess.run(['ldd', str(binary)], capture_output=True, text=True, check=True)
                assert 'not found' not in result.stdout, result.stdout
                report['dynamic_dependencies'] = result.stdout.splitlines()
        instances = []
        try:
            for index, extra_mass in enumerate((0, 10)):
                fmu = FMU2Slave(guid=description.guid, unzipDirectory=directory,
                                modelIdentifier=description.coSimulation.modelIdentifier,
                                instanceName=f'compact_validation_{index}')
                fmu.instantiate()
                instances.append(fmu)
                fmu.setupExperiment(startTime=0, tolerance=1e-8)
                fmu.setReal([variables['initialVel'].valueReference, variables[MASS].valueReference],
                            [8, float(variables[MASS].start) + extra_mass])
                fmu.setReal([variables[n].valueReference for n in INPUTS], [0, 0, 0])
                fmu.enterInitializationMode()
                fmu.exitInitializationMode()
                total_mass = fmu.getReal([variables[TOTAL_MASS].valueReference])[0]
                initial = fmu.getReal([variables[n].valueReference for n in OUTPUTS])
                # initialVel is world longitudinal speed. Body velX includes initial pitch.
                speed = fmu.getReal([variables['vehicleSpeed'].valueReference])[0]
                assert abs(speed - 8) < 1e-6, speed
                report['instances'].append({'extra_driver_mass_kg': extra_mass,
                                            'total_sprung_mass_kg': total_mass,
                                            'initial': dict(zip(OUTPUTS, initial, strict=True))})
            assert abs(report['instances'][1]['total_sprung_mass_kg'] -
                       report['instances'][0]['total_sprung_mass_kg'] - 10) < 1e-10
            # Interleave instances from the same shared library to exercise cache isolation.
            for step in range(24):
                for index, fmu in enumerate(instances):
                    fmu.setReal([variables[n].valueReference for n in INPUTS],
                                [0.01 * math.sin(step / 120), 0.03 if step < 12 else 0,
                                 0 if step < 12 else 0.05])
                    fmu.doStep(currentCommunicationPoint=step / 120,
                               communicationStepSize=1 / 120)
                    output = fmu.getReal([variables[n].valueReference for n in OUTPUTS])
                    assert all(math.isfinite(v) for v in output)
                    assert min(output[-4:]) > 0
                    report['instances'][index]['final'] = dict(zip(OUTPUTS, output, strict=True))
        finally:
            for fmu in instances:
                try:
                    fmu.terminate()
                finally:
                    fmu.freeInstance()
    report['passed'] = True
    report['scope'] = '0.2 s of driver commands at 120 Hz, two pre-initialization calibrations, native CVODE'
    report['real_time_qualified'] = False
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fmu', type=Path)
    parser.add_argument('report', type=Path)
    args = parser.parse_args()
    report = check(args.fmu.resolve())
    args.report.write_text(json.dumps(report, indent=2) + '\n')
    print('Compact FMU metadata, packaging and instance checks passed')


if __name__ == '__main__':
    main()
