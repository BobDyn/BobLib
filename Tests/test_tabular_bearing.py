"""Compiled table interpolation, extrapolation and calibration dependency checks."""
import importlib.util
import json
import math
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
MODEL = 'BobLibTest.Chassis.Suspension.Tires.Wheels.TestTabularWheelCompliance'


@pytest.fixture(scope='module')
def compiled(tmp_path_factory):
    if not shutil.which('omc'):
        pytest.skip('OpenModelica is not installed')
    work = tmp_path_factory.mktemp('tabular-bearing')
    spec = importlib.util.spec_from_file_location('bearing_export', ROOT / 'Tools/export_fmu.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    commands = [
        'loadModel(Modelica);', f'loadFile({json.dumps((ROOT / "BobLib/package.mo").as_posix())});',
        f'loadFile({json.dumps((ROOT / "Tests/BobLibTest/package.mo").as_posix())});',
        f'setCommandLineOptions({json.dumps(module.FLAGS.replace(" --fmiFlags=s:cvode", ""))});',
        f'buildModel({MODEL}, stopTime=0.1, outputFormat="csv");', 'getErrorString();']
    (work / 'build.mos').write_text('\n'.join(commands))
    built = subprocess.run(['omc', 'build.mos'], cwd=work, capture_output=True, text=True, timeout=180)
    executable = work / (MODEL + ('.exe' if __import__('os').name == 'nt' else ''))
    assert executable.exists(), built.stdout + built.stderr
    return work, executable


def run_probe(compiled, overrides):
    work, executable = compiled
    (work / 'overrides.txt').write_text('\n'.join(f'{k}={v}' for k, v in overrides.items()) + '\n')
    names = [f'dut.slide{a}.s' for a in 'XYZ'] + [f'dut.rotate{a}.phi' for a in 'XYZ']
    names += ['dut.pCompliance.translationDamping[1]', 'dut.pCompliance.rotationDamping[1]']
    result = subprocess.run([str(executable), '-overrideFile=overrides.txt', '-r=probe.csv',
                             '-output=' + ','.join(names)], cwd=work, capture_output=True, text=True, timeout=30)
    return result, {name: float(match.group(1)) for name in names
                    if (match := re.search(re.escape(name) + r'=([-+0-9.eE]+)', result.stdout))}


def inverse(rows, force):
    index = next((i for i in range(len(rows)-1) if force <= rows[i+1][1]), len(rows)-2)
    a, b = rows[index:index+2]
    return a[0] + (force-a[1])*(b[0]-a[0])/(b[1]-a[1])


@pytest.mark.parametrize('asymmetric', [False, True])
def test_all_axes_signed_interpolation_extrapolation_and_runtime_point_count(compiled, asymmetric):
    rows = [[-.002, -2100], [-.001, -100], [0, 0], [.001, 100], [.002, 2100]]
    if asymmetric:
        rows = [[-.002, -1100], [-.001, -100], [0, 0], [.001, 200], [.002, 4200]]
    for count in (5, 3, 5):
        table = rows if count == 5 else rows[1:4]
        config = {}
        for law, xscale, yscale in [('translation', 1, 1), ('rotation', 10, .1)]:
            for axis in 'XYZ':
                prefix = f'dut.pCompliance.{law}{axis}'
                config[prefix + 'Points'] = len(table)
                for i, (x, y) in enumerate(table, 1):
                    config[f'{prefix}Table[{i},1]'] = x * xscale
                    config[f'{prefix}Table[{i},2]'] = y * yscale
        for axis in (1, 2, 3):
            for force in (-2200, -150, 0, 150, 2200):
                overrides = {**config, 'torqueAxis': axis, 'probeTorque': force * .1,
                             **{f'probeForce[{i}]': force for i in (1, 2, 3)}}
                result, values = run_probe(compiled, overrides)
                assert result.returncode == 0, result.stdout + result.stderr
                displacement = inverse(table, force)
                for i, a in enumerate('XYZ', 1):
                    assert values[f'dut.slide{a}.s'] == pytest.approx(displacement, abs=1e-9)
                    assert values[f'dut.rotate{a}.phi'] == pytest.approx(
                        displacement*10 if i == axis else 0, abs=1e-9)
                center = 150000 if asymmetric else 100000
                assert values['dut.pCompliance.translationDamping[1]'] == pytest.approx(1.4*math.sqrt(center*10))
                assert values['dut.pCompliance.rotationDamping[1]'] == pytest.approx(1.4*math.sqrt(center*.01*.1))


def test_invalid_runtime_table_fails_initialization(compiled):
    result, _ = run_probe(compiled, {'dut.pCompliance.translationXTable[2,2]': -99999})
    assert result.returncode != 0
    assert 'positive tangent stiffness' in result.stdout + result.stderr
