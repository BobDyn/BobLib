"""Parallel vehicle implementations share build boundaries and Modelica contracts."""
import importlib.util
import json
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('catalog_export', ROOT / 'Tools/export_fmu.py')
export = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(export)


def test_catalog_names_cannot_collide_across_implementations():
    names = set()
    for implementation in export.IMPLEMENTATIONS:
        for front in export.AXLES:
            for rear in export.AXLES:
                for rigid in (False, True):
                    name, source = export.vehicle_model(front, rear, implementation=implementation,
                                                        rigid_halfshafts=rigid)
                    assert name not in names
                    names.add(name)
                    assert f'Standards.{export.IMPLEMENTATIONS[implementation]["fmi"]}(' in source
                    assert ('final rigidHalfshafts=true' in source) == rigid
                    assert 'PortVehicle' not in source and 'package ' not in source
    assert len(names) == 54


def test_invalid_formulation_fails_before_build():
    with pytest.raises(ValueError, match='implementation'):
        export.vehicle_model('stabar', 'stabar', implementation='unknown')
    with pytest.raises(ValueError, match='implementation'):
        export.compiler_flags('unknown')


def test_compiler_policy_is_not_mutated_between_exports():
    original = export.FLAGS
    assert 'generateDynamicJacobian=numeric' in export.compiler_flags('compact')
    assert 'generateDynamicJacobian=numeric' in export.compiler_flags('independent')
    assert export.compiler_flags('assembled') == original == export.FLAGS


@pytest.mark.skipif(shutil.which('omc') is None, reason='OpenModelica required')
def test_export_wrappers_are_balanced_and_graphically_instantiable(tmp_path):
    script = ['loadModel(Modelica,{"4.1.0"});', 'loadModel(VehicleInterfaces,{"2.0.2"});',
              f'loadFile({json.dumps(str(ROOT / "BobLib/package.mo"))});', 'getErrorString();']
    names = []
    for implementation in export.IMPLEMENTATIONS:
        # Exercise different front/rear actuation and nondefault drivetrain controls.
        name, source = export.vehicle_model('direct', 'bellcrank', implementation=implementation,
                                            differential='TorqueBiasing', rear_brakes='Inboard',
                                            rotor_effects=True, rigid_halfshafts=True)
        path = tmp_path / (name + '.mo')
        path.write_text(source)
        names.append(name)
        script += [f'loadFile({json.dumps(str(path))});', f'checkModel({name});', 'getErrorString();']
    script += ['getModelInstance(BobLib.Chassis.Compact);', 'getErrorString();']
    path = tmp_path / 'check.mos'
    path.write_text('\n'.join(script))
    result = subprocess.run(['omc', str(path)], cwd=tmp_path, capture_output=True, text=True,
                            timeout=180, check=True)
    (tmp_path / 'check.log').write_text(result.stdout + result.stderr)
    assert 'Error:' not in result.stdout + result.stderr
    for name in names:
        assert f'Check of {name} completed successfully.' in result.stdout
    assert 'BobLib.Chassis.Compact' in result.stdout


@pytest.mark.skipif(shutil.which('omc') is None, reason='OpenModelica required')
def test_maneuver_type_selection_preserves_configuration_bindings(tmp_path):
    """Redeclaring an instance discards these bindings; replacing its type must not."""
    import re
    script = ['loadModel(Modelica,{"4.1.0"});', 'loadModel(VehicleInterfaces,{"2.0.2"});',
              f'loadFile({json.dumps(str(ROOT / "BobLib/package.mo"))});']
    for suffix in ('Independent', 'Compact'):
        target = tmp_path / (suffix + '.mo')
        script.append(f'writeFile({json.dumps(str(target))},instantiateModel(BobLib.Experiments.Standards.VehicleSim{suffix}));')
    script.append('getErrorString();')
    path = tmp_path / 'configuration.mos'
    path.write_text('\n'.join(script))
    result = subprocess.run(['omc', str(path)], cwd=tmp_path, capture_output=True, text=True,
                            timeout=180, check=True)
    assert 'Error:' not in result.stdout + result.stderr
    for suffix in ('Independent', 'Compact'):
        flat = (tmp_path / (suffix + '.mo')).read_text()
        for field in ('FrontLeft', 'FrontRight', 'RearLeft', 'RearRight'):
            expected = field[0].lower() + field[1:] + 'LowerArmAngle'
            assert re.search(r'chassis\.initial' + field + r'LowerArmAngle[^;\n]*= pInitialization\.' + expected, flat)
        for field in ('chassisReferencePosition', 'chassisReferenceAngles'):
            assert re.search(r'chassis\.' + field + r'\[1\][^;\n]*= pInitialization\.' + field + r'\[1\]', flat)
        assert 'chassis.fixInitialSuspensionAngles = true' in flat
        assert re.search(r'chassis\.useRuntimeDamperTable[^;\n]*= useRuntimeDamperTables', flat)
        assert re.search(r'chassis\.runtimeDamperTableFile[^;\n]*= damperTableFile', flat)
