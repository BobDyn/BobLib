"""Guard the opt-in linear assembly configuration and its exported artifact."""
import json
import shutil
import sys
import zipfile
from pathlib import Path

import pytest

import modelica_fmu_export as exporter


def test_default_compiler_options_remain_unchanged():
    assert exporter.command_line_options() == exporter.OMC_COMMAND_LINE_OPTIONS


def test_cli_rejects_negative_limit(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['export', '--linear-tearing-limit', '-1'])
    with pytest.raises(SystemExit) as error:
        exporter.parse_args()
    assert error.value.code == 2
    assert '--linear-tearing-limit must be nonnegative' in capsys.readouterr().err


@pytest.mark.parametrize('limit', [0, 25, 5000])
def test_explicit_limit_overrides_model_annotations(limit):
    script = exporter.render_mos(Path('/library'), Path('/work'), 'Probe',
                                 'model Probe Real x; equation der(x) = -x; end Probe;',
                                 linear_tearing_limit=limit)
    assert f'--maxSizeLinearTearing={limit} ' in script
    assert '--ignoreCommandLineOptionsAnnotation=true' in script
    assert script.count('--maxSizeLinearTearing=') == 1


@pytest.mark.parametrize('limit', [-1, 1.5, True, '0'])
def test_invalid_limit_fails_before_export(limit, tmp_path):
    with pytest.raises(ValueError, match='nonnegative integer'):
        exporter.export_fmu(tmp_path, tmp_path, timeout_s=60, linear_tearing_limit=limit)


@pytest.mark.skipif(any(shutil.which(t) is None for t in ('omc', 'cmake')),
                    reason='OpenModelica and CMake are required')
def test_direct_linear_assembly_exports_and_integrates(tmp_path):
    fmpy = pytest.importorskip('fmpy')
    np = pytest.importorskip('numpy')
    source = '''model LinearProbe
  Real x[12];
  Real integral(start=0, fixed=true);
equation
  for i in 1:12 loop
    3*x[i] + x[mod(i,12)+1] = 3*(i + time) + mod(i,12)+1 + time;
  end for;
  der(integral) = x[1];
  annotation(__OpenModelica_commandLineOptions="--maxSizeLinearTearing=5000");
end LinearProbe;
'''
    path = exporter.export_fmu(Path(__file__).resolve().parents[1] / 'BobLib', tmp_path,
                               timeout_s=120, name='LinearProbe', model=source,
                               linear_tearing_limit=0)
    with zipfile.ZipFile(path) as archive:
        metadata = json.loads(archive.read('resources/boblib-export.json'))
        systems = archive.read('sources/LinearProbe_03lsy.c').decode()
    assert metadata['linear_tearing_limit'] == 0
    assert '--maxSizeLinearTearing=0' in metadata['omc_command_line_options']
    # A torn residual system uses method 1. Direct assembly uses setA/setb.
    assert '.method = 0;' in systems
    assert '.method = 1;' not in systems
    result = fmpy.simulate_fmu(path, stop_time=1, output_interval=.02,
                               relative_tolerance=1e-8,
                               output=['integral', *[f'x[{i}]' for i in range(1, 13)]])
    for i in range(1, 13):
        np.testing.assert_allclose(result[f'x[{i}]'], i + result['time'], atol=1e-8, rtol=0)
    np.testing.assert_allclose(result['integral'], result['time'] + .5*result['time']**2,
                               atol=1e-6, rtol=0)
