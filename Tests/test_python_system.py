"""Export real equations and exercise the generated package without a compiler at runtime."""
from __future__ import annotations

import importlib
import os
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from Tools.export_python_system import export_system  # noqa: E402


@pytest.fixture(scope='module')
def generated(tmp_path_factory):
    if os.environ.get('BOBLIB_TEST_PYTHON_SYSTEM') != '1':
        pytest.skip('Set BOBLIB_TEST_PYTHON_SYSTEM=1 to compile Python system fixtures')
    pytest.importorskip('fmpy')
    if shutil.which('omc') is None:
        pytest.skip('OpenModelica is required for export')
    output = tmp_path_factory.mktemp('python_system') / 'generated_system'
    source = '''model PythonSystemProbe
  parameter Real k=2 "State decay rate";
  input Real u;
  Real x(start=1,fixed=true);
  Real z;
equation
  z + z^3 = x;
  der(x) = -k*x + u;
end PythonSystemProbe;
'''
    export_system('PythonSystemProbe', source, output)
    sys.path.insert(0, str(output.parent))
    try:
        yield importlib.import_module(output.name)
    finally:
        sys.path.remove(str(output.parent))
        for name in list(sys.modules):
            if name == output.name or name.startswith(output.name + '.'):
                del sys.modules[name]


def test_reduced_residual_retains_nonlinear_algebraic_constraints(generated):
    system = generated.load()
    assert system.state_names == ('x',)
    with system.initialize(start_values={'k': 3., 'u': 2.}) as point:
        np.testing.assert_allclose(point.initial_state, [1.])
        np.testing.assert_allclose(point.rhs(0., [1.]), [-1.])
        np.testing.assert_allclose(point.residual(0., [2/3], [0.]), [0.], atol=1e-12)
        z = point.read(['z'])['z']
        assert z + z**3 == pytest.approx(2/3, abs=1e-8)
        np.testing.assert_allclose(point.residual(0., [1.], [4.]), [5.])
        assert point.event_indicators(0., [1.]).shape == (0,)
        with pytest.raises(ValueError, match='finite state'):
            point.rhs(0., [np.nan])
        with pytest.raises(ValueError, match='continuous Real input'):
            point.rhs(0., [1.], {'k': 7.})
        with pytest.raises(RuntimeError, match='Close'):
            point.simulate(1.)
    with pytest.raises(RuntimeError, match='initialize'):
        system.rhs(0., [1.])


def test_simulation_matches_analytic_solution_and_calibration_round_trip(generated, monkeypatch):
    monkeypatch.setenv('PATH', '')  # No compiler or Modelica executable available to the consumer.
    system = generated.load()
    for k in (2., 3., 2.):
        result = system.simulate(1., start_values={'k': k, 'u': 1.},
                                 outputs=['x', 'z'], output_interval=.1, tolerance=1e-8)
        expected = 1/k + (1 - 1/k)*np.exp(-k*result['time'])
        np.testing.assert_allclose(result['x'], expected, atol=2e-6, rtol=0)
        np.testing.assert_allclose(result['z'] + result['z']**3, result['x'], atol=1e-7)
    with pytest.raises(ValueError, match='initial value'):
        system.simulate(1., start_values={'typo': 2.})
    with pytest.raises(ValueError, match='Unknown outputs'):
        system.simulate(1., outputs=['typo'])


def test_python_solver_can_find_operating_point(generated):
    scipy = pytest.importorskip('scipy.optimize')
    system = generated.load()
    with system.initialize(start_values={'k': 3., 'u': 2.}) as point:
        result = scipy.root(lambda x: point.residual(0., x, [0.]), point.initial_state)
        assert result.success
        assert result.x[0] == pytest.approx(2/3)
        assert np.max(np.abs(point.residual(0., result.x, [0.]))) < 1e-10


def test_integrity_and_no_overwrite(generated, tmp_path):
    system = generated.load()
    with pytest.raises(FileExistsError):
        export_system('Probe', '', system.directory)
    destination = tmp_path / 'damaged'
    shutil.copytree(system.directory, destination)
    (destination / 'equations.xml').write_text('modified')
    with pytest.raises(ValueError, match='modified'):
        generated.System(destination)


def test_model_exchange_events(tmp_path):
    if os.environ.get('BOBLIB_TEST_PYTHON_SYSTEM') != '1':
        pytest.skip('Set BOBLIB_TEST_PYTHON_SYSTEM=1 to compile Python system fixtures')
    pytest.importorskip('fmpy')
    source = '''model PythonEventProbe
  input Real rate;
  Real x(start=0, fixed=true);
  output Integer ticks(start=0, fixed=true);
equation
  der(x)=rate;
  when sample(0, 0.2) then
    ticks = pre(ticks) + 1;
  end when;
  when x >= 0.3 then
    reinit(x, 0);
  end when;
end PythonEventProbe;
'''
    output = export_system('PythonEventProbe', source, tmp_path / 'event_system')
    from Tools.python_system import System
    system = System(output)
    with system.initialize(start_values={'rate': 1.}) as point:
        before = point.event_indicators(.2, [.2])
        after = point.event_indicators(.4, [.4])
        assert np.any(before*after < 0)
    result = system.simulate(.8, start_values={'rate': 1.}, outputs=['x', 'ticks'],
                             output_interval=.07, tolerance=1e-8)
    assert result['x'][-1] == pytest.approx(.2, abs=1e-5)
    assert max(result['x']) <= .30001
    assert result['ticks'][-1] == 5
    inputs = np.array([(0., 1.), (.4, 1.), (.4, 0.), (.8, 0.)],
                      dtype=[('time', float), ('rate', float)])
    changed = system.simulate(.8, inputs=inputs, outputs=['x'], output_interval=.07, tolerance=1e-8)
    assert changed['x'][-1] == pytest.approx(.1, abs=1e-5)


@pytest.mark.parametrize('name', ['Bad;system()', 'A B', 'A"', ''])
def test_reject_invalid_class_names(tmp_path, name):
    with pytest.raises(ValueError, match='class name'):
        export_system(name, '', tmp_path / 'system')
