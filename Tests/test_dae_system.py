"""Exercise compiled residuals against a nonlinear DAE with two algebraic branches."""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.skipif(shutil.which('omc') is None, reason='OpenModelica required')
@pytest.mark.parametrize('lto,dependency_trials', [(False, False), (True, False), (True, True)])
def test_native_dae_branches_jacobian_and_implicit_step(tmp_path, lto, dependency_trials):
    package = tmp_path / 'native_probe'
    source = tmp_path / 'Probe.mo'
    source.write_text('''model Probe
      function pair
        input Real a;
        output Real b[2];
        output Real c;
      algorithm
        b := {a,-a};
        c := a*a;
        annotation(Inline=false);
      end pair;
      Real vector[2];
      output Real squared;
      output Real vectorTrace;
      input Real u;
      Real x(start=1,fixed=true);
      Real z(start=1);
      output Real twice;
      output Real rootX;
      discrete Real held(start=1,fixed=true);
      output Real history;
      Boolean high(start=false,fixed=true);
    equation
      (vector,squared)=pair(x);
      vectorTrace=vector[1]+2*vector[2];
      rootX=sqrt(x);
      history=held*x;
      when x>1.5 then held=x; end when;
      der(x)=-z+u;
      z*z+x*z=2+squared+vector[1]*vector[2];
      twice=2*x;
      when x>1.5 then high=true; end when;
    end Probe;
    ''')
    subprocess.run([sys.executable, str(ROOT / 'Tools/export_dae_system.py'),
                    'Probe', str(package), '--source', str(source), *(['--lto'] if lto else []),
                    *(['--dependency-trials'] if dependency_trials else [])],
                   check=True, capture_output=True, text=True, timeout=120)
    # Runtime globals are deliberately confined to this fresh interpreter.
    check = '''
import numpy as np
from scipy.optimize import root
from native_probe import load
s=load()
assert s.nx == s.nz == s.nu == 1 and s.nr == 2
assert s.state_names == ('x',) and s.algebraic_names == ('z',)
assert s.input_names == ('u',)
s.residual(0,[1.25],[0],[1])
assert s.read(['twice'])['twice'] == 2.5
for dx,z in [(-1,1),(2,-2),(-1,1)]:
    np.testing.assert_allclose(s.residual(0,[1],[dx],[z],[0]),0,atol=1e-14)
np.testing.assert_allclose(s.residual(0,[1],[0],[0],[0]),[2,0])
np.testing.assert_allclose(s.residual(0,[1],[0],[1],[1]),0)
np.testing.assert_allclose(s.jacobian(0,[1],[-1],[1],[0]).toarray(),[[-1,-3],[0,-1]],atol=1e-6)
np.testing.assert_allclose(s.jacobian(0,[1],[-1],[1],[0],derivative_factor=10).toarray(),[[-1,-3],[-10,-1]],atol=1e-6)
np.testing.assert_allclose(s.jacobian(0,[1],[-1],[1],[0],state_factor=0,derivative_factor=1).toarray(),[[0,-3],[-1,-1]],atol=1e-6)
for x,z in [(1,1),(1,-2),(1.25,.8)]:
    full=s.jacobian(0,[x],[-z],[z],[0])
    block=s.algebraic_jacobian(0,[x],[-z],[z],[0])
    assert block.shape == (2,1)
    np.testing.assert_allclose(block.toarray(),full[:,1:].toarray(),atol=1e-6)
    np.testing.assert_allclose(block.toarray(),[[-2*z-x],[-1]],atol=1e-6)
for seed,expected in [(1.2,1),(-2.2,-2)]:
    point=s.solve_consistent(x=[1],xdot=[0],z=[seed])
    np.testing.assert_allclose(point['z'],[expected],atol=1e-7)
    np.testing.assert_allclose(point['xdot'],[-expected],atol=1e-7)
# Solve the coupled backward-Euler equations in Python, preserving the branch.
h=.01
sol=root(lambda y:s.residual(h,y[:1],(y[:1]-1)/h,y[1:],[0]),[.99,1],
         jac=lambda y:s.jacobian(h,y[:1],(y[:1]-1)/h,y[1:],[0],derivative_factor=1/h).toarray())
assert sol.success
np.testing.assert_allclose(s.residual(h,sol.x[:1],(sol.x[:1]-1)/h,sol.x[1:],[0]),0,atol=1e-9)
assert 0.98 < sol.x[0] < 1 and sol.x[1] > 0
assert s.read(['high'])['high'] == 0
if hasattr(s, 'prepare_trials'):
    # Cross a pending real-discrete assignment in both directions without
    # accepting an event; compare every residual and history output to full calls.
    for baseline in [1., 2.]:
        for trial in [1., 2., 1.5, np.nextafter(1.5,2.)]:
            s.prepare_trials(0,[baseline],[0],[1],[0])
            got=s.trial_residual(0,[trial],[0],[1],[0])
            outputs=s.read(['history','held','high','squared','vectorTrace'])
            expected=s.residual(0,[trial],[0],[1],[0])
            np.testing.assert_array_equal(got,expected)
            assert outputs==s.read(['history','held','high','squared','vectorTrace'])
            try: s.trial_residual(0,[trial],[0],[1],[0])
            except RuntimeError: pass
            else: raise AssertionError('Stale trial baseline accepted')
s.residual(0,[1],[0],[1])
before=s.mode_signature()
checkpoint=s.frozen_checkpoint()
np.testing.assert_array_equal(s.update_mode(0,[2],[0],[1]),[2])
assert s.read(['high'])['high'] == 1
assert s.read(['held'])['held'] == 2
assert s.mode_signature() != before
s.residual(0,[1],[0],[1])
assert s.read(['high'])['high'] == 1
if hasattr(s, 'prepare_trials'):
    s.prepare_trials(0,[2],[0],[1],[0])
s.restore_frozen(checkpoint)
if hasattr(s, 'trial_residual'):
    try: s.trial_residual(0,[2],[0],[1],[0])
    except RuntimeError: pass
    else: raise AssertionError('Restoring a mode did not invalidate trials')
s.residual(0,[1],[0],[1])
assert s.read(['high'])['high'] == 0
assert s.mode_signature() == before
assert s.read(['held'])['held'] == 1
np.testing.assert_array_equal(s.update_mode(0,[2],[0],[1]),[2])
assert s.read(['high'])['high'] == 1
# A native exception must restore the caller TLS and leave the next call usable.
for _ in range(3):
    try: s.residual(0,[-1],[0],[1])
    except RuntimeError: pass
    else: raise AssertionError('Native domain error did not propagate')
    np.testing.assert_allclose(s.residual(0,[1],[-1],[1]),0,atol=1e-14)
from concurrent.futures import ThreadPoolExecutor
with ThreadPoolExecutor(max_workers=1) as executor:
    try: executor.submit(s.residual,0,[1],[-1],[1]).result()
    except RuntimeError: pass
    else: raise AssertionError('Foreign-thread call accepted')
for args in [(0,[],[0],[1]),(0,[float('nan')],[0],[1])]:
    try: s.residual(*args)
    except ValueError: pass
    else: raise AssertionError('Invalid input accepted')
try: load()
except RuntimeError: pass
else: raise AssertionError('Second runtime instance accepted')
'''
    env = dict(os.environ, PYTHONPATH=str(tmp_path), OPENBLAS_NUM_THREADS='1')
    subprocess.run([sys.executable, '-c', check], env=env, check=True,
                   capture_output=True, text=True, timeout=30)
    assert json.loads((package / 'system.json').read_text())['interface'] == 'native_dae'
    assert not list(package.rglob('*.fmu'))
