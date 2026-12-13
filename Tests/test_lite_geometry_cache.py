"""Check full-vehicle geometry memoization across every key field and threads."""
import ctypes
import shutil
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pytest


def test_complete_key_and_thread_isolation(tmp_path):
    compiler = shutil.which('cc')
    if compiler is None:
        pytest.skip('C compiler required')
    root = Path(__file__).resolve().parents[1]
    (tmp_path / 'ModelicaUtilities.h').write_text('void ModelicaError(const char *message);\n')
    source = '#include <stdlib.h>\n#include "BobLibLiteKinematics.h"\n'
    source += 'void ModelicaError(const char *message) { (void)message; abort(); }\n'
    for name, function in [('cached', 'BobLib_liteVehicleKinematics'),
                           ('direct', 'BobLib_liteVehicleKinematicsUncached')]:
        source += f'''void {name}(const double *p,double *v) {{
          {function}(p,p+3,p+6,p+15,p+96,p+144,p+168,p+174,p+180,
          v,v+17,v+170,v+221,v+374,v+680,v+986,v+1037,v+1088,v+1139,v+1190);
        }}\n'''
    (tmp_path / 'probe.c').write_text(source)
    library = tmp_path / 'probe.so'
    subprocess.run([compiler, '-std=c11', '-O2', '-shared', '-fPIC',
                    '-I'+str(tmp_path), '-I'+str(root/'BobLib/Resources/Include'),
                    str(tmp_path/'probe.c'), '-lm', '-o', str(library)], check=True)
    native = ctypes.CDLL(str(library))
    reference = tmp_path / 'reference.so'
    original_dir = tmp_path/'original'
    original_dir.mkdir()
    (original_dir/'probe.c').write_text(source)
    subprocess.run([compiler, '-std=c11', '-O2', '-shared', '-fPIC',
                    '-DBOBLIB_DISABLE_GEOMETRY_CACHE',
                    '-I'+str(root/'BobLib/Resources/Include'), '-I'+str(tmp_path),
                    str(original_dir/'probe.c'), '-lm', '-o', str(reference)], check=True)
    uncached = ctypes.CDLL(str(reference))
    pointer = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
    for name in ('cached', 'direct'):
        getattr(native, name).argtypes = [pointer, pointer]
        getattr(native, name).restype = None
    uncached.direct.argtypes = [pointer, pointer]
    uncached.direct.restype = None
    geometry = [.2,.2,.1, -.2,.2,.1, .15,.2,.3, -.15,.2,.3,
                0,.6,.1, 0,.55,.3, .05,.58,.2, 0,.65,.2]
    centers = [0,.4,.1, 0,.375,.3, 0,.6,.2, .05,.415,.2]
    base = np.array([0,0,.2, 0,0,0] + [100,1,1,5,.1,1,1,5,.1]
                    + np.tile(np.eye(3).ravel(),9).tolist()
                    + geometry*2 + centers*2 + [.05,.25,.2]*2
                    + [.02,-.02,.02,-.02,.001,.001]
                    + [.7,-.7,.7,-.7,.01,.01])
    assert len(base) == 186

    def exercise(worker):
        cached, direct = np.empty(1202), np.empty(1202)
        for changed in range(len(base)):
            inputs = base.copy()
            inputs[174] += worker*.001
            inputs[changed] += 1e-6
            for _ in range(2):
                native.cached(inputs, cached)
                uncached.direct(inputs, direct)
                assert np.isfinite(cached).all()
                np.testing.assert_array_equal(cached, direct)
        return True

    with ThreadPoolExecutor(max_workers=4) as pool:
        assert all(pool.map(exercise, range(4)))
