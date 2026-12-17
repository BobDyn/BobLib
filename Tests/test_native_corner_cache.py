"""Exact native geometry reuse across changing calibrations and concurrent callers."""

import ctypes
import shutil
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def test_native_cache_keys_and_thread_isolation(tmp_path):
    compiler = shutil.which("cc")
    if compiler is None:
        pytest.skip("C compiler required")
    (tmp_path / "ModelicaUtilities.h").write_text("void ModelicaError(const char *message);\n")
    (tmp_path / "cache.c").write_text('''#include <stdlib.h>
#include "BobLibCornerGeometry.h"
void ModelicaError(const char *message) { (void)message; abort(); }
void cached(const double *p,double *v) {
  BobLib_cornerPackedFields(p[0],p[1],p[2],p[3],p+5,p+8,p+11,p+14,
    p+17,p+20,p+23,p+26,p+29,p+32,p+44,(int)p[4],v);
}
void direct(const double *p,double *v) {
  double q[3]={p[0],p[2],0},rack[9]={0,0,0,p[1],p[3],0,0,0,0};
  BobLib_cornerPacked(q,p+5,p+29,p+32,p+44,rack,(int)p[4],v);
}
double component(const double *p,int body,int entry) {
  return BobLib_cornerComponentFields(p[0],p[1],p[2],p[3],p+5,p+8,p+11,p+14,
    p+17,p+20,p+23,p+26,p+29,p+32,p+44,(int)p[4],body,entry);
}
void *create_context(const double *p) {
  return BobLib_cornerContextCreate(p+5,p+8,p+11,p+14,p+17,p+20,p+23,p+26,p+29,p+32,p+44);
}
void destroy_context(void *context) { BobLib_cornerContextDestroy(context); }
double context_component(void *context,const double *p,int body,int entry) {
  return BobLib_cornerContextComponent(context,p[0],p[1],p[2],p[3],(int)p[4],body,entry);
}
''')
    library = tmp_path / "cache.so"
    subprocess.run([compiler, "-std=c11", "-O3", "-shared", "-fPIC",
                    "-I" + str(tmp_path), "-I" + str(ROOT / "BobLib/Resources/Include"),
                    str(tmp_path / "cache.c"), "-lm", "-o", str(library)], check=True)
    native = ctypes.CDLL(str(library))
    pointer = ctypes.POINTER(ctypes.c_double)
    for name in ("cached", "direct"):
        getattr(native, name).argtypes = [pointer, pointer]
        getattr(native, name).restype = None
    native.component.argtypes = [pointer, ctypes.c_int, ctypes.c_int]
    native.component.restype = ctypes.c_double
    native.create_context.argtypes = [pointer]
    native.create_context.restype = ctypes.c_void_p
    native.destroy_context.argtypes = [ctypes.c_void_p]
    native.destroy_context.restype = None
    native.context_component.argtypes = [ctypes.c_void_p, pointer, ctypes.c_int, ctypes.c_int]
    native.context_component.restype = ctypes.c_double
    base = [0.02, 0.001, 0.7, 0.01, 0,
            0.2, 0.2, 0.1, -0.2, 0.2, 0.1,
            0.15, 0.2, 0.3, -0.15, 0.2, 0.3,
            0, 0.6, 0.1, 0, 0.55, 0.3, 0.05, 0.58, 0.2, 0, 0.65, 0.2,
            0.05, 0.25, 0.2,
            0, 0.4, 0.1, 0, 0.375, 0.3, 0, 0.6, 0.2, 0.05, 0.415, 0.2,
            1, 0, 0]
    assert len(base) == 47

    def exercise(worker):
        inputs = (ctypes.c_double * 47)()
        cached = (ctypes.c_double * 48)()
        direct = (ctypes.c_double * 48)()
        for order in range(3):
            for changed in range(47):
                values = base.copy()
                values[0] += worker * 0.001
                values[4] = order
                if changed != 4:
                    values[changed] += 1e-6
                inputs[:] = values
                for _ in range(2):
                    native.cached(inputs, cached)
                    native.direct(inputs, direct)
                    assert list(cached) == pytest.approx(list(direct), rel=2e-13, abs=2e-13)
                context = native.create_context(inputs)
                assert context
                try:
                    for entry in range(48):
                        expected = pytest.approx(direct[entry], rel=2e-13, abs=2e-13)
                        assert native.component(inputs, entry // 12 + 1, entry % 12 + 1) == expected
                        assert native.context_component(context, inputs, entry // 12 + 1, entry % 12 + 1) == expected
                    # The native object owns its calibration independently of caller storage.
                    inputs[5] += 0.01
                    assert native.context_component(context, inputs, 1, 1) == pytest.approx(direct[0], rel=2e-13, abs=2e-13)
                finally:
                    native.destroy_context(context)
        return True

    with ThreadPoolExecutor(max_workers=4) as pool:
        assert all(pool.map(exercise, range(4)))

    # The same external object may also be queried by concurrent evaluators.
    context = native.create_context((ctypes.c_double * 47)(*base))
    assert context

    def shared_context(worker):
        inputs = (ctypes.c_double * 47)(*base)
        direct = (ctypes.c_double * 48)()
        for trial in range(60):
            inputs[0] = base[0] + worker*.001 + trial*1e-6
            inputs[1] = base[1] + trial*1e-7
            inputs[2] = base[2] + worker*.01
            inputs[3] = base[3] + trial*1e-5
            inputs[4] = trial % 3
            native.direct(inputs, direct)
            for entry in range(48):
                assert native.context_component(context, inputs, entry//12+1, entry%12+1) == direct[entry]
        return True

    try:
        with ThreadPoolExecutor(max_workers=4) as pool:
            assert all(pool.map(shared_context, range(4)))
    finally:
        native.destroy_context(context)
