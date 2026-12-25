"""Exact native geometry reuse across changing calibrations and concurrent callers."""

import ctypes
import shutil
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


# Hardpoints, mass centers and tie axis of one front left corner, in the order of the cache key.
CORNER = [
    0.2, 0.2, 0.1, -0.2, 0.2, 0.1,
    0.15, 0.2, 0.3, -0.15, 0.2, 0.3,
    0, 0.6, 0.1, 0, 0.55, 0.3, 0.05, 0.58, 0.2, 0, 0.65, 0.2,
    0.05, 0.25, 0.2,
    0, 0.4, 0.1, 0, 0.375, 0.3, 0, 0.6, 0.2, 0.05, 0.415, 0.2,
    1, 0, 0,
]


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
  /* The one-direction jets are separate code, so they check the partials. */
  double q[3]={p[0],p[2],0},rack[9]={0,0,0,p[1],p[3],0,0,0,0};
  double position[36],rotation[108],wheel[9]; int i,j,k,order=(int)p[4];
  BobLib_cornerJet(q,p+5,p+29,p+32,p+44,rack,position,rotation,wheel);
  for(i=0;i<4;i++) for(j=0;j<3;j++) {
    v[12*i+j]=position[(3*i+j)*3+order];
    for(k=0;k<3;k++) v[12*i+3+3*j+k]=rotation[((3*i+j)*3+k)*3+order];
  }
}
double wheel_component(const double *p,int axis) {
  double key[42]; BobCornerPartials scratch;
  memcpy(key,p+5,42*sizeof(double));
  return bp_time(BobLib_cornerLookup(key,p[0],p[1],&scratch)->wheel[axis],p[2],p[3],(int)p[4]);
}
double direct_wheel(const double *p,int axis) {
  double q[3]={p[0],p[2],0},rack[9]={0,0,0,p[1],p[3],0,0,0,0},position[36],rotation[108],wheel[9];
  BobLib_cornerJet(q,p+5,p+29,p+32,p+44,rack,position,rotation,wheel);
  return wheel[3*axis+(int)p[4]];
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
    for name in ("wheel_component", "direct_wheel"):
        getattr(native, name).argtypes = [pointer, ctypes.c_int]
        getattr(native, name).restype = ctypes.c_double
    native.create_context.argtypes = [pointer]
    native.create_context.restype = ctypes.c_void_p
    native.destroy_context.argtypes = [ctypes.c_void_p]
    native.destroy_context.restype = None
    native.context_component.argtypes = [ctypes.c_void_p, pointer, ctypes.c_int, ctypes.c_int]
    native.context_component.restype = ctypes.c_double
    base = [0.02, 0.001, 0.7, 0.01, 0, *CORNER]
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
                        assert native.context_component(context, inputs, entry // 12 + 1, entry % 12 + 1) == expected
                    for axis in range(3):
                        assert native.wheel_component(inputs, axis) == pytest.approx(
                            native.direct_wheel(inputs, axis), rel=2e-13, abs=2e-13
                        )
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
                assert native.context_component(context, inputs, entry//12+1, entry%12+1) == pytest.approx(
                    direct[entry], rel=1e-12, abs=1e-12)
        return True

    try:
        with ThreadPoolExecutor(max_workers=4) as pool:
            assert all(pool.map(shared_context, range(4)))
    finally:
        native.destroy_context(context)


def test_a_pose_is_evaluated_once_for_all_its_rates(tmp_path):
    """Count evaluations: rates, orders and components must share one."""
    compiler = shutil.which("cc")
    if compiler is None:
        pytest.skip("C compiler required")
    (tmp_path / "ModelicaUtilities.h").write_text("void ModelicaError(const char *message);\n")
    header = (ROOT / "BobLib/Resources/Include/BobLibCornerGeometry.h").read_text()
    start = "    BobCornerPartials *out) {\n"
    assert header.count(start) == 1
    (tmp_path / "Counted.h").write_text(header.replace(start, start + "  evaluations++;\n"))
    (tmp_path / "count.c").write_text("""#include <stdlib.h>
static int evaluations;
#include "Counted.h"
void ModelicaError(const char *message) { (void)message; abort(); }
int main(void) {
  double g[24]={.2,.2,.1,-.2,.2,.1,.15,.2,.3,-.15,.2,.3,0,.6,.1,0,.55,.3,.05,.58,.2,0,.65,.2};
  double rack[3]={.05,.25,.2},axis[3]={1,0,0};
  double centers[12]={0,.4,.1,0,.375,.3,0,.6,.2,.05,.415,.2},sum=0;
  void *c=BobLib_cornerContextCreate(g,g+3,g+6,g+9,g+12,g+15,g+18,g+21,rack,centers,axis);
  int i,order;
  for(i=0;i<20;i++) for(order=0;order<3;order++)
    sum+=BobLib_cornerContextComponent(c,.02,.001,.1*i,.01*i,order,1+i%4,1+i%12);
  if(evaluations!=1) return 1;
  /* A perturbed coordinate and the way back cost one more, not two. */
  for(i=0;i<6;i++) sum+=BobLib_cornerContextComponent(c,.02+1e-8*(i%2),.001,0,0,0,1,1);
  if(evaluations!=2) return 2;
  /* So does the other side of a central difference. */
  for(i=0;i<9;i++) sum+=BobLib_cornerContextComponent(c,.02+1e-8*(i%3-1),.001,0,0,0,1,1);
  if(evaluations!=3) return 4;
  BobLib_cornerContextDestroy(c);
  return sum==sum ? 0 : 3;
}
""")
    program = tmp_path / "count"
    subprocess.run([compiler, "-std=c11", "-O2", f"-I{tmp_path}", str(tmp_path / "count.c"),
                    "-lm", "-o", str(program)], check=True)
    assert subprocess.run([str(program)]).returncode == 0


def test_threads_never_share_a_pose(tmp_path):
    """Threads in C, because calls from Python rarely overlap. Each checks against its own first pass."""
    compiler = shutil.which("cc")
    if compiler is None:
        pytest.skip("C compiler required")
    (tmp_path / "ModelicaUtilities.h").write_text("void ModelicaError(const char *message);\n")
    (tmp_path / "threads.c").write_text('''#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include "BobLibCornerGeometry.h"
void ModelicaError(const char *message) { fputs(message,stderr); exit(2); }
enum { THREADS=4, POSES=5, ROUNDS=4000 };
static const double hardpoints[42]={POINTS};
static pthread_barrier_t start;
static void *work(void *argument) {
  double key[42], expected[POSES][48], value[48]; long wrong=0; int thread=(int)(size_t)argument,i,k,n;
  BobCornerConstants constants; BobCornerPartials partials;
  memcpy(key,hardpoints,sizeof key);
  BobLib_cornerConstants(key,&constants);
  for(k=0;k<POSES;k++) {
    BobLib_cornerPartials(&constants,.01*k+.003*thread,0,&partials);
    for(i=0;i<48;i++) expected[k][i]=bp_component(&partials,1,0,1,i/12+1,i%12+1);
  }
  pthread_barrier_wait(&start);
  for(n=0;n<ROUNDS;n++) for(k=0;k<POSES;k++) {
    const BobCornerPartials *p=BobLib_cornerLookup(key,.01*k+.003*thread,0,&partials);
    for(i=0;i<48;i++) value[i]=bp_component(p,1,0,1,i/12+1,i%12+1);
    if(memcmp(value,expected[k],sizeof value)) wrong++;
  }
  return (void *)wrong;
}
int main(void) {
  pthread_t threads[THREADS]; long i,wrong=0; void *result;
  pthread_barrier_init(&start,NULL,THREADS);
  for(i=0;i<THREADS;i++) pthread_create(&threads[i],NULL,work,(void *)i);
  for(i=0;i<THREADS;i++) { pthread_join(threads[i],&result); wrong+=(long)result; }
  printf("%ld wrong\\n",wrong);
  return wrong!=0;
}
'''.replace("POINTS", ",".join(map(repr, CORNER))))
    binary = tmp_path / "threads"
    subprocess.run([compiler, "-std=c11", "-D_GNU_SOURCE", "-O2", "-pthread", "-I" + str(tmp_path),
                    "-I" + str(ROOT / "BobLib/Resources/Include"), str(tmp_path / "threads.c"),
                    "-lm", "-o", str(binary)], check=True)
    result = subprocess.run([str(binary)], capture_output=True, text=True, timeout=60, check=False)
    assert result.returncode == 0, result.stdout + result.stderr
