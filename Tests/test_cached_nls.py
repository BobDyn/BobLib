"""Exercise the compiled cache's acceptance and fallback paths with exact systems."""
import platform
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('size', [1, 2, 10])
@pytest.mark.parametrize('profile', [False, True])
def test_cached_solver_fallbacks(tmp_path, profile, size):
    compiler = shutil.which('cc')
    omc = shutil.which('omc')
    if platform.system() != 'Linux' or not compiler or not omc:
        pytest.skip('Requires C compiler and OpenModelica runtime headers')
    install = Path(omc).resolve().parent.parent
    harness = tmp_path / 'cache_test.c'
    harness.write_text(r'''
#include "cached_nls.c"
#include <assert.h>
static double slope=2., target=3.;
static int strict(DATA*d,threadData_t*t) { (void)d; (void)t; return 0; }
static int nonlinear;
static int original_calls, throw_perturbation, fail_restore, restore_pending;
static void equations(RESIDUAL_USERDATA *u,const double*x,double*f,const int*flag) {
  (void)flag;
  for(int i=0;i<TEST_N;i++)u->data->localData[0]->realVars[i]=x[i];
  if(restore_pending && x[0]==target) {
    restore_pending=0;
    longjmp(*u->threadData->simulationJumpBuffer,1);
  }
  if(throw_perturbation && x[0]>target) {
    restore_pending=fail_restore;
    longjmp(*u->threadData->simulationJumpBuffer,1);
  }
  for(int i=0;i<TEST_N;i++)f[i]=nonlinear ? x[i]*x[i]-target*target : slope*(x[i]-target);
}
static NLS_SOLVER_STATUS ordinary(DATA*d,threadData_t*t,NONLINEAR_SYSTEM_DATA*s) {
  original_calls++;
  for(int i=0;i<TEST_N;i++)s->nlsx[i]=target;
  double f[TEST_N];int flag=1;
  RESIDUAL_USERDATA u={.data=d,.threadData=t,.solverData=NULL};
  equations(&u,s->nlsx,f,&flag);
  return NLS_SOLVED;
}
int main(void) {
  DATA d={0};SIMULATION_INFO info={0};threadData_t td={0};
  SIMULATION_DATA local={0};SIMULATION_DATA *locals[]={&local};
  double values[TEST_N]={0},x[TEST_N]={0},guess[TEST_N]={0},nominal[TEST_N];
  for(int i=0;i<TEST_N;i++)nominal[i]=1.;
  local.realVars=values;d.localData=locals;d.simulationInfo=&info;
  NLS_USERDATA user={.solverData=NULL};DATA_HYBRD hybrid={.userData=&user};
  NONLINEAR_SYSTEM_DATA s={.size=TEST_N,.nlsx=x,.nlsxExtrapolation=guess,
    .nominal=nominal,.solverData=&hybrid,.residualFunc=equations};
  original_solver=ordinary;
  assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && original_calls==1);
  assert(caches[0].valid);
  target=4.;
  assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && original_calls==1 && hits==1);
  for(int i=0;i<TEST_N;i++)assert(fabs(x[i]-target)<1e-11 && fabs(values[i]-target)<1e-11);
  /* A stale factorization cannot accept an unconverged root. */
  slope=200.;target=5.;
  assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && original_calls==2);
  assert(fabs(x[0]-5.)<1e-11);
  /* NaN factors must not pass fmax-based convergence checks. */
  caches[0].lu[0]=NAN;target=6.;
  assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && original_calls==3);
  /* Event calls use the original solver and invalidate the matrix. */
  info.discreteCall=1;
  assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && original_calls==4 && !caches[0].valid);
  info.discreteCall=0;throw_perturbation=1;
  assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && original_calls==5 && !caches[0].valid);
  assert(values[0]==target); /* failed column restored */
  throw_perturbation=0;slope=0.;
  assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && original_calls==6 && !caches[0].valid);
  assert(values[0]==target); /* singular Jacobian also restored */
  info.initial=1;
  assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && original_calls==7);
  /* Failed restoration must re-enter the original solver, not claim success. */
  info.initial=0; slope=2.; throw_perturbation=1; fail_restore=1;
  assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && original_calls==9);
  assert(!caches[0].valid && values[0]==target);

  /* Cache reuse preserves each selected branch; events choose the new branch
   * through the original solver before any cached continuous iteration. */
  throw_perturbation=fail_restore=0; nonlinear=1;
  for(int sign=-1;sign<=1;sign+=2) {
    target=sign; info.discreteCall=1;
    assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && !caches[0].valid);
    info.discreteCall=0;
    for(int i=0;i<TEST_N;i++)guess[i]=target;
    assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && caches[0].valid);
    target=sign*1.001;
    for(int i=0;i<TEST_N;i++)guess[i]=sign*1.0005;
    int before=original_calls;
    assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && original_calls==before);
    for(int i=0;i<TEST_N;i++)assert(fabs(x[i]-target)<1e-10);
  }
  /* Strict tearing retains its original constraint/branch selection path. */
  s.strictTearingFunctionCall=strict;
  int before_strict=original_calls;
  assert(solveHybrd(&d,&td,&s)==NLS_SOLVED && original_calls==before_strict+1);
  assert(td.simulationJumpBuffer==NULL);
  return 0;
}
''')
    binary = tmp_path / 'cache_test'
    subprocess.run([compiler, f'-DTEST_N={size}', *(['-DBOBLIB_PROFILE_NLS'] if profile else []),
                    '-O2', '-Wall', '-Wextra', '-Werror',
                    f'-I{ROOT / "Tools/native"}', f'-I{install / "include/omc/c"}',
                    f'-I{install / "include/omc"}', str(harness), '-o', str(binary),
                    f'-L{install / "lib/omc"}', f'-Wl,-rpath,{install / "lib/omc"}',
                    '-llapack', '-lOpenModelicaRuntimeC', '-ldl', '-lm'], check=True, capture_output=True, text=True)
    subprocess.run([str(binary)], check=True, capture_output=True, text=True, timeout=10)
