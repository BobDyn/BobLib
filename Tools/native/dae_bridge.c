/* Python bridge to OpenModelica's native DAE residuals (not FMI).
 * Runtime ABI is compiler-version-specific. One instance per worker process.
 * Residual calls hold the initialized discrete mode and pre-values fixed.
 */
#include "model_model.h"
#include "model_16dae.h"
#include "simulation/simulation_runtime.h"
#include "simulation/solver/initialization/initialization.h"
#include "simulation/solver/dae_mode.h"
#include "simulation/solver/model_help.h"
#include <stdint.h>

static DATA d;
static MODEL_DATA md;
static SIMULATION_INFO si;
static int initialized;
/* This instance is confined to its initializing thread by the Python API.
 * Cache stack bounds once; preserve the caller's TLS and retain per-call
 * exception/overflow jump buffers. Repeated pthread stack discovery dominates
 * small residual calls when invoked from Python without an existing context.
 */
static threadData_t runtimeContext;
#define BOB_TRY_TOP() { \
  threadData_t *callerContext = pthread_getspecific(mmc_thread_data_key); \
  pthread_setspecific(mmc_thread_data_key, &runtimeContext); \
  MMC_TRY_TOP()
#define BOB_CATCH_TOP(action) \
  MMC_CATCH_TOP(pthread_setspecific(mmc_thread_data_key, callerContext); action); \
  pthread_setspecific(mmc_thread_data_key, callerContext); \
}
static char **inputNames;
static double *savedReal, *savedRealPre;
static modelica_integer *savedInteger, *savedIntegerPre;
static modelica_boolean *savedBoolean, *savedBooleanPre, *savedRelations, *savedRelationsPre;
extern void model_setupDataStruc(DATA*, threadData_t*);

#define SAVE(dst, src, count) do { \
  dst = malloc((count)*sizeof(*(src))); \
  if (count) memcpy(dst, src, (count)*sizeof(*(src))); \
} while(0)
#define RESTORE(dst, src, count) do { \
  if (count) memcpy(dst, src, (count)*sizeof(*(src))); \
} while(0)

/* Snapshot only the frozen residual/event arrays, not an integrator checkpoint. */
size_t bob_frozen_size(void) {
  return 2*(md.nVariablesReal*sizeof(double)
    + md.nVariablesInteger*sizeof(modelica_integer)
    + md.nVariablesBoolean*sizeof(modelica_boolean)
    + md.nRelations*sizeof(modelica_boolean));
}
void bob_frozen_copy(unsigned char *buffer, int restore) {
#define COPY_FROZEN(a,n) do { \
  size_t bytes=(n)*sizeof(*(a)); \
  if(bytes) {if(restore) memcpy(a,buffer,bytes); else memcpy(buffer,a,bytes);} \
  buffer+=bytes; \
} while(0)
  COPY_FROZEN(savedReal,md.nVariablesReal);
  COPY_FROZEN(savedRealPre,md.nVariablesReal);
  COPY_FROZEN(savedInteger,md.nVariablesInteger);
  COPY_FROZEN(savedIntegerPre,md.nVariablesInteger);
  COPY_FROZEN(savedBoolean,md.nVariablesBoolean);
  COPY_FROZEN(savedBooleanPre,md.nVariablesBoolean);
  COPY_FROZEN(savedRelations,md.nRelations);
  COPY_FROZEN(savedRelationsPre,md.nRelations);
#undef COPY_FROZEN
}

int bob_init(int argc, char **argv) {
  if (initialized) return -2;
  initialized = 1;
  d.modelData=&md; d.simulationInfo=&si;
  MMC_INIT(0);
  mmc_init_stackoverflow(&runtimeContext);
  omc_alloc_interface.init();
  measure_time_flag=0;
  compiledInDAEMode=1;
  int status = -1;
  BOB_TRY_TOP()
    model_setupDataStruc(&d, threadData);
    status=_main_initRuntimeAndSimulation(argc,argv,&d,threadData);
    if (!status) status=initialization(&d,threadData,"symbolic",NULL,0.0);
  BOB_CATCH_TOP(return -1);
  if (status) return status;
  inputNames=calloc(md.nInputVars,sizeof(char*));
  d.callback->inputNames(&d,inputNames);
  SAVE(savedReal,d.localData[0]->realVars,md.nVariablesReal);
  SAVE(savedRealPre,si.realVarsPre,md.nVariablesReal);
  SAVE(savedInteger,d.localData[0]->integerVars,md.nVariablesInteger);
  SAVE(savedIntegerPre,si.integerVarsPre,md.nVariablesInteger);
  SAVE(savedBoolean,d.localData[0]->booleanVars,md.nVariablesBoolean);
  SAVE(savedBooleanPre,si.booleanVarsPre,md.nVariablesBoolean);
  SAVE(savedRelations,si.relations,md.nRelations);
  SAVE(savedRelationsPre,si.relationsPre,md.nRelations);
  return 0;
}
int bob_nx(void) {return md.nStates;}
int bob_nz(void) {return si.daeModeData->nAlgebraicDAEVars;}
int bob_nr(void) {return si.daeModeData->nResidualVars;}
int bob_nu(void) {return md.nInputVars;}
int bob_nnz(void) {return si.daeModeData->sparsePattern->numberOfNonZeros;}
const char *bob_input_name(int i) {return inputNames[i];}
uint64_t bob_mode_signature(void) {
  uint64_t h=14695981039346656037ULL;
#define HASH_VALUES(a,n) for(int i=0;i<(n);i++) {h^=(uint64_t)(a)[i];h*=1099511628211ULL;}
  HASH_VALUES(d.localData[0]->booleanVars,md.nVariablesBoolean)
  HASH_VALUES(si.booleanVarsPre,md.nVariablesBoolean)
  HASH_VALUES(d.localData[0]->integerVars,md.nVariablesInteger)
  HASH_VALUES(si.integerVarsPre,md.nVariablesInteger)
  HASH_VALUES(si.relations,md.nRelations)
  HASH_VALUES(si.relationsPre,md.nRelations)
#undef HASH_VALUES
  return h;
}
int bob_find(const char *name, int kind) {
  if(kind==0) for(int i=0;i<md.nVariablesReal;i++) if(!strcmp(name,md.realVarsData[i].info.name)) return i;
  if(kind==1) for(int i=0;i<md.nParametersReal;i++) if(!strcmp(name,md.realParameterData[i].info.name)) return i;
  if(kind==2) for(int i=0;i<md.nVariablesBoolean;i++) if(!strcmp(name,md.booleanVarsData[i].info.name)) return i;
  if(kind==3) for(int i=0;i<md.nVariablesInteger;i++) if(!strcmp(name,md.integerVarsData[i].info.name)) return i;
  return -1;
}
double bob_read(int index,int kind) {
  if(kind==0) return d.localData[0]->realVars[si.realVarsIndex[index]];
  if(kind==1) return si.realParameter[si.realParamsIndex[index]];
  if(kind==3) return d.localData[0]->integerVars[si.integerVarsIndex[index]];
  return d.localData[0]->booleanVars[si.booleanVarsIndex[index]];
}
/* Explicit event iteration, never performed inside a residual/Jacobian trial. */
int bob_update_mode(double *states) {
  int status=0;
  int (*previous)(DATA*,threadData_t*)=d.callback->functionDAE;
  d.callback->functionDAE=evaluateDAEResiduals_wrapperEventUpdate;
  BOB_TRY_TOP()
    threadData->localRoots[LOCAL_ROOT_SIMULATION_DATA]=&d;
    updateDiscreteSystem(&d,threadData);
  BOB_CATCH_TOP(status=-1);
  d.callback->functionDAE=previous;
  si.discreteCall=0;
  if(status) return status;
  RESTORE(savedReal,d.localData[0]->realVars,md.nVariablesReal);
  RESTORE(savedRealPre,si.realVarsPre,md.nVariablesReal);
  RESTORE(savedInteger,d.localData[0]->integerVars,md.nVariablesInteger);
  RESTORE(savedIntegerPre,si.integerVarsPre,md.nVariablesInteger);
  RESTORE(savedBoolean,d.localData[0]->booleanVars,md.nVariablesBoolean);
  RESTORE(savedBooleanPre,si.booleanVarsPre,md.nVariablesBoolean);
  RESTORE(savedRelations,si.relations,md.nRelations);
  RESTORE(savedRelationsPre,si.relationsPre,md.nRelations);
  for(int i=0;i<bob_nx();i++) states[i]=savedReal[si.realVarsIndex[i]];
  return 0;
}
const char *bob_name(int i) {
  int k=i<md.nStates ? i : si.daeModeData->algIndexes[i-md.nStates];
  return md.realVarsData[k].info.name;
}
void bob_initial(double *x, double *dx, double *z) {
  for(int i=0;i<bob_nx();i++) {
    x[i]=savedReal[si.realVarsIndex[i]];
    dx[i]=savedReal[si.realVarsIndex[bob_nx()+i]];
  }
  for(int i=0;i<bob_nz();i++) z[i]=savedReal[si.realVarsIndex[si.daeModeData->algIndexes[i]]];
}
void bob_pattern(int *ptr, int *rows, int *colors) {
  SPARSE_PATTERN *p=si.daeModeData->sparsePattern;
  for(int i=0;i<=bob_nr();i++) ptr[i]=p->leadindex[i];
  for(int i=0;i<bob_nnz();i++) rows[i]=p->index[i];
  for(int i=0;i<bob_nr();i++) colors[i]=p->colorCols[i];
}
int bob_res(double t,const double*x,const double*dx,const double*z,const double*u,double*r) {
  RESTORE(d.localData[0]->realVars,savedReal,md.nVariablesReal);
  RESTORE(si.realVarsPre,savedRealPre,md.nVariablesReal);
  RESTORE(d.localData[0]->integerVars,savedInteger,md.nVariablesInteger);
  RESTORE(si.integerVarsPre,savedIntegerPre,md.nVariablesInteger);
  RESTORE(d.localData[0]->booleanVars,savedBoolean,md.nVariablesBoolean);
  RESTORE(si.booleanVarsPre,savedBooleanPre,md.nVariablesBoolean);
  RESTORE(si.relations,savedRelations,md.nRelations);
  RESTORE(si.relationsPre,savedRelationsPre,md.nRelations);
  d.localData[0]->timeValue=t;
  for(int i=0;i<bob_nx();i++) {
    d.localData[0]->realVars[si.realVarsIndex[i]]=x[i];
    d.localData[0]->realVars[si.realVarsIndex[bob_nx()+i]]=dx[i];
  }
  for(int i=0;i<bob_nz();i++) d.localData[0]->realVars[si.realVarsIndex[si.daeModeData->algIndexes[i]]]=z[i];
  for(int i=0;i<bob_nu();i++) si.inputVars[i]=u[i];
  int status=-1;
  BOB_TRY_TOP()
    threadData->localRoots[LOCAL_ROOT_SIMULATION_DATA]=&d;
    d.callback->input_function(&d,threadData);
    status=si.daeModeData->evaluateDAEResiduals(&d,threadData,EVAL_DYNAMIC | EVAL_ALGEBRAIC);
  BOB_CATCH_TOP(return -1);
  memcpy(r,si.daeModeData->residualVars,bob_nr()*sizeof(double));
  return status;
}
