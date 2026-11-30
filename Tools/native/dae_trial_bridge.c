/* Experimental Jacobian trials only. Full residual remains authoritative. */
#include "bridge.c"
#include "dae_subset.h"

static double *trialReal, *trialResidual, *trialAuxiliary;
static modelica_integer *trialInteger;
static modelica_boolean *trialBoolean, *trialRelations;
static int trialReady;

const char *bob_derivative_name(int i) {return md.realVarsData[md.nStates+i].info.name;}

int bob_prepare_trials(void) {
  if (!trialReal) {
    SAVE(trialReal,d.localData[0]->realVars,md.nVariablesReal);
    SAVE(trialInteger,d.localData[0]->integerVars,md.nVariablesInteger);
    SAVE(trialBoolean,d.localData[0]->booleanVars,md.nVariablesBoolean);
    SAVE(trialRelations,si.relations,md.nRelations);
    SAVE(trialResidual,si.daeModeData->residualVars,si.daeModeData->nResidualVars);
    SAVE(trialAuxiliary,si.daeModeData->auxiliaryVars,si.daeModeData->nAuxiliaryVars);
  } else {
    RESTORE(trialReal,d.localData[0]->realVars,md.nVariablesReal);
    RESTORE(trialInteger,d.localData[0]->integerVars,md.nVariablesInteger);
    RESTORE(trialBoolean,d.localData[0]->booleanVars,md.nVariablesBoolean);
    RESTORE(trialRelations,si.relations,md.nRelations);
    RESTORE(trialResidual,si.daeModeData->residualVars,si.daeModeData->nResidualVars);
    RESTORE(trialAuxiliary,si.daeModeData->auxiliaryVars,si.daeModeData->nAuxiliaryVars);
  }
  trialReady=1;
  return 0;
}

int bob_trial(double t,const double*x,const double*dx,const double*z,const double*u,
              const int *indices,int count,double*r) {
  if (!trialReady || count<0) return -2;
  for(int i=0;i<count;i++) if(indices[i]<0 ||
      indices[i]>=sizeof(trial_equations)/sizeof(trial_equations[0]) ||
      (i && indices[i]<=indices[i-1])) return -3;
  RESTORE(d.localData[0]->realVars,trialReal,md.nVariablesReal);
  RESTORE(d.localData[0]->integerVars,trialInteger,md.nVariablesInteger);
  RESTORE(d.localData[0]->booleanVars,trialBoolean,md.nVariablesBoolean);
  RESTORE(si.relations,trialRelations,md.nRelations);
  RESTORE(si.realVarsPre,savedRealPre,md.nVariablesReal);
  RESTORE(si.integerVarsPre,savedIntegerPre,md.nVariablesInteger);
  RESTORE(si.booleanVarsPre,savedBooleanPre,md.nVariablesBoolean);
  RESTORE(si.relationsPre,savedRelationsPre,md.nRelations);
  RESTORE(si.daeModeData->residualVars,trialResidual,si.daeModeData->nResidualVars);
  RESTORE(si.daeModeData->auxiliaryVars,trialAuxiliary,si.daeModeData->nAuxiliaryVars);
  for(int j=0;trial_real_resets[j]>=0;j++) {
    int k=si.realVarsIndex[trial_real_resets[j]];
    d.localData[0]->realVars[k]=savedReal[k];
  }
  for(int j=0;trial_integer_resets[j]>=0;j++) {
    int k=si.integerVarsIndex[trial_integer_resets[j]];
    d.localData[0]->integerVars[k]=savedInteger[k];
  }
  for(int j=0;trial_boolean_resets[j]>=0;j++) {
    int k=si.booleanVarsIndex[trial_boolean_resets[j]];
    d.localData[0]->booleanVars[k]=savedBoolean[k];
  }
  d.localData[0]->timeValue=t;
  for(int i=0;i<bob_nx();i++) {
    d.localData[0]->realVars[si.realVarsIndex[i]]=x[i];
    d.localData[0]->realVars[si.realVarsIndex[bob_nx()+i]]=dx[i];
  }
  for(int i=0;i<bob_nz();i++) d.localData[0]->realVars[si.realVarsIndex[si.daeModeData->algIndexes[i]]]=z[i];
  for(int i=0;i<bob_nu();i++) si.inputVars[i]=u[i];
  BOB_TRY_TOP()
    threadData->localRoots[LOCAL_ROOT_SIMULATION_DATA]=&d;
    d.callback->input_function(&d,threadData);
    for(int i=0;i<count;i++) trial_equations[indices[i]](&d,threadData);
  BOB_CATCH_TOP(return -1);
  memcpy(r,si.daeModeData->residualVars,bob_nr()*sizeof(double));
  return 0;
}
