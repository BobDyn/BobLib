/* Research persistent IDA driver for the recognized single-clutch vehicle DAE.
   Model equations remain in the frozen OpenModelica library. Only the two
   friction constitutive rows use explicit sticking/sliding active sets.
   Root localization covers this clutch. General queued time events are outside
   this research driver's contract. */
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <ida/ida.h>
#include <ida/ida_ls.h>
#include <nvector/nvector_serial.h>
#include <sunmatrix/sunmatrix_dense.h>
#include <sunlinsol/sunlinsol_dense.h>
#include "stepper_config.h"
extern int bob_res(double,const double*,const double*,const double*,const double*,double*);
extern double bob_read(int,int);
extern int bob_update_mode(double*);
extern uint64_t bob_mode_signature(void);
#if ELIMINATE_ELECTRICAL
extern int bob_res_electrical(double,const double*,const double*,const double*,const double*,double*,double*);
static double projected[NZ],electrical_initial[NZ];
#endif
static SUNContext context;
static void *memory;
static N_Vector values,derivatives,ids,absolute;
static SUNMatrix matrix;
static SUNLinearSolver linear;
static double input_start[NU],input_end[NU],start_time,end_time;
static int mode,prepared,in_consistency;
static long counts[8],previous_iterations;
static double event_trace[2048][5];
static int event_count;
int lite_ida_events(double *out) {
  if(out) memcpy(out,event_trace,event_count*sizeof(event_trace[0]));
  return event_count;
}
#if IDA_REUSE_JACOBIAN
static double cached_jacobian[NR*NR],derivative_basis[NR*NX],cached_cj,last_jacobian_time;
static int jacobian_valid,jacobian_reuses,reuse_cooldown;
static long cached_convergence_failures,cached_error_failures;
#endif
static void inputs(double t,double *u) {
  double f=end_time>start_time?fmax(0,fmin(1,(t-start_time)/(end_time-start_time))):0;
  for(int i=0;i<NU;i++) u[i]=input_start[i]+f*(input_end[i]-input_start[i]);
}
static int residual_raw(double t,const double *y,const double *yp,double *r) {
  double u[NU];inputs(t,u);counts[0]++;
#if ELIMINATE_ELECTRICAL
  if(bob_res_electrical(t,y,yp,y+NX,u,r,projected)) return -1;
  for(int i=0;i<ELECTRICAL_COUNT;i++) {
    int col=electrical_columns[i];
    if(!isfinite(r[electrical_rows[i]]) || fabs(r[electrical_rows[i]])>1e-5) return -1;
    r[electrical_rows[i]]=y[col]-electrical_initial[col-NX];
  }
#else
  if(bob_res(t,y,yp,y+NX,u,r)) return -1;
#endif
  double torque=bob_read(TORQUE_INDEX,0);
  r[CLUTCH_ROW]=mode?bob_read(SA_INDEX,0):y[CLUTCH_STATE];
  r[TORQUE_ROW]=(mode?mode*bob_read(SLIDING_INDEX,0):bob_read(SA_INDEX,0))-torque;
  return 0;
}
static int residual(sunrealtype t,N_Vector y,N_Vector yp,N_Vector r,void *data) {
  return residual_raw(t,N_VGetArrayPointer(y),N_VGetArrayPointer(yp),N_VGetArrayPointer(r));
}
static int roots(sunrealtype t,N_Vector y,N_Vector yp,sunrealtype *g,void *data) {
  double r[NR];
  if(residual_raw(t,N_VGetArrayPointer(y),N_VGetArrayPointer(yp),r)) return -1;
  g[0]=mode?mode*NV_Ith_S(y,CLUTCH_STATE):bob_read(STATIC_INDEX,0)-fabs(bob_read(TORQUE_INDEX,0));
#if LOCALIZE_SHAFT
  g[1]=bob_read(MOTOR_DIRECTION,0)*NV_Ith_S(y,MOTOR_STATE)+bob_read(MOTOR_EPS,1);
  g[2]=bob_read(VCU_DIRECTION,0)*bob_read(VCU_SPEED_SIGN,1)*NV_Ith_S(y,MOTOR_STATE)+bob_read(VCU_EPS,1);
#endif
  return 0;
}
static int jacobian(sunrealtype t,sunrealtype cj,N_Vector y,N_Vector yp,N_Vector rr,
                    SUNMatrix J,void *data,N_Vector a,N_Vector b,N_Vector c) {
  double trial[NR],trial_d[NR],r[NR],increments[NR];
  const double *base=N_VGetArrayPointer(rr),*state=N_VGetArrayPointer(y),*rate=N_VGetArrayPointer(yp);
#if IDA_REUSE_JACOBIAN
  long failures=0,errors=0;
  IDAGetNumNonlinSolvConvFails(memory,&failures);
  IDAGetNumErrTestFails(memory,&errors);
  if(jacobian_valid && failures>cached_convergence_failures) reuse_cooldown=8;
  if(!in_consistency && !reuse_cooldown && jacobian_valid && jacobian_reuses<IDA_JACOBIAN_REUSES && failures==cached_convergence_failures && errors==cached_error_failures &&
      fabs(t-last_jacobian_time)>1e-12) {
    for(int row=0;row<NR;row++) for(int col=0;col<NR;col++)
      SM_ELEMENT_D(J,row,col)=cached_jacobian[row*NR+col]+(col<NX?(cj-cached_cj)*derivative_basis[row*NX+col]:0);
    jacobian_reuses++;last_jacobian_time=t;counts[6]++;
    return 0;
  }
#endif
  SUNMatZero(J);
  /* Error-weighted perturbations follow the IDA difference-quotient scale.
     Reference: SUNDIALS src/ida/ida_ls.c, idaLsDenseDQJac (BSD-3-Clause). */
  double step_size=0;
  if(IDAGetCurrentStep(memory,&step_size)<0 || IDAGetErrWeights(memory,a)<0) return -1;
  for(int col=0;col<NR;col++) {
    double scale=fmax(fabs(state[col]),fabs(step_size*rate[col]));
    double change=fmax(1.4901161193847656e-8*scale,1/NV_Ith_S(a,col));
    if(step_size*rate[col]<0) change=-change;
    increments[col]=(state[col]+change)-state[col];
    if(increments[col]==0 || !isfinite(increments[col])) return -1;
  }
  for(int color=1;color<=COLORS;color++) {
    memcpy(trial,state,sizeof(trial));memcpy(trial_d,rate,sizeof(trial_d));
    for(int col=0;col<NR;col++) if(column_color[col]==color) {
      trial[col]+=increments[col];
      if(col<NX) trial_d[col]+=cj*increments[col];
    }
    if(residual_raw(t,trial,trial_d,r)) return -1;
    for(int col=0;col<NR;col++) if(column_color[col]==color)
      for(int e=column_start[col];e<column_start[col+1];e++) {
        int row=row_index[e];SM_ELEMENT_D(J,row,col)=(r[row]-base[row])/increments[col];
      }
  }
  counts[1]++;
#if IDA_REUSE_JACOBIAN
  /* Match F_ydot to the state and active set of the cached Jacobian.
     The moving-body mass matrix is not constant over the maneuver. */
  memset(derivative_basis,0,sizeof(derivative_basis));
  for(int col=0;col<NX;col++) increments[col]=1e-5*fmax(1,fabs(rate[col]));
  for(int color=1;color<=COLORS;color++) {
    int active=0;
    memcpy(trial_d,rate,sizeof(trial_d));
    for(int col=0;col<NX;col++) if(column_color[col]==color) {
      trial_d[col]+=increments[col];active=1;
    }
    if(!active) continue;
    if(residual_raw(t,state,trial_d,r)) return -1;
    for(int col=0;col<NX;col++) if(column_color[col]==color)
      for(int e=column_start[col];e<column_start[col+1];e++) {
        int row=row_index[e];derivative_basis[row*NX+col]=(r[row]-base[row])/increments[col];
      }
  }
  for(int row=0;row<NR;row++) for(int col=0;col<NR;col++) cached_jacobian[row*NR+col]=SM_ELEMENT_D(J,row,col);
  if(reuse_cooldown) reuse_cooldown--;
  cached_cj=cj;last_jacobian_time=t;jacobian_valid=1;jacobian_reuses=0;cached_convergence_failures=failures;cached_error_failures=errors;
#endif
  return 0;
}
static void record_iterations(void) {
  long n=0;IDAGetNumNonlinSolvIters(memory,&n);counts[2]+=n-previous_iterations;previous_iterations=n;
}
static int reinitialize(double t) {
#if IDA_REUSE_JACOBIAN
  jacobian_valid=0;reuse_cooldown=0;
#endif
  record_iterations();
  NV_Ith_S(ids,CLUTCH_STATE)=mode?1:0;
  if(!mode) NV_Ith_S(derivatives,CLUTCH_STATE)=0;
  IDASetId(memory,ids);
  int status=IDAReInit(memory,t,values,derivatives);previous_iterations=0;
  if(status<0) return status;
  IDAClearStopTime(memory);
  in_consistency=1;
  status=IDACalcIC(memory,IDA_YA_YDP_INIT,t+1e-4);
  in_consistency=0;
  if(status<0) return status;
  if(t<end_time-1e-12) IDASetStopTime(memory,end_time);
  return IDAGetConsistentIC(memory,values,derivatives);
}
int lite_init(void) {return SUNContext_Create(SUN_COMM_NULL,&context);}
int lite_prepare(double t,const double *x,const double *dx,const double *z,const double *u) {
  if(prepared) return -1;
  values=N_VNew_Serial(NR,context);derivatives=N_VClone(values);ids=N_VClone(values);absolute=N_VClone(values);
  if(!values || !derivatives || !ids || !absolute) return -2;
  N_VConst(0,derivatives);N_VConst(0,ids);
  memcpy(N_VGetArrayPointer(values),x,NX*sizeof(double));
  memcpy(N_VGetArrayPointer(values)+NX,z,NZ*sizeof(double));
#if ELIMINATE_ELECTRICAL
  memcpy(electrical_initial,z,sizeof(electrical_initial));
#endif
  memcpy(N_VGetArrayPointer(derivatives),dx,NX*sizeof(double));
  for(int i=0;i<NR;i++) {NV_Ith_S(ids,i)=i<NX?1:0;NV_Ith_S(absolute,i)=IDA_TOLERANCE*(i<NX?.1:10);}
  memcpy(input_start,u,sizeof(input_start));memcpy(input_end,u,sizeof(input_end));start_time=end_time=t;
  mode=fabs(x[CLUTCH_STATE])>1e-9?(x[CLUTCH_STATE]>0?1:-1):0;

  NV_Ith_S(ids,CLUTCH_STATE)=mode?1:0;
  memory=IDACreate(context);
  if(!memory || IDAInit(memory,residual,t,values,derivatives)<0) return -3;
  if(IDASVtolerances(memory,IDA_TOLERANCE,absolute)<0 || IDASetId(memory,ids)<0 || IDASetSuppressAlg(memory,SUNTRUE)<0) return -4;
  if(IDASetNonlinConvCoef(memory,IDA_CONVERGENCE_COEFFICIENT)<0) return -4;
  matrix=SUNDenseMatrix(NR,NR,context);linear=SUNLinSol_Dense(values,matrix,context);
  if(!matrix || !linear || IDASetLinearSolver(memory,linear,matrix)<0) return -5;
#if !IDA_DENSE
  if(IDASetJacFn(memory,jacobian)<0) return -5;
#endif
  int direction[3]={-1,-1,-1};
  if(IDARootInit(memory,LOCALIZE_SHAFT?3:1,roots)<0 || IDASetRootDirection(memory,direction)<0) return -6;
  IDASetMaxNumSteps(memory,1000);IDASetMaxStep(memory,1.0/120);IDASetMaxNumStepsIC(memory,20);
  prepared=1;return 0;
}
int lite_step(double t,double h,double *x,double *dx,double *z,const double *u0,const double *u1) {
  if(!prepared || !(h>0)) return -1;
  start_time=t;end_time=t+h;memcpy(input_start,u0,sizeof(input_start));memcpy(input_end,u1,sizeof(input_end));
  if(IDASetStopTime(memory,end_time)<0) return -2;
  double reached=t;
  for(int event=0;event<1000;event++) {
    int status=IDASolve(memory,end_time,&reached,values,derivatives,IDA_NORMAL);
    if(status<0) return status-100;
    if(status==IDA_ROOT_RETURN) {
      double r[NR];
      if(residual_raw(reached,N_VGetArrayPointer(values),N_VGetArrayPointer(derivatives),r)) return -3;
      int found[3]={0};
      if(IDAGetRootInfo(memory,found)<0) return -10;
      if(found[0]) {
        mode=mode?0:(bob_read(TORQUE_INDEX,0)>=0?1:-1);
        NV_Ith_S(values,CLUTCH_STATE)=0;
      }
#if LOCALIZE_SHAFT
      if(found[1]) NV_Ith_S(values,MOTOR_STATE)=(-bob_read(MOTOR_EPS,1)-1e-10)/bob_read(MOTOR_DIRECTION,0);
      else if(found[2]) NV_Ith_S(values,MOTOR_STATE)=(-bob_read(VCU_EPS,1)-1e-10)/
          (bob_read(VCU_DIRECTION,0)*bob_read(VCU_SPEED_SIGN,1));
      if(found[1] || found[2]) {
        double reset[NX];
        if(residual_raw(reached,N_VGetArrayPointer(values),N_VGetArrayPointer(derivatives),r)) return -11;
        if(bob_update_mode(reset)) return -12;
        for(int i=0;i<NX;i++) if(reset[i]!=NV_Ith_S(values,i)) return -13;
      }
#endif
      counts[3]++;
      status=reinitialize(reached);
      if(event_count<2048) {
        double *entry=event_trace[event_count++];
        entry[0]=reached;entry[1]=(found[0]!=0)+2*(found[1]!=0)+4*(found[2]!=0);entry[2]=mode;
#if LOCALIZE_SHAFT
        entry[3]=NV_Ith_S(values,MOTOR_STATE);
#endif
        entry[4]=status;
      }
      if(status<0) return status-200;
      continue;
    }
    if(fabs(reached-end_time)>1e-9) return -4;
    double r[NR],reset[NX];
    if(residual_raw(reached,N_VGetArrayPointer(values),N_VGetArrayPointer(derivatives),r)) return -5;
    uint64_t before=bob_mode_signature();
#if !IDA_FREEZE_MODES
    if(bob_update_mode(reset)) return -6;
    for(int i=0;i<NX;i++) if(reset[i]!=NV_Ith_S(values,i)) return -7;
    if(bob_mode_signature()!=before) {
      double updated[NR],change=0;
      if(residual_raw(reached,N_VGetArrayPointer(values),N_VGetArrayPointer(derivatives),updated)) return -9;
      for(int i=0;i<NR;i++) change=fmax(change,fabs(updated[i]-r[i]));
      if(change>1e-9) {
        status=reinitialize(reached);
        if(status<0) return status-300;
      }
    }
#endif
    memcpy(x,N_VGetArrayPointer(values),NX*sizeof(double));
    memcpy(dx,N_VGetArrayPointer(derivatives),NX*sizeof(double));
    memcpy(z,N_VGetArrayPointer(values)+NX,NZ*sizeof(double));
    status=residual_raw(reached,N_VGetArrayPointer(values),N_VGetArrayPointer(derivatives),r);
#if ELIMINATE_ELECTRICAL
    for(int i=0;i<ELECTRICAL_COUNT;i++) {
      int col=electrical_columns[i]-NX;z[col]=projected[col];
    }
#endif
    return status;
  }
  return -8;
}
void lite_counters(long *out) {if(memory) record_iterations();memcpy(out,counts,sizeof(counts));}
/* These counters describe the current BDF history, which restarts at events. */
int lite_ida_diagnostics(double *meta,double *weighted_error) {
  long steps=0,errors=0,failures=0;
  int order=0;
  double t=0,h=0;
  if(!memory) return -1;
  IDAGetNumSteps(memory,&steps);IDAGetNumErrTestFails(memory,&errors);
  IDAGetNumNonlinSolvConvFails(memory,&failures);IDAGetCurrentOrder(memory,&order);
  IDAGetCurrentTime(memory,&t);IDAGetCurrentStep(memory,&h);
  meta[0]=t;meta[1]=h;meta[2]=order;meta[3]=steps;
  meta[4]=errors;meta[5]=failures;meta[6]=mode;
  N_Vector error=N_VClone(values),weights=N_VClone(values);
  if(!error || !weights) {if(error) N_VDestroy(error);if(weights) N_VDestroy(weights);return -2;}
  int status=IDAGetEstLocalErrors(memory,error);
  if(!status) status=IDAGetErrWeights(memory,weights);
  if(!status) for(int i=0;i<NR;i++) weighted_error[i]=NV_Ith_S(error,i)*NV_Ith_S(weights,i);
  N_VDestroy(error);N_VDestroy(weights);return status;
}
/* Post-run diagnostic only. It replaces the matrix storage, so the driver
   must not resume integration after this audit. */
int lite_ida_jacobian_audit(double *out) {
  if(!memory) return -1;
  N_Vector y,yp,r=N_VClone(values),weights=N_VClone(values),scratch=N_VClone(values);
  double t=0,cj=0,h=0;
  if(!r || !weights || !scratch) {
    if(r) N_VDestroy(r);if(weights) N_VDestroy(weights);if(scratch) N_VDestroy(scratch);
    return -2;
  }
  int status=0;
  IDAGetCurrentY(memory,&y);IDAGetCurrentYp(memory,&yp);
  IDAGetCurrentTime(memory,&t);IDAGetCurrentCj(memory,&cj);IDAGetCurrentStep(memory,&h);
  IDAGetErrWeights(memory,weights);
  double base[NR],trial[NR],rate[NR],perturbed[NR];
  if(residual_raw(t,N_VGetArrayPointer(y),N_VGetArrayPointer(yp),base)) {status=-3;goto done;}
  memcpy(N_VGetArrayPointer(r),base,sizeof(base));
  in_consistency=1;
  status=jacobian(t,cj,y,yp,r,matrix,NULL,weights,scratch,scratch);
  in_consistency=0;
  if(status) goto done;
  memset(out,0,6*sizeof(double));out[0]=t;
  for(int col=0;col<NR;col++) {
    memcpy(trial,N_VGetArrayPointer(y),sizeof(trial));
    memcpy(rate,N_VGetArrayPointer(yp),sizeof(rate));
    double increment=fmax(1.4901161193847656e-8*fmax(fabs(trial[col]),fabs(h*rate[col])),1/NV_Ith_S(weights,col));
    if(h*rate[col]<0) increment=-increment;
    increment=(trial[col]+increment)-trial[col];
    if(increment==0) {status=-4;goto done;}
    trial[col]+=increment;
    if(col<NX) rate[col]+=cj*increment;
    if(residual_raw(t,trial,rate,perturbed)) {status=-5;goto done;}
    for(int row=0;row<NR;row++) {
      double dense=(perturbed[row]-base[row])/increment;
      double colored=SM_ELEMENT_D(matrix,row,col);
      if(!isfinite(dense) || !isfinite(colored)) {
        out[1]=INFINITY;out[2]=row;out[3]=col;out[4]=dense;out[5]=colored;
        status=-6;goto done;
      }
      double scaled=fabs(dense-colored)/fmax(1,fmax(fabs(dense),fabs(colored)));
      if(scaled>out[1]) {out[1]=scaled;out[2]=row;out[3]=col;out[4]=dense;out[5]=colored;}
    }
  }
 done:
  N_VDestroy(r);N_VDestroy(weights);N_VDestroy(scratch);return status;
}
int lite_jacobian_trace(double *out) {return 0;}
void lite_failure_data(double *meta,double *r,double *trial,int *info) {
  memset(meta,0,12*sizeof(double));memset(info,0,12*sizeof(int));
  memset(r,0,3*NR*sizeof(double));memset(trial,0,3*NR*sizeof(double));
}
