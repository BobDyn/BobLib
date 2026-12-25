#define _POSIX_C_SOURCE 200809L
/* Persistent 49-state BDF research driver for the generated direct vehicle RHS.
 * Clutch active sets and shaft-direction roots follow the existing DAE driver.
 * General queued Modelica events are outside this frozen export's contract.
 */
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <cvode/cvode.h>
#include <cvode/cvode_ls.h>
#include <nvector/nvector_serial.h>
#include <sunmatrix/sunmatrix_dense.h>
#include <sunlinsol/sunlinsol_dense.h>
#include "stepper_config.h"
extern int bob_direct_rhs_mode(double,const double*,const double*,const double*,int,double*,double*,int*);
extern int bob_res(double,const double*,const double*,const double*,const double*,double*);
extern double bob_read(int,int);
extern int bob_update_mode(double*);
extern uint64_t bob_mode_signature(void);
static SUNContext context;
static void *memory;
static N_Vector values,absolute;
static SUNMatrix matrix;
static SUNLinearSolver linear;
static int mode,prepared;
static double seed[NZ],projected[NZ],input_start[NU],input_end[NU],start_time,end_time;
static long counts[8],previous_iterations,previous_jacobians;
static double event_trace[2048][5];
static int event_count;
static int last_rhs_status;
static int evaluation_kind,cache_valid,cached_mode;
static long fast_root_calls,root_slice_calls;
#if CVODE_ROOT_SLICE
extern int bob_direct_clutch_margin(double,const double*,const double*,const double*,double*);
#endif
long lite_cvode_root_slice_calls(void){return root_slice_calls;}
long lite_cvode_fast_roots(void){return fast_root_calls;}
static double cached_time,cached_x[NX],cached_u[NU],cached_rate[NX];
static double evaluation_seconds[3];
static long evaluation_calls[3],evaluation_hits[3],evaluation_duplicates[3];
static double profile_now(void) {
 struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+1e-9*t.tv_nsec;
}
void lite_cvode_profile(double*out) {
 for(int i=0;i<3;i++){out[i]=evaluation_seconds[i];out[3+i]=evaluation_calls[i];out[6+i]=evaluation_hits[i];out[9+i]=evaluation_duplicates[i];}
}
static void inputs(double t,double *u) {
 double f=end_time>start_time?fmax(0,fmin(1,(t-start_time)/(end_time-start_time))):0;
 for(int i=0;i<NU;i++)u[i]=input_start[i]+f*(input_end[i]-input_start[i]);
}
static int evaluate(double t,const double*x,double*rate) {
 double u[NU];int iterations=0;inputs(t,u);counts[0]++;
 evaluation_calls[evaluation_kind]++;
 int duplicate=cache_valid && mode==cached_mode && t==cached_time && !memcmp(x,cached_x,sizeof(cached_x)) && !memcmp(u,cached_u,sizeof(cached_u));
 if(duplicate)evaluation_duplicates[evaluation_kind]++;
#if CVODE_REUSE_EVALUATIONS
 if(duplicate){memcpy(rate,cached_rate,sizeof(cached_rate));evaluation_hits[evaluation_kind]++;return 0;}
#endif
 cache_valid=0;
#if CVODE_PROFILE
 double begin=profile_now();
#endif
 int status=bob_direct_rhs_mode(t,x,seed,u,mode,rate,projected,&iterations);
 if(status){last_rhs_status=status;return -1;}
#if !DIRECT_NATIVE_OBSERVATIONS
 double r[NR];status=bob_res(t,x,rate,projected,u,r);
 if(status){last_rhs_status=status;return -1;}
#endif
 for(int i=0;i<NX;i++)if(!isfinite(rate[i]))return -1;
#if CVODE_PROFILE
 evaluation_seconds[evaluation_kind]+=profile_now()-begin;
#endif
 cached_mode=mode;cached_time=t;memcpy(cached_x,x,sizeof(cached_x));memcpy(cached_u,u,sizeof(cached_u));memcpy(cached_rate,rate,sizeof(cached_rate));cache_valid=1;
 return 0;
}
#include "lite_clutch.h"
static int rhs(sunrealtype t,N_Vector y,N_Vector yp,void*data) {
 evaluation_kind=0;return evaluate(t,N_VGetArrayPointer(y),N_VGetArrayPointer(yp));
}
#if CVODE_COMMAND_JACOBIAN
/* Reuse the initial Newton matrix for a bounded number of small command jumps.
   CVODE still controls step rejection and nonlinear convergence. */
static double command_matrix[NX*NX];
static int try_matrix, command_age, valid_history;
static int command_jacobian(sunrealtype t,N_Vector y,N_Vector fy,SUNMatrix J,
                            void *data,N_Vector tmp1,N_Vector tmp2,N_Vector tmp3) {
 if(try_matrix){
  memcpy(SM_DATA_D(J),command_matrix,sizeof(command_matrix));
  try_matrix=0;
  return 0;
 }
 /* A second request from the same CVode call needs fresh differences. */
 double *base=N_VGetArrayPointer(y),*trial=N_VGetArrayPointer(tmp1);
 double *out=N_VGetArrayPointer(tmp2),*f=N_VGetArrayPointer(fy);
 memcpy(trial,base,NX*sizeof(double));
 for(int j=0;j<NX;j++){
  trial[j]=base[j]+sqrt(2.220446049250313e-16)*fmax(.1,fabs(base[j]));
  double h=trial[j]-base[j];
  if(evaluate(t,trial,out))return -1;
  for(int i=0;i<NX;i++)SM_ELEMENT_D(J,i,j)=(out[i]-f[i])/h;
  trial[j]=base[j];
 }
 return 0;
}
#endif
static int roots(sunrealtype t,N_Vector y,sunrealtype*g,void*data) {
 evaluation_kind=1;int handled=0;
#if CVODE_FAST_SLIDING_ROOTS
 if(mode){fast_root_calls++;g[0]=mode*NV_Ith_S(y,CLUTCH_STATE);handled=1;}
#endif
#if CVODE_ROOT_SLICE
 if(!mode){
  double u[NU];inputs(t,u);cache_valid=0;evaluation_calls[1]++;counts[0]++;root_slice_calls++;
#if CVODE_PROFILE
  double begin=profile_now();
#endif
  int status=bob_direct_clutch_margin(t,N_VGetArrayPointer(y),seed,u,g);
#if CVODE_PROFILE
  evaluation_seconds[1]+=profile_now()-begin;
#endif
  if(status){last_rhs_status=status;return -1;}
  handled=1;
 }
#endif
 if(!handled){
  double rate[NX];if(evaluate(t,N_VGetArrayPointer(y),rate))return -1;
  g[0]=mode?mode*NV_Ith_S(y,CLUTCH_STATE):clutch_margin();
 }
#if LOCALIZE_SHAFT
 g[1]=bob_read(MOTOR_DIRECTION,0)*NV_Ith_S(y,MOTOR_STATE)+bob_read(MOTOR_EPS,1);
 g[2]=bob_read(VCU_DIRECTION,0)*bob_read(VCU_SPEED_SIGN,1)*NV_Ith_S(y,MOTOR_STATE)+bob_read(VCU_EPS,1);
#endif
 return 0;
}
static void record_iterations(void) {
 long n=0,j=0;CVodeGetNumNonlinSolvIters(memory,&n);CVodeGetNumJacEvals(memory,&j);
 counts[2]+=n-previous_iterations;counts[1]+=j-previous_jacobians;
 previous_iterations=n;previous_jacobians=j;
}
static int reinitialize(double t) {
#if CVODE_COMMAND_JACOBIAN
 valid_history=0;
#endif
 sunrealtype previous_step=0;
 if(CVODE_RESTART_STEP_CAP>0 && CVodeGetLastStep(memory,&previous_step)<0)return -20;
 cache_valid=0;record_iterations();int status=CVodeReInit(memory,t,values);
 previous_iterations=previous_jacobians=0;
 if(status<0)return status;
 if(CVODE_RESTART_STEP_CAP>0){
  double initial=previous_step>0?fmin(previous_step,CVODE_RESTART_STEP_CAP):0;
  status=CVodeSetInitStep(memory,initial);if(status<0)return status;
 }
 CVodeClearStopTime(memory);
 if(t<end_time-1e-12)return CVodeSetStopTime(memory,end_time);
 return 0;
}
int lite_init(void) {return SUNContext_Create(SUN_COMM_NULL,&context);}
int lite_prepare(double t,const double*x,const double*dx,const double*z,const double*u) {
 if(prepared)return -1;
 values=N_VNew_Serial(NX,context);absolute=N_VClone(values);
 if(!values||!absolute)return -2;
 memcpy(N_VGetArrayPointer(values),x,NX*sizeof(double));memcpy(seed,z,sizeof(seed));
 for(int i=0;i<NX;i++)NV_Ith_S(absolute,i)=CVODE_TOLERANCE*.1;
#ifdef CVODE_STATE_SCALES
 /* Scales are generated in the translated state order. */
 static const double scales[NX]=CVODE_STATE_SCALES;
 for(int i=0;i<NX;i++)NV_Ith_S(absolute,i)=CVODE_TOLERANCE*scales[i];
#endif
 memcpy(input_start,u,sizeof(input_start));memcpy(input_end,u,sizeof(input_end));start_time=end_time=t;
 mode=fabs(x[CLUTCH_STATE])>1e-9?(x[CLUTCH_STATE]>0?1:-1):0;
 /* lite_step recognizes a stopped clutch by a slip of exactly zero. */
 if(!mode)NV_Ith_S(values,CLUTCH_STATE)=0;
 memory=CVodeCreate(CV_BDF,context);
 if(!memory||CVodeInit(memory,rhs,t,values)<0)return -3;
 if(CVodeSVtolerances(memory,CVODE_TOLERANCE,absolute)<0)return -4;
 matrix=SUNDenseMatrix(NX,NX,context);linear=SUNLinSol_Dense(values,matrix,context);
 if(!matrix||!linear||CVodeSetLinearSolver(memory,linear,matrix)<0)return -5;
 if(CVodeSetJacEvalFrequency(memory,CVODE_JACOBIAN_FREQUENCY)<0)return -8;
 int direction[3]={-1,-1,-1};
 if(CVodeRootInit(memory,LOCALIZE_SHAFT?3:1,roots)<0||CVodeSetRootDirection(memory,direction)<0)return -6;
 if(CVodeSetMaxNumSteps(memory,1000)<0||CVodeSetMaxStep(memory,1.0/120)<0)return -7;
 /* Newton convergence relative to the local error test. Keep the state
    tolerances and root localization independent of this iteration limit. */
 if(CVodeSetNonlinConvCoef(memory,.3)<0)return -22;
 prepared=1;return 0;
}
int lite_step(double t,double h,double*x,double*dx,double*z,const double*u0,const double*u1) {
 if(!prepared||!(h>0))return -1;
 /* Held driver inputs can jump at a host boundary. The prior BDF history
    then describes a different RHS. Preserve all states and root modes. */
 int discontinuity=0;
#ifdef CVODE_BODY_VELOCITY
 /* Wheel and shaft reversals during a stop dominate the absolute error test.
    Keep relative accuracy unchanged and restart BDF history on either edge.
    State indices come from the translated model, input order from the FMU. */
 static const int velocity[3]=CVODE_BODY_VELOCITY;
 static const double scales[NX]=CVODE_STATE_SCALES;
 static int braking;
 double speed2=0;
 for(int i=0;i<3;i++)speed2+=x[velocity[i]]*x[velocity[i]];
 int slow=speed2<.6*.6 && u0[1]>.1 && fabs(u0[0])<1e-10;
#ifdef CVODE_SPIN_YAW
 /* Under braking during a spin, individual wheels cross zero well before
    the chassis stops. Use hysteresis on body yaw rate (rad/s) to avoid
    repeatedly discarding BDF history. Relative accuracy stays unchanged. */
 if(slow || (u0[1]>.1 && fabs(x[CVODE_SPIN_YAW])>(braking==2?1.5:2.0)))slow=2;
#endif
 if(slow!=braking){
  for(int i=0;i<NX;i++)NV_Ith_S(absolute,i)=CVODE_TOLERANCE*scales[i]*(slow==2?50:(slow?10:1));
  if(CVodeSVtolerances(memory,CVODE_TOLERANCE,absolute)<0)return -19;
  braking=slow;
  discontinuity=1;
 }
#endif
 for(int i=0;i<NU;i++)if(fabs(input_end[i]-u0[i])>1e-13)discontinuity=1;
#if CVODE_COMMAND_JACOBIAN
 int reuse=0;
 if(discontinuity&&valid_history&&command_age<CVODE_COMMAND_JACOBIAN){
  double delta=0;
  for(int i=0;i<NU;i++)delta=fmax(delta,fabs(input_end[i]-u0[i]));
  SUNMatrix previous=NULL;
  if(delta<.02 && CVodeGetJac(memory,&previous)==0 && previous){
   memcpy(command_matrix,SM_DATA_D(previous),sizeof(command_matrix));reuse=1;
  }
 }
#endif
 cache_valid=0;start_time=t;end_time=t+h;memcpy(input_start,u0,sizeof(input_start));memcpy(input_end,u1,sizeof(input_end));
 /* CVODE watches a stuck clutch only while its margin is positive, and a sliding
    one only once it slips. Choose the state at zero slip anew in each step, for
    the first step, a command jump and a discrete change at the last step's end. */
 if(NV_Ith_S(values,CLUTCH_STATE)==0){
  int before=mode;
  if(settle_clutch(t,N_VGetArrayPointer(values)))return -24;
  if(mode!=before)discontinuity=1;
 }
 if(discontinuity){
  if(reinitialize(t)<0)return -15;
#if CVODE_COMMAND_JACOBIAN
  command_age=reuse?command_age+1:0;
  if(reuse){
   try_matrix=1;
   if(CVodeSetJacFn(memory,command_jacobian)<0)return -16;
  }
#endif
 }else if(CVodeSetStopTime(memory,end_time)<0)return -2;
 double reached=t;
 int retried=0;
 for(int event=0;event<1000;event++) {
  /* Neither RHS trials nor root searches commit discrete Modelica changes.
     Snapshot after each accepted event so a retry cannot replay a shaft or
     clutch transition. The algebraic seed and input ramp stay unchanged. */
  double checkpoint[NX],checkpoint_time=reached;
  memcpy(checkpoint,N_VGetArrayPointer(values),sizeof(checkpoint));
  int status=CVode(memory,end_time,values,&reached,CV_NORMAL);
#if CVODE_COMMAND_JACOBIAN
  if(reuse){
   if(CVodeSetJacFn(memory,NULL)<0)return -17;
   reuse=0;
  }
  valid_history=1;
#endif
  evaluation_kind=2;
  if(!retried && (status==CV_ERR_FAILURE || status==CV_CONV_FAILURE)){
   /* A change in command slope can invalidate the multistep history even
      when the command itself is continuous. Recompute the first step and
      Newton matrix with the original tolerances. Never skip a time slice. */
   retried=1;
   memcpy(N_VGetArrayPointer(values),checkpoint,sizeof(checkpoint));
   reached=checkpoint_time;
   if(reinitialize(reached)<0 || CVodeSetInitStep(memory,0)<0)return -23;
   continue;
  }
  if(status<0)return status-100;
  if(status==CV_ROOT_RETURN) {
   double rate[NX];if(evaluate(reached,N_VGetArrayPointer(values),rate))return -3;
   int found[3]={0};if(CVodeGetRootInfo(memory,found)<0)return -10;
   if(found[0]){
    if(mode){if(settle_clutch(reached,N_VGetArrayPointer(values)))return -24;}
    else{cache_valid=0;mode=bob_read(TORQUE_INDEX,0)>=0?1:-1;NV_Ith_S(values,CLUTCH_STATE)=0;}
   }
#if LOCALIZE_SHAFT
   if(found[1])NV_Ith_S(values,MOTOR_STATE)=(-bob_read(MOTOR_EPS,1)-1e-10)/bob_read(MOTOR_DIRECTION,0);
   else if(found[2])NV_Ith_S(values,MOTOR_STATE)=(-bob_read(VCU_EPS,1)-1e-10)/(bob_read(VCU_DIRECTION,0)*bob_read(VCU_SPEED_SIGN,1));
   if(found[1]||found[2]) {
    double reset[NX];if(evaluate(reached,N_VGetArrayPointer(values),rate))return -11;
    cache_valid=0;if(bob_update_mode(reset))return -12;
    for(int i=0;i<NX;i++)if(reset[i]!=NV_Ith_S(values,i))return -13;
   }
#endif
   counts[3]++;status=reinitialize(reached);
   if(event_count<2048){double*e=event_trace[event_count++];e[0]=reached;e[1]=(found[0]!=0)+2*(found[1]!=0)+4*(found[2]!=0);e[2]=mode;e[3]=NV_Ith_S(values,MOTOR_STATE);e[4]=status;}
   if(status<0)return status-200;
   /* CVODE refuses an empty interval after an event at the end of the step. */
   if(reached<end_time-1e-12)continue;
  }
  if(fabs(reached-end_time)>1e-9)return -4;
  double rate[NX],reset[NX];if(evaluate(reached,N_VGetArrayPointer(values),rate))return -5;
  uint64_t before=bob_mode_signature();
  cache_valid=0;if(bob_update_mode(reset))return -6;
  for(int i=0;i<NX;i++)if(reset[i]!=NV_Ith_S(values,i))return -7;
  if(bob_mode_signature()!=before) {
#if CVODE_COMMAND_JACOBIAN
   valid_history=0;
#endif
   double updated[NX],change=0;if(evaluate(reached,N_VGetArrayPointer(values),updated))return -9;
   for(int i=0;i<NX;i++)change=fmax(change,fabs(updated[i]-rate[i]));
   if(change>1e-9){status=reinitialize(reached);if(status<0)return status-300;}
  }
  memcpy(x,N_VGetArrayPointer(values),NX*sizeof(double));
  if(evaluate(reached,x,dx))return -14;
  memcpy(z,projected,sizeof(projected));memcpy(seed,z,sizeof(seed));
  return 0;
 }
 return -8;
}
void lite_counters(long*out){if(memory)record_iterations();memcpy(out,counts,sizeof(counts));}
int lite_ida_events(double*out){if(out)memcpy(out,event_trace,event_count*sizeof(event_trace[0]));return event_count;}
int lite_jacobian_trace(double*out){return 0;}
void lite_failure_data(double*meta,double*r,double*trial,int*info) {
 memset(meta,0,12*sizeof(double));memset(info,0,12*sizeof(int));
 memset(r,0,3*NR*sizeof(double));memset(trial,0,3*NR*sizeof(double));info[0]=last_rhs_status;
}

int lite_cvode_diagnostics(double *out) {
 if(!memory)return -1;
 sunrealtype t=0,h=0;int order=0;long steps=0,errors=0,failures=0;
 CVodeGetCurrentTime(memory,&t);CVodeGetCurrentStep(memory,&h);CVodeGetCurrentOrder(memory,&order);
 CVodeGetNumSteps(memory,&steps);CVodeGetNumErrTestFails(memory,&errors);CVodeGetNumNonlinSolvConvFails(memory,&failures);
 out[0]=t;out[1]=h;out[2]=order;out[3]=steps;out[4]=errors;out[5]=failures;out[6]=mode;out[7]=last_rhs_status;
 return 0;
}
