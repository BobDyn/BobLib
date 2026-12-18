#define _POSIX_C_SOURCE 200809L
/* Research SDIRK4 driver for a frozen, recognized compact vehicle DAE.
   Configuration and sparsity are generated from the exported instance.
   One instance per process, matching the underlying OpenModelica bridge. */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "stepper_config.h"
#define MAX_DEPTH EVENT_REFINEMENT
#ifndef DIRECT_RHS
#define DIRECT_RHS 0
#endif
#if DIRECT_RHS
extern int bob_direct_rhs_mode(double,const double*,const double*,const double*,int,double*,double*,int*);
#endif
#ifndef NEWTON_ITERATIONS
#define NEWTON_ITERATIONS 25
#endif
#ifndef FAST_JACOBIAN
#define FAST_JACOBIAN 0
#endif

#ifndef MOTOR_TORQUE_ABSOLUTE_TOLERANCE
#define MOTOR_TORQUE_ABSOLUTE_TOLERANCE 0
#define MOTOR_TORQUE_STATE -1
#endif
#if EXPONENTIAL_MOTOR
#include "motor_lag_quadrature.h"
static double motor_lag_initial,motor_lag_command0,motor_lag_base,motor_lag_tau;
#endif
static long embedded_dominant[2*NX];
void lite_embedded_dominant(long *out) {memcpy(out,embedded_dominant,sizeof(embedded_dominant));}
static double selected_audit[3];
void lite_selected_audit(double *out) {memcpy(out,selected_audit,sizeof(selected_audit));}
extern int bob_res(double,const double*,const double*,const double*,const double*,double*);
extern double bob_read(int,int);
extern int bob_update_mode(double*);
extern uint64_t bob_mode_signature(void);
extern size_t bob_frozen_size(void);
extern void bob_frozen_copy(unsigned char*,int);
#if NATIVE_ELECTRICAL_PREDICTOR
extern int bob_electrical_guess(double*);
#endif
#if ELIMINATE_ELECTRICAL
extern int bob_res_electrical(double,const double*,const double*,const double*,const double*,double*,double*);
static double projected_algebraics[NZ];
static long projection_failures;
static double projection_failure[4];
#endif
long lite_projection_failure(double *out) {
#if ELIMINATE_ELECTRICAL
  memcpy(out,projection_failure,sizeof(projection_failure));
  return projection_failures;
#else
  return 0;
#endif
}

#if ELIMINATE_SLIP
extern int bob_slip_coefficients(double,const double*,const double*,const double*,const double*,double*);
static double projected_slip[PROJECTED_STATE_COUNT];
extern int bob_res_slip_electrical(double,const double*,const double*,const double*,const double*,const double*,double,int,double*,double*,double*);
#endif
static double lu[NR*NR], scales[NR];
static double last_full_jacobian_time=-INFINITY;
#if RESCALE_FACTORS
static double raw_jacobian[NR*NR],derivative_basis[NR*NX];
static int basis_ready;
static int factorize(void);
#if BROYDEN
static void invert(void);
#endif
#endif
#if BROYDEN
static double inverse[NR*NR];
#endif
static int pivots[NR], valid, cached_mode, cached_kind, clutch_mode, fresh_endpoint;
#if INCREMENT_UNKNOWNS
static const double *stage_origin;
static double solved_rate[NX];
#endif
#if WHEEL_JACOBIAN
static int cached_wheel_region;
static int wheel_region(const double *y) {
  int mask=0;
  double band=fmax(bob_read(BRAKE_BAND_INDEX,1),1e-6);
  for(int i=0;i<4;i++) {
    double speed=y[wheel_columns[i]];
#if INCREMENT_UNKNOWNS
    speed+=stage_origin[wheel_columns[i]];
#endif
    if(fabs(speed)<=band) mask|=1<<i;
  }
  return mask;
}
#endif
static double cached_interval;
static unsigned char *checkpoint;
#if LOCALIZE_CLUTCH
static unsigned char *root_checkpoint;
static int root_trial,root_mode;
static double first_crossing,root_error;
static double event_trace[8192][10];
static int event_trace_count;
static int root_error_state;
static double root_absolute_error;
#if EMBEDDED_CONTROL
static double suggested_interval;
static void suggest_interval(double interval) {
  double factor=.9*pow(fmax(root_error,1e-12),-.2);
  suggested_interval=interval*fmax(.2,fmin(3,factor));
}
#endif
#endif
static size_t checkpoint_size;
int lite_event_trace(double *out) {
#if LOCALIZE_CLUTCH
  if(out) memcpy(out,event_trace,event_trace_count*sizeof(event_trace[0]));
  return event_trace_count;
#else
  return 0;
#endif
}
#if PROFILE_RUNTIME
#include <time.h>
static double profile_seconds[3],profile_calls[3];
static double profile_now(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC,&t);
  return t.tv_sec+1e-9*t.tv_nsec;
}
#endif
void lite_runtime_profile(double *out) {
  memset(out,0,6*sizeof(double));
#if PROFILE_RUNTIME
  memcpy(out,profile_seconds,sizeof(profile_seconds));
  memcpy(out+3,profile_calls,sizeof(profile_calls));
#endif
}
static long counters[8]; /* residuals, Jacobians, corrections, events, rejected sets, refinements, cache hits, secants */
static long fast_jacobians;
long lite_fast_jacobians(void) {return fast_jacobians;}
/* Bounded research trace records the residual driving each Jacobian refresh. */
static double jacobian_trace[4096][7];
static int jacobian_trace_count;
int lite_jacobian_trace(double *out) {
  if(out) memcpy(out,jacobian_trace,jacobian_trace_count*sizeof(jacobian_trace[0]));
  return jacobian_trace_count;
}
static double failure_meta[3][4],failure_residual[3][NR],failure_trial[3][NR];
static int failure_info[3][4];
void lite_failure_data(double *meta,double *residual,double *trial,int *info) {
  memcpy(meta,failure_meta,sizeof(failure_meta));memcpy(residual,failure_residual,sizeof(failure_residual));
  memcpy(trial,failure_trial,sizeof(failure_trial));memcpy(info,failure_info,sizeof(failure_info));
}
static int record_failure(double t,double interval,int kind,int code,int iteration,const double *y,const double *r) {
  int slot=clutch_mode+1,row=0;
  for(int i=1;i<NR;i++) if(fabs(r[i])>fabs(r[row])) row=i;
  failure_meta[slot][0]=t;failure_meta[slot][1]=interval;
  failure_meta[slot][2]=fabs(r[row]);failure_meta[slot][3]=row;
  failure_info[slot][0]=1;failure_info[slot][1]=code;failure_info[slot][2]=iteration;failure_info[slot][3]=kind;
  memcpy(failure_residual[slot],r,NR*sizeof(double));memcpy(failure_trial[slot],y,NR*sizeof(double));
#if INCREMENT_UNKNOWNS
  if(!kind) for(int i=0;i<NX;i++) failure_trial[slot][i]+=stage_origin[i];
#endif
  return code;
}
#if CACHE_FACTORS
typedef struct {
  int occupied,mode,kind,pivots[NR];
#if WHEEL_JACOBIAN
  int wheel_region;
#endif
  uint64_t native_mode;
  double interval,lu[NR*NR],scales[NR];
#if RESCALE_FACTORS
  double raw[NR*NR];
#endif
#if BROYDEN
  double inverse[NR*NR];
#endif
} FactorEntry;
static FactorEntry factors[32];
static unsigned next_factor;

static int matching_factor(const FactorEntry *entry,double interval,int kind) {
  return entry->occupied && entry->mode==clutch_mode && entry->kind==kind &&
    (CROSS_MODE_FACTORS || entry->native_mode==bob_mode_signature()) &&
    fabs(entry->interval-interval)<=1e-12*fabs(interval);
}
static void save_factor(double interval,int kind) {
  FactorEntry *entry=NULL;
  for(int i=0;i<32;i++) if(matching_factor(factors+i,interval,kind)) {entry=factors+i;break;}
  if(!entry) entry=factors+(next_factor++%32);
  entry->occupied=1;entry->mode=clutch_mode;entry->kind=kind;
  entry->native_mode=bob_mode_signature();entry->interval=interval;
#if WHEEL_JACOBIAN
  entry->wheel_region=cached_wheel_region;
#endif
  memcpy(entry->lu,lu,sizeof(lu));memcpy(entry->scales,scales,sizeof(scales));
  memcpy(entry->pivots,pivots,sizeof(pivots));
#if RESCALE_FACTORS
  memcpy(entry->raw,raw_jacobian,sizeof(raw_jacobian));
#endif
#if BROYDEN
  memcpy(entry->inverse,inverse,sizeof(inverse));
#endif
}
static void restore_factor(double interval,int kind) {
  for(int i=0;i<32;i++) if(matching_factor(factors+i,interval,kind)) {
    memcpy(lu,factors[i].lu,sizeof(lu));memcpy(scales,factors[i].scales,sizeof(scales));
    memcpy(pivots,factors[i].pivots,sizeof(pivots));
#if WHEEL_JACOBIAN
    cached_wheel_region=factors[i].wheel_region;
#endif
#if RESCALE_FACTORS
    memcpy(raw_jacobian,factors[i].raw,sizeof(raw_jacobian));
#endif
#if BROYDEN
    memcpy(inverse,factors[i].inverse,sizeof(inverse));
#endif
    cached_mode=clutch_mode;cached_kind=kind;cached_interval=interval;valid=1;counters[6]++;
    return;
  }
#if RESCALE_FACTORS
  /* Reuse a chord preconditioner at another stage interval. The derivative
     basis is sampled at initialization. Every accepted solution still passes
     the original residual tolerance, with fresh Jacobians on slow convergence. */
  if(kind==0 && basis_ready) {
    FactorEntry *best=NULL;double distance=INFINITY;
    uint64_t mode=bob_mode_signature();
    for(int i=0;i<32;i++) if(factors[i].occupied && factors[i].kind==0 &&
#if PROJECT_CLUTCH || DIRECT_RHS
        factors[i].mode==clutch_mode &&
#endif
        (CROSS_MODE_FACTORS || factors[i].native_mode==mode)) {
      double score=fabs(log(interval/factors[i].interval));
      if(score<distance) {distance=score;best=factors+i;}
    }
    if(best) {
#if WHEEL_JACOBIAN
      cached_wheel_region=best->wheel_region;
#endif
      memcpy(lu,best->raw,sizeof(lu));
      double change=1/interval-1/best->interval;
      for(int i=0;i<NR;i++) for(int j=0;j<NX;j++) lu[i*NR+j]+=change*derivative_basis[i*NX+j];
#if !DIRECT_RHS
#if !PROJECT_CLUTCH
      memset(lu+CLUTCH_ROW*NR,0,NR*sizeof(double));
      lu[CLUTCH_ROW*NR+(clutch_mode?SA_COLUMN:CLUTCH_STATE)]=clutch_mode?1:1/interval;
#endif
      /* A projected clutch constraint acts through retained torque unknowns.
         Its differentiated row must survive chord-factor reuse. */
      memset(lu+TORQUE_ROW*NR,0,NR*sizeof(double));
      lu[TORQUE_ROW*NR+TORQUE_COLUMN]=-1;
      lu[TORQUE_ROW*NR+(clutch_mode?SLIDING_COLUMN:SA_COLUMN)]=clutch_mode?clutch_mode:1;
#endif
      memcpy(raw_jacobian,lu,sizeof(lu));
      if(!factorize()) {
#if BROYDEN
        invert();
#endif
        cached_mode=clutch_mode;cached_kind=kind;cached_interval=interval;valid=1;counters[6]++;
        save_factor(interval,kind);
      }
    }
  }
#endif
}
#endif

int lite_init(void) {
  if(checkpoint) return -1;
  checkpoint_size=bob_frozen_size();
  checkpoint=malloc((MAX_DEPTH+1)*checkpoint_size);
#if LOCALIZE_CLUTCH
  root_checkpoint=malloc(checkpoint_size);
  if(!root_checkpoint) return -2;
#endif
  valid=0;clutch_mode=0;
  memset(counters,0,sizeof(counters));
  return checkpoint?0:-2;
}
void lite_counters(long *out) {memcpy(out,counters,sizeof(counters));}

int lite_prepare(double t,const double *x,const double *dx,const double *z,const double *u) {
  clutch_mode=fabs(x[CLUTCH_STATE])>1e-9?(x[CLUTCH_STATE]>0?1:-1):0;
#if RESCALE_FACTORS
#if DIRECT_RHS
  memset(derivative_basis,0,sizeof(derivative_basis));
  for(int i=0;i<NX;i++)derivative_basis[i*NX+i]=1;
  basis_ready=1;return 0;
#else
  double base[NR],trial[NR],derivative[NX];
  if(bob_res(t,x,dx,z,u,base)) return -1;
  for(int col=0;col<NX;col++) {
    memcpy(derivative,dx,sizeof(derivative));
    double increment=1e-5*fmax(1,fabs(dx[col]));derivative[col]+=increment;
    if(bob_res(t,x,derivative,z,u,trial)) return -2;
    for(int row=0;row<NR;row++) derivative_basis[row*NX+col]=(trial[row]-base[row])/increment;
#if ELIMINATE_SLIP
    for(int i=0;i<PROJECTED_STATE_COUNT;i++) {
      derivative_basis[slip_rows[i]*NX+col]=0;
      if(col==slip_columns[i]) for(int row=0;row<NR;row++) derivative_basis[row*NX+col]=0;
    }
#endif
  }
  basis_ready=1;
  return bob_res(t,x,dx,z,u,base);
#endif
#else
  return 0;
#endif
}

static double maximum(const double *v) {
  double result=0;
  for(int i=0;i<NR;i++) {if(!isfinite(v[i])) return INFINITY;result=fmax(result,fabs(v[i])/row_tolerances[i]);}
  return result;
}
static int evaluate_impl(double t,const double *y,const double *history,double interval,
                    const double *u,int kind,double *r) {
  double derivative[NX];
  const double *x=kind?history:y;
#if INCREMENT_UNKNOWNS
  double state[NX];
  if(!kind) {
    for(int i=0;i<NX;i++) state[i]=history[i]+y[i];
    x=state;
  }
  for(int i=0;i<NX;i++) derivative[i]=kind?y[i]:y[i]/interval;
#else
  for(int i=0;i<NX;i++) derivative[i]=kind?y[i]:(y[i]-history[i])/interval;
#endif
  counters[0]++;
#if DIRECT_RHS
  double rate[NX],original[NR];int iterations=0;
  int status=bob_direct_rhs_mode(t,x,y+NX,u,clutch_mode,rate,projected_algebraics,&iterations);
  if(status){projection_failure[0]=t;projection_failure[1]=status;projection_failures++;return -1;}
  /* Synchronize native observations and event fields at the reconstructed rate. */
  if(bob_res(t,x,rate,projected_algebraics,u,original))return -1;
  for(int i=0;i<NX;i++)r[i]=derivative[i]-rate[i];
  if(!kind && clutch_mode==0)r[CLUTCH_STATE]=x[CLUTCH_STATE]/interval;
  for(int i=NX;i<NR;i++)r[i]=0;
  return isfinite(maximum(r))?0:-2;
#endif
#if ELIMINATE_SLIP && !REUSE_SLIP_COEFFICIENTS
  double coefficients[20];
  if(bob_slip_coefficients(t,x,derivative,y+NX,u,coefficients)) return -8;
  for(int i=0;i<PROJECTED_STATE_COUNT;i++) {
    int col=slip_columns[i],corner=i/2,axis=i%2;
    double forcing=-coefficients[5*corner+axis];
    double length=coefficients[5*corner+3+axis];
    double speed=coefficients[5*corner+2];
    if(!(length>0) || !(speed>0) || !isfinite(length) || !isfinite(speed)) return -8;
    double decay=speed/length;
    if(kind) {
      derivative[col]=forcing-decay*x[col];
      projected_slip[i]=derivative[col];
    } else {
      derivative[col]=(forcing-decay*history[col])/(1+interval*decay);
      projected_slip[i]=interval*derivative[col];
      state[col]=history[col]+projected_slip[i];
    }
  }
#endif
#if ELIMINATE_ELECTRICAL
#if REUSE_SLIP_COEFFICIENTS
  int projection_status=bob_res_slip_electrical(t,x,derivative,y+NX,u,history,interval,kind,r,projected_algebraics,projected_slip);
#else
  int projection_status=bob_res_electrical(t,x,derivative,y+NX,u,r,projected_algebraics);
#endif
  if(projection_status) {
    projection_failure[0]=t;projection_failure[1]=projection_status;projection_failure[2]=-1;
    projection_failures++;return -1;
  }
  for(int i=0;i<ELECTRICAL_COUNT;i++) {
    int row=electrical_rows[i];
    if(!isfinite(r[row]) || fabs(r[row])>fmax(1e-7,row_tolerances[row])) {
      projection_failure[0]=t;projection_failure[1]=-100;projection_failure[2]=row;projection_failure[3]=r[row];
      projection_failures++;return -6;
    }
    /* These unknowns are supplied by the inner electrical solve. Keep an
       identity padding block for the existing full-size linear workspace. */
    r[row]=0;
  }
#else
  if(bob_res(t,x,derivative,y+NX,u,r)) return -1;
#endif
  double sa=bob_read(SA_INDEX,0),torque=bob_read(TORQUE_INDEX,0);
  double clutch_speed=x[CLUTCH_STATE];
#if ELIMINATE_SLIP
  if(!kind) for(int i=0;i<PROJECTED_STATE_COUNT;i++)
    if(slip_columns[i]==CLUTCH_STATE) clutch_speed=history[CLUTCH_STATE]+projected_slip[i];
#endif
  if(clutch_mode==0) {
    r[CLUTCH_ROW]=kind?bob_read(ACCEL_INDEX,0):clutch_speed/interval;
    r[TORQUE_ROW]=sa-torque;
  } else {
    r[CLUTCH_ROW]=sa;
    r[TORQUE_ROW]=clutch_mode*bob_read(SLIDING_INDEX,0)-torque;
  }
#if ELIMINATE_SLIP
  for(int i=0;i<PROJECTED_STATE_COUNT;i++) {
    if(!isfinite(r[slip_rows[i]]) || fabs(r[slip_rows[i]])>1e-8) return -9;
    r[slip_rows[i]]=0;
  }
#endif
#if EXPONENTIAL_MOTOR
  if(!kind) {
    double predicted=motor_lag_base+interval/motor_lag_tau*
        (bob_read(MOTOR_COMMAND_INDEX,0)-motor_lag_command0);
    r[MOTOR_LAG_ROW]=(predicted-x[MOTOR_TORQUE_STATE])*motor_lag_tau/interval;
  }
#endif
  return isfinite(maximum(r))?0:-2;
}
static int evaluate(double t,const double *y,const double *history,double interval,
                    const double *u,int kind,double *r) {
#if PROFILE_RUNTIME
  double start=profile_now();
#endif
  int status=evaluate_impl(t,y,history,interval,u,kind,r);
#if PROFILE_RUNTIME
  profile_seconds[0]+=profile_now()-start;profile_calls[0]++;
#endif
  return status;
}
static int factorize_impl(void) {
  for(int i=0;i<NR;i++) {
    double norm=1;
    for(int j=0;j<NR;j++) norm=fmax(norm,fabs(lu[i*NR+j]));
    scales[i]=1/norm;
    for(int j=0;j<NR;j++) lu[i*NR+j]*=scales[i];
  }
  for(int k=0;k<NR;k++) {
    int pivot=k;
    for(int i=k+1;i<NR;i++) if(fabs(lu[i*NR+k])>fabs(lu[pivot*NR+k])) pivot=i;
    if(fabs(lu[pivot*NR+k])<1e-18) return -1;
    pivots[k]=pivot;
    if(pivot!=k) for(int j=0;j<NR;j++) {
      double tmp=lu[k*NR+j];lu[k*NR+j]=lu[pivot*NR+j];lu[pivot*NR+j]=tmp;
    }
    for(int i=k+1;i<NR;i++) {
      /* Exported DAE Jacobians retain exact structural zeros through much of
         elimination. A zero multiplier leaves the entire trailing row intact. */
      if(lu[i*NR+k]==0) continue;
      double multiplier=lu[i*NR+k]/lu[k*NR+k];lu[i*NR+k]=multiplier;
      for(int j=k+1;j<NR;j++) lu[i*NR+j]-=multiplier*lu[k*NR+j];
    }
  }
  return 0;
}
static int factorize(void) {
#if PROFILE_RUNTIME
  double start=profile_now();
#endif
  int status=factorize_impl();
#if PROFILE_RUNTIME
  profile_seconds[1]+=profile_now()-start;profile_calls[1]++;
#endif
  return status;
}
static void solve_lu_impl(double *v) {
  for(int i=0;i<NR;i++) v[i]*=scales[i];
  for(int k=0;k<NR;k++) if(pivots[k]!=k) {
    double tmp=v[k];v[k]=v[pivots[k]];v[pivots[k]]=tmp;
  }
  for(int i=0;i<NR;i++) for(int j=0;j<i;j++) v[i]-=lu[i*NR+j]*v[j];
  for(int i=NR-1;i>=0;i--) {
    for(int j=i+1;j<NR;j++) v[i]-=lu[i*NR+j]*v[j];
    v[i]/=lu[i*NR+i];
  }
}
static void solve_lu(double *v) {
#if PROFILE_RUNTIME
  double start=profile_now();
#endif
  solve_lu_impl(v);
#if PROFILE_RUNTIME
  profile_seconds[2]+=profile_now()-start;profile_calls[2]++;
#endif
}
#if BROYDEN
static void invert(void) {
  for(int col=0;col<NR;col++) {
    double v[NR]={0};v[col]=1;solve_lu(v);
    for(int row=0;row<NR;row++) inverse[row*NR+col]=v[row];
  }
}
static void update_inverse(const double *step,const double *before,const double *after) {
  double change[NR],mapped[NR]={0},right[NR]={0};
  for(int i=0;i<NR;i++) change[i]=after[i]-before[i];
  for(int i=0;i<NR;i++) for(int j=0;j<NR;j++) {
    mapped[i]+=inverse[i*NR+j]*change[j];
    right[j]+=step[i]*inverse[i*NR+j];
  }
  double denominator=0,step_norm=0,mapped_norm=0;
  for(int i=0;i<NR;i++) {
    denominator+=step[i]*mapped[i];step_norm+=step[i]*step[i];mapped_norm+=mapped[i]*mapped[i];
  }
  if(!isfinite(denominator) || fabs(denominator)<1e-8*sqrt(step_norm*mapped_norm) || denominator==0) return;
  for(int i=0;i<NR;i++) {
    double correction=(step[i]-mapped[i])/denominator;
    for(int j=0;j<NR;j++) inverse[i*NR+j]+=correction*right[j];
  }
  counters[7]++;
}
#endif
static void solve(double *v) {
#if BROYDEN
  double result[NR]={0};
  for(int i=0;i<NR;i++) for(int j=0;j<NR;j++) result[i]+=inverse[i*NR+j]*v[j];
  memcpy(v,result,sizeof(result));
#else
  solve_lu(v);
#endif
}
static int jacobian(double t,const double *y,const double *history,double interval,
                    const double *u,int kind,const double *base) {
  if(jacobian_trace_count<4096) {
    int row=0;
    for(int i=1;i<NR;i++) if(fabs(base[i])/row_tolerances[i]>fabs(base[row])/row_tolerances[row]) row=i;
    double *entry=jacobian_trace[jacobian_trace_count++];
    entry[0]=t;entry[1]=interval;entry[2]=kind;entry[3]=clutch_mode;
    entry[4]=row;entry[5]=base[row];entry[6]=fabs(base[row])/row_tolerances[row];
  }
  double trial[NR],r[NR],increments[NR];
  memset(lu,0,sizeof(lu));
  for(int i=0;i<NR;i++) {
    increments[i]=1.4901161193847656e-8*fmax(1,fabs(y[i]));
#if SIGNED_DIFFERENCES
    double value=y[i];
#if INCREMENT_UNKNOWNS
    if(!kind && i<NX) value+=history[i];
#endif
    increments[i]=copysign(increments[i],value);
#endif
  }
  for(int color=1;color<=COLORS;color++) {
    memcpy(trial,y,sizeof(trial));
    for(int col=0;col<NR;col++) if(column_color[col]==color) trial[col]+=increments[col];
    if(evaluate(t,trial,history,interval,u,kind,r)) return -1;
    for(int col=0;col<NR;col++) if(column_color[col]==color)
      for(int entry=column_start[col];entry<column_start[col+1];entry++) {
        int row=row_index[entry];lu[row*NR+col]=(r[row]-base[row])/increments[col];
      }
  }
  counters[1]++;
  last_full_jacobian_time=t;
#if ELIMINATE_ELECTRICAL
  for(int i=0;i<ELECTRICAL_COUNT;i++) {
    memset(lu+electrical_rows[i]*NR,0,NR*sizeof(double));
    lu[electrical_rows[i]*NR+electrical_columns[i]]=1;
  }
#endif
#if ELIMINATE_SLIP
  for(int i=0;i<PROJECTED_STATE_COUNT;i++) {
    memset(lu+slip_rows[i]*NR,0,NR*sizeof(double));
    lu[slip_rows[i]*NR+slip_columns[i]]=1;
  }
#endif
#if RESCALE_FACTORS
  memcpy(raw_jacobian,lu,sizeof(lu));
#endif
  if(factorize()) return -2;
#if BROYDEN
  invert();
#endif
  cached_mode=clutch_mode;cached_kind=kind;cached_interval=interval;valid=1;
#if WHEEL_JACOBIAN
  cached_wheel_region=kind?-1:wheel_region(y);
#endif
#if CACHE_FACTORS
  save_factor(interval,kind);
#endif
  return 0;
}
static double merit(const double *r) {
  double result=0;
  for(int i=0;i<NR;i++) {double v=r[i]*scales[i];result+=v*v;}
  return result;
}
#if WHEEL_JACOBIAN
static int update_selected_columns(double t,const double *y,const double *history,
                                double interval,const double *u,const double *base,const int *columns,int count) {
  double trial[NR],residual[NR],increments[NR];
  for(int selected=0;selected<count;selected++) {
    int col=columns[selected];
    double increment=1.4901161193847656e-8*fmax(1,fabs(y[col]));
#if SIGNED_DIFFERENCES
    double value=y[col];
#if INCREMENT_UNKNOWNS
    value+=col<NX?history[col]:0;
#endif
    increment=copysign(increment,value);
#endif
    increments[col]=increment;
  }
#if COLOR_SELECTED
  for(int color=0;color<SELECTED_COLORS;color++) {
    int active=0;
    memcpy(trial,y,sizeof(trial));
    for(int selected=0;selected<count;selected++) {
      int col=columns[selected];
      if(selected_color[col]==color) {trial[col]+=increments[col];active=1;}
    }
    if(!active) continue;
    if(evaluate(t,trial,history,interval,u,0,residual)) return -1;
    for(int selected=0;selected<count;selected++) {
      int col=columns[selected];
      if(selected_color[col]!=color) continue;
      for(int row=0;row<NR;row++) raw_jacobian[row*NR+col]=0;
      for(int entry=column_start[col];entry<column_start[col+1];entry++) {
        int row=row_index[entry];
        raw_jacobian[row*NR+col]=(residual[row]-base[row])/increments[col];
      }
    }
  }
#endif
#if !COLOR_SELECTED || AUDIT_SELECTED
  for(int selected=0;selected<count;selected++) {
    int col=columns[selected];
    memcpy(trial,y,sizeof(trial));trial[col]+=increments[col];
    if(evaluate(t,trial,history,interval,u,0,residual)) return -1;
    for(int row=0;row<NR;row++) {
      double value=(residual[row]-base[row])/increments[col];
#if AUDIT_SELECTED
      double actual=raw_jacobian[row*NR+col];
      if(!isfinite(value) || !isfinite(actual)) selected_audit[2]++;
      else selected_audit[1]=fmax(selected_audit[1],fabs(value-actual)/fmax(1,fabs(value)));
#else
      raw_jacobian[row*NR+col]=value;
#endif
    }
#if AUDIT_SELECTED
    selected_audit[0]++;
#endif
  }
#endif
#if ELIMINATE_ELECTRICAL
  for(int i=0;i<ELECTRICAL_COUNT;i++) {
    memset(raw_jacobian+electrical_rows[i]*NR,0,NR*sizeof(double));
    raw_jacobian[electrical_rows[i]*NR+electrical_columns[i]]=1;
  }
#endif
#if ELIMINATE_SLIP
  for(int i=0;i<PROJECTED_STATE_COUNT;i++) {
    memset(raw_jacobian+slip_rows[i]*NR,0,NR*sizeof(double));
    raw_jacobian[slip_rows[i]*NR+slip_columns[i]]=1;
  }
#endif
  memcpy(lu,raw_jacobian,sizeof(lu));
  if(factorize()) return -2;
  cached_wheel_region=wheel_region(y);
#if CACHE_FACTORS
  save_factor(interval,0);
#endif
  return 0;
}
#endif
static int nonlinear_inner(double t,double *y,const double *history,double interval,
                     const double *u,int kind) {
  double r[NR],delta[NR],trial[NR],trial_r[NR];
  double previous_norm=INFINITY;
#if ELECTRICAL_PREDICTOR
#if NATIVE_ELECTRICAL_PREDICTOR
  if(evaluate(t,y,history,interval,u,kind,r)) return -1;
  if(bob_electrical_guess(y+NX)) return -5;
#else
  if(kind && fresh_endpoint) {
    /* Initialize the recognized electrical block using its original residuals.
       Every subsequent accepted endpoint still satisfies the full DAE. */
    for(int pass=0;pass<8;pass++) {
      double change=0;
      for(int i=0;i<ELECTRICAL_COUNT;i++) {
        if(evaluate(t,y,history,interval,u,kind,r)) return -1;
        double diagonal=i==ELECTRICAL_COUNT-1?y[ELECTRICAL_VOLTAGE_COLUMN]:1;
        if(!isfinite(diagonal) || diagonal<=0) return -5;
        double correction=r[electrical_rows[i]]/diagonal;
        y[electrical_columns[i]]+=correction;
        change=fmax(change,fabs(correction));
      }
      if(change<1e-8) break;
    }
    valid=0;
  }
#endif
#endif
#if LIMIT_FACTOR_AGE
  if(t-last_full_jacobian_time>MAX_FACTOR_AGE) {
    valid=0;
#if CACHE_FACTORS
    memset(factors,0,sizeof(factors));
#endif
  }
#endif
  if(cached_mode!=clutch_mode || cached_kind!=kind ||
     fabs(cached_interval-interval)>1e-12*fabs(interval)) valid=0;
#if CACHE_FACTORS
  if(!valid && !fresh_endpoint) restore_factor(interval,kind);
#endif
  if(evaluate(t,y,history,interval,u,kind,r)) return -1;
  for(int iteration=0;iteration<NEWTON_ITERATIONS;iteration++) {
    double norm=maximum(r);
    if(norm<1) {
#if ELIMINATE_SLIP
      for(int i=0;i<PROJECTED_STATE_COUNT;i++) y[slip_columns[i]]=projected_slip[i];
#endif
#if ELIMINATE_ELECTRICAL
      for(int i=0;i<ELECTRICAL_COUNT;i++) {
        int col=electrical_columns[i];y[col]=projected_algebraics[col-NX];
      }
#endif
      double stuck_value=0;
#if INCREMENT_UNKNOWNS
      stuck_value=-history[CLUTCH_STATE];
#endif
      if(!kind && clutch_mode==0 && y[CLUTCH_STATE]!=stuck_value) {
        y[CLUTCH_STATE]=stuck_value;
        return evaluate(t,y,history,interval,u,kind,r);
      }
      /* Accepted trial residuals already leave native observables at y. */
      return 0;
    }
    if(iteration==NEWTON_ITERATIONS-1) return record_failure(t,interval,kind,-2,iteration,y,r);
    int local_update=0;
#if WHEEL_JACOBIAN
    if(valid && !kind) {
      local_update=wheel_region(y)!=cached_wheel_region;
      if(local_update && update_selected_columns(t,y,history,interval,u,r,wheel_columns,4)) valid=0;
#if FAST_JACOBIAN
      if(valid && iteration>0 && norm>.2*previous_norm) {
        local_update=1;fast_jacobians++;
        if(update_selected_columns(t,y,history,interval,u,r,fast_columns,FAST_COLUMNS)) valid=0;
      }
#endif
    }
#endif
    if(!valid || fresh_endpoint || (!local_update && iteration>0 && iteration%(FAST_JACOBIAN?9:(BROYDEN?6:3))==0))
      if(jacobian(t,y,history,interval,u,kind,r)) return record_failure(t,interval,kind,-3,iteration,y,r);
    previous_norm=norm;
    for(int i=0;i<NR;i++) delta[i]=-r[i];
    solve(delta);
    double initial_merit=merit(r),alpha=1;
#if BRAKE_LINE_SEARCH
    if(!kind) {
      double band=fmax(bob_read(BRAKE_BAND_INDEX,1),1e-6);
      for(int wheel=0;wheel<4;wheel++) {
        int col=wheel_columns[wheel];double speed=y[col],change=delta[col];
#if INCREMENT_UNKNOWNS
        speed+=history[col];
#endif
        if((speed>band && speed+change<band) || (speed<-band && speed+change>-band)) {
          double fraction=(copysign(band,speed)-speed)/change;
          alpha=fmin(alpha,fmax(1e-12,fraction*(1+1e-7)));
        }
      }
    }
#endif
    int accepted=0;
    for(int backtrack=0;backtrack<6;backtrack++,alpha*=.5) {
      for(int i=0;i<NR;i++) trial[i]=y[i]+alpha*delta[i];
#if BRAKE_PREDICTOR
      if(!kind) {
        double band=fmax(bob_read(BRAKE_BAND_INDEX,1),1e-6);
        for(int wheel=0;wheel<4;wheel++) {
          int col=wheel_columns[wheel];
          double origin=0;
#if INCREMENT_UNKNOWNS
          origin=history[col];
#endif
          double speed=origin+y[col],next=origin+trial[col];
          if((speed>band && next<-band) || (speed<-band && next>band))
            trial[col]=copysign(.5*band,speed)-origin;
        }
      }
#endif
      if(evaluate(t,trial,history,interval,u,kind,trial_r)) continue;
      double next_norm=maximum(trial_r);
      if(next_norm<1 || next_norm<.9*norm || merit(trial_r)<initial_merit) {
#if BROYDEN
        double step[NR];for(int i=0;i<NR;i++) step[i]=trial[i]-y[i];
        update_inverse(step,r,trial_r);
#endif
        memcpy(y,trial,sizeof(trial));memcpy(r,trial_r,sizeof(r));accepted=1;break;
      }
    }
    if(!accepted) {
      valid=0;
      if(evaluate(t,y,history,interval,u,kind,r)) return -1;
    }
    counters[2]++;
  }
  return -4;
}
static int nonlinear(double t,double *y,const double *history,double interval,
                     const double *u,int kind) {
#if INCREMENT_UNKNOWNS
  if(!kind) {
    stage_origin=history;
    for(int i=0;i<NX;i++) y[i]-=history[i];
  }
#endif
  int status=nonlinear_inner(t,y,history,interval,u,kind);
#if INCREMENT_UNKNOWNS
  if(!kind) for(int i=0;i<NX;i++) {
    solved_rate[i]=y[i]/interval;
    y[i]+=history[i];
  }
#endif
  return status;
}
static int stage(double t,double *y,const double *history,double interval,const double *u,
                 int origin_mode,double origin_speed,double origin_margin,double node,double *crossing) {
#if LOCALIZE_CLUTCH
  if(root_trial) {
    clutch_mode=root_mode;
    int status=nonlinear(t,y,history,interval,u,0);
    double margin=clutch_mode?clutch_mode*y[CLUTCH_STATE]:
      bob_read(STATIC_INDEX,0)-fabs(bob_read(TORQUE_INDEX,0));
    if(!status && margin<-(clutch_mode?1e-8:1e-7) && node<first_crossing) first_crossing=node;
    return status;
  }
#endif
  double original[NR];memcpy(original,y,sizeof(original));
  int previous=clutch_mode;
  int retain=previous && previous*history[CLUTCH_STATE]>1e-8 && previous*y[CLUTCH_STATE]>1e-8;
  int choices[3]={retain?previous:0,0,retain?-previous:0};
  for(int attempt=0;attempt<3;attempt++) {
    clutch_mode=choices[attempt];
    memcpy(y,original,sizeof(original));
    int status=nonlinear(t,y,history,interval,u,0);
    double torque=bob_read(TORQUE_INDEX,0),capacity=bob_read(STATIC_INDEX,0);
    int admissible=clutch_mode?clutch_mode*y[CLUTCH_STATE]>=-1e-9:fabs(torque)<=capacity+1e-7;
#if EVENT_PREDICTOR
    if(!status && !admissible && clutch_mode==origin_mode) {
      double fraction=-1;
      if(origin_mode && origin_mode*origin_speed>0)
        fraction=node*origin_speed/(origin_speed-y[CLUTCH_STATE]);
      else if(!origin_mode && origin_margin>0)
        fraction=node*origin_margin/(origin_margin+fabs(torque)-capacity);
      if(fraction>0 && fraction<1 && fraction<*crossing) *crossing=fraction;
    }
#endif
    if(!status && admissible) return 0;
    counters[4]++;
    if(!attempt && !retain) {
      int preferred=status?(previous?previous:(original[CLUTCH_STATE]>=0?1:-1)):(torque>=0?1:-1);
      choices[1]=preferred;choices[2]=-preferred;
    }
  }
  return -1;
}

static int step_refined(double t,double h,double *x,double *dx,double *z,
                        const double *u0,const double *u1,int depth,double minimum_interval) {
  if(!checkpoint || !(h>0)) return -1;
  double old_x[NX],old_dx[NX],old_z[NZ];
  memcpy(old_x,x,sizeof(old_x));memcpy(old_dx,dx,sizeof(old_dx));memcpy(old_z,z,sizeof(old_z));
  unsigned char *saved=checkpoint+depth*checkpoint_size;
  bob_frozen_copy(saved,0);
  int old_mode=clutch_mode,status=0,transition=0,refinement_attempted=0;
#if EVENT_PREDICTOR
  /* A rejected parent trial restores frozen arrays. Refresh local observables
     before using their torque margin to predict this child's transition. */
  double origin_residual[NR];
  if(bob_res(t,x,dx,z,u0,origin_residual)) return -25;
  counters[0]++;
#endif
#if EXPONENTIAL_MOTOR
  double motor_origin_residual[NR],motor_commands[STAGES];
  if(bob_res(t,x,dx,z,u0,motor_origin_residual))return -27;
  counters[0]++;
  motor_lag_initial=x[MOTOR_TORQUE_STATE];motor_lag_command0=bob_read(MOTOR_COMMAND_INDEX,0);
  motor_lag_tau=bob_read(MOTOR_TAU_INDEX,1);
  if(!(motor_lag_tau>0))return -28;
  motor_commands[0]=motor_lag_command0;
#endif
  double crossing=1,origin_margin=bob_read(STATIC_INDEX,0)-fabs(bob_read(TORQUE_INDEX,0));
  double rates[STAGES][NX],y[NR],history[NX],u[NU];
  double stage_z[STAGES][NZ];
  memcpy(y+NX,z,NZ*sizeof(double));
  for(int s=0;s<STAGES;s++) {
    if(s==0 && tableau[0][0]==0) {
      memcpy(rates[0],old_dx,sizeof(old_dx));
      memcpy(stage_z[0],old_z,sizeof(old_z));
      continue;
    }
#if PREDICT_ALGEBRAICS
    if(s && nodes[s-1]>0) for(int i=0;i<NZ;i++)
      y[NX+i]=old_z[i]+nodes[s]/nodes[s-1]*(y[NX+i]-old_z[i]);
#endif
    double extrapolation=0;
#if STAGE_PREDICTOR
    if(s>=2 && fabs(nodes[s-1]-nodes[s-2])>1e-10) {
      extrapolation=(nodes[s]-nodes[s-1])/(nodes[s-1]-nodes[s-2]);
      if(fabs(extrapolation)>2) extrapolation=0;
      for(int i=0;i<NZ;i++)
        y[NX+i]=stage_z[s-1][i]+extrapolation*(stage_z[s-1][i]-stage_z[s-2][i]);
    }
#endif
    for(int i=0;i<NX;i++) {
      history[i]=old_x[i];
      for(int j=0;j<s;j++) history[i]+=h*tableau[s][j]*rates[j][i];
      y[i]=history[i]+GAMMA*h*(s?rates[s-1][i]:old_dx[i]);
      if(s>=2) y[i]+=GAMMA*h*extrapolation*(rates[s-1][i]-rates[s-2][i]);
    }
#if BRAKE_PREDICTOR
    double band=fmax(bob_read(BRAKE_BAND_INDEX,1),1e-6);
    for(int wheel=0;wheel<4;wheel++) {
      int col=wheel_columns[wheel];
      if((old_x[col]>band && y[col]<-band) || (old_x[col]<-band && y[col]>band))
        y[col]=copysign(.5*band,old_x[col]);
    }
#endif
    for(int i=0;i<NU;i++) u[i]=u0[i]+nodes[s]*(u1[i]-u0[i]);
#if EXPONENTIAL_MOTOR
    motor_lag_base=motor_lag_lawson(motor_lag_initial,motor_lag_command0,
        motor_commands,tableau[s],nodes,s,nodes[s],h/motor_lag_tau);
#endif
    if(stage(t+nodes[s]*h,y,history,GAMMA*h,u,old_mode,old_x[CLUTCH_STATE],origin_margin,nodes[s],&crossing))
      {status=-10-s;goto failure;}
#if EXPONENTIAL_MOTOR
    motor_commands[s]=bob_read(MOTOR_COMMAND_INDEX,0);
#endif
    if(clutch_mode!=old_mode) transition=1;
    memcpy(stage_z[s],y+NX,NZ*sizeof(double));
    for(int i=0;i<NX;i++) {
#if INCREMENT_UNKNOWNS
      rates[s][i]=solved_rate[i];
#else
      rates[s][i]=(y[i]-history[i])/(GAMMA*h);
#endif
    }
  }
  memcpy(x,y,NX*sizeof(double));memcpy(dx,rates[STAGES-1],NX*sizeof(double));memcpy(z,y+NX,NZ*sizeof(double));
#if EMBEDDED_CONTROL
  double error_norm=0;
  int error_state=-1;
  double absolute_error=0;
  for(int i=0;i<NX;i++) {
    double error=0;
    for(int s=0;s<STAGES;s++) error+=h*error_weights[s]*rates[s][i];
#if EXPONENTIAL_MOTOR
    if(i==MOTOR_TORQUE_STATE) {
      error=0;
      for(int j=0;j<STAGES;j++)error+=h/motor_lag_tau*error_weights[j]*
          exp(-(1-nodes[j])*h/motor_lag_tau)*(motor_commands[j]-motor_commands[0]);
    }
#endif
    double tolerance=EMBEDDED_TOLERANCE*(1+fmax(fabs(old_x[i]),fabs(x[i])));
    if(i==MOTOR_TORQUE_STATE)tolerance=fmax(tolerance,MOTOR_TORQUE_ABSOLUTE_TOLERANCE);
    if(fabs(error)/tolerance>error_norm) {
      error_norm=fabs(error)/tolerance;error_state=i;absolute_error=fabs(error);
    }
  }
  if(error_state>=0) {embedded_dominant[error_state]++;if(error_norm>1)embedded_dominant[NX+error_state]++;}
  transition=error_norm>1;
#if LOCALIZE_CLUTCH
  if(root_trial) {
    root_error=error_norm;root_error_state=error_state;root_absolute_error=absolute_error;transition=0;
  }
#endif
  if(transition && (depth>=MAX_DEPTH || h<=minimum_interval*(1+1e-10))) {
    status=-26;goto failure;
  }
#endif
  for(int event=0;event<16;event++) {
    double r[NR],reset[NX];
    memcpy(y,dx,NX*sizeof(double));memcpy(y+NX,z,NZ*sizeof(double));
    if(evaluate(t+h,y,x,1,u1,1,r)) {status=-20;goto failure;}
    uint64_t before=bob_mode_signature();
#if LOCALIZE_CLUTCH
    if(!root_trial) {
#endif
    if(bob_update_mode(reset)) {status=-21;goto failure;}
    for(int i=0;i<NX;i++) if(reset[i]!=x[i]) {status=-22;goto failure;}
#if LOCALIZE_CLUTCH
    }
#endif
    if(bob_mode_signature()==before) {
#if CONSISTENT_ENDPOINT
      /* A projected sticking stage can end at zero slip with a nonzero stage
         derivative. The explicit first stage needs consistent endpoint rates. */
      if(maximum(r)>=1) {
        if(nonlinear(t+h,y,x,1,u1,1)) {status=-23;goto failure;}
        memcpy(dx,y,NX*sizeof(double));memcpy(z,y+NX,NZ*sizeof(double));
        continue;
      }
#endif
      goto accepted;
    }
    counters[3]++;valid=0;
    if(nonlinear(t+h,y,x,1,u1,1)) {status=-23;goto failure;}
    memcpy(dx,y,NX*sizeof(double));memcpy(z,y+NX,NZ*sizeof(double));
  }
  status=-24;
  goto failure;
accepted:
  if(transition && depth<MAX_DEPTH && h>minimum_interval*(1+1e-10)) {
    refinement_attempted=1;
    memcpy(x,old_x,sizeof(old_x));memcpy(dx,old_dx,sizeof(old_dx));memcpy(z,old_z,sizeof(old_z));
    bob_frozen_copy(saved,1);clutch_mode=old_mode;valid=0;
    double middle[NU];
    double fraction=.5;
#if EVENT_PREDICTOR
    if(crossing<1) fraction=fmax(.1,fmin(.9,crossing));
#endif
    for(int i=0;i<NU;i++) middle[i]=u0[i]+fraction*(u1[i]-u0[i]);
    counters[5]++;
    status=step_refined(t,h*fraction,x,dx,z,u0,middle,depth+1,minimum_interval);
    if(!status) status=step_refined(t+h*fraction,h*(1-fraction),x,dx,z,middle,u1,depth+1,minimum_interval);
    if(status) goto failure;
  }
  return 0;
failure:
#if REFINE_FAILURES
  if(!refinement_attempted && status<=-10 && status>-10-STAGES && depth<MAX_DEPTH && h>minimum_interval*(1+1e-10)) {
    transition=1;crossing=1;
    goto accepted;
  }
#endif
  memcpy(x,old_x,sizeof(old_x));memcpy(dx,old_dx,sizeof(old_dx));memcpy(z,old_z,sizeof(old_z));
  bob_frozen_copy(saved,1);clutch_mode=old_mode;valid=0;
  return status;
}

#if LOCALIZE_CLUTCH
static int settle_endpoint(double t,double *x,double *dx,double *z,const double *u) {
  double y[NR],r[NR],reset[NX];
  memcpy(y,dx,NX*sizeof(double));memcpy(y+NX,z,NZ*sizeof(double));
  if(nonlinear(t,y,x,1,u,1)) return -41;
  for(int event=0;event<16;event++) {
    if(evaluate(t,y,x,1,u,1,r)) return -42;
    uint64_t before=bob_mode_signature();
    int direction_changed=0;
#if LOCALIZE_SHAFT
    double motor_direction=bob_read(MOTOR_DIRECTION,0),vcu_direction=bob_read(VCU_DIRECTION,0);
#endif
    if(bob_update_mode(reset)) return -43;
#if LOCALIZE_SHAFT
    direction_changed=(motor_direction!=bob_read(MOTOR_DIRECTION,0) || vcu_direction!=bob_read(VCU_DIRECTION,0));
#endif
    for(int i=0;i<NX;i++) if(reset[i]!=x[i]) return -44;
    if(before==bob_mode_signature() && !direction_changed) {
      memcpy(dx,y,NX*sizeof(double));memcpy(z,y+NX,NZ*sizeof(double));return 0;
    }
    valid=0;
    /* A newly selected native branch can change the algebraic electrical
       balance at fixed mechanical state. Rebuild its Newton linearization. */
    fresh_endpoint=direction_changed;
    int status=nonlinear(t,y,x,1,u,1);
    fresh_endpoint=0;
    if(status) return -45;
  }
  return -46;
}
static int step_localized(double t,double h,double *x,double *dx,double *z,const double *u0,const double *u1) {
  double at=t,end=t+h;
  for(int segment=0;segment<64 && at<end-1e-12;segment++) {
    double old_x[NX],old_dx[NX],old_z[NZ],start_u[NU],trial_u[NU],r[NR];
    memcpy(old_x,x,sizeof(old_x));memcpy(old_dx,dx,sizeof(old_dx));memcpy(old_z,z,sizeof(old_z));
    bob_frozen_copy(root_checkpoint,0);
    int old_mode=clutch_mode;
    for(int i=0;i<NU;i++) start_u[i]=u0[i]+(at-t)/h*(u1[i]-u0[i]);
    if(bob_res(at,x,dx,z,start_u,r)) return -47;
#if LOCALIZE_SHAFT
    double shaft_sign[2]={bob_read(MOTOR_DIRECTION,0),bob_read(VCU_DIRECTION,0)*bob_read(VCU_SPEED_SIGN,1)};
    double shaft_eps[2]={bob_read(MOTOR_EPS,1),bob_read(VCU_EPS,1)};
    double shaft_initial[2];
    for(int i=0;i<2;i++) shaft_initial[i]=shaft_sign[i]*old_x[MOTOR_STATE]+shaft_eps[i];
#endif
    double lower=0,upper=end-at,span=upper;
#if EMBEDDED_CONTROL
    if(suggested_interval>0) upper=fmin(upper,suggested_interval);
    /* Avoid leaving a tiny final fragment solely because of the controller's
       proposed interval. The embedded error test still governs this trial. */
    if(upper>.9*(end-at)) upper=end-at;
    span=upper;
#endif
#if WHEEL_JACOBIAN
    if(BRAKE_TRANSITION_RATE>0 && start_u[BRAKE_INPUT]>0) {
      double band=fmax(bob_read(BRAKE_BAND_INDEX,1),1e-6);
      for(int wheel=0;wheel<4;wheel++) {
        int col=wheel_columns[wheel];double acceleration=fabs(old_dx[col]);
        if(acceleration>1 && fabs(old_x[col])>band && old_x[col]*old_dx[col]<0 &&
            fabs(old_x[col])<=band+2*span*acceleration)
          upper=fmin(upper,1.0/BRAKE_TRANSITION_RATE);
      }
      span=upper;
    }
#endif
    double lower_margin=old_mode?old_mode*x[CLUTCH_STATE]:bob_read(STATIC_INDEX,0)-fabs(bob_read(TORQUE_INDEX,0));
    double initial_margin=lower_margin;
    double upper_margin=0;
    int bracket=0,finished=0,event_type=0;
    for(int iteration=0;iteration<32;iteration++) {
      memcpy(x,old_x,sizeof(old_x));memcpy(dx,old_dx,sizeof(old_dx));memcpy(z,old_z,sizeof(old_z));
      bob_frozen_copy(root_checkpoint,1);clutch_mode=old_mode;valid=0;
      for(int i=0;i<NU;i++) trial_u[i]=u0[i]+(at+span-t)/h*(u1[i]-u0[i]);
      root_trial=1;root_mode=old_mode;first_crossing=1;root_error=0;
      int status=step_refined(at,span,x,dx,z,start_u,trial_u,0,span);
      root_trial=0;
      if(status) {
#if LOCALIZE_SHAFT
        /* A stage far beyond a direction switch can leave the frozen branch
           without a convergent trial. Approach the event from a smaller step. */
        if(status<=-11 && status>=-10-STAGES && span>1e-9) {
          span*=.5;upper=span;lower=0;bracket=0;event_type=0;
          lower_margin=initial_margin;counters[5]++;
          continue;
        }
#endif
        return status;
      }
      if(root_error>1) {
        span*=fmax(.1,fmin(.8,.8*pow(root_error,-.2)));
        if(span<1e-9) return -50;
        lower=0;upper=span;bracket=0;event_type=0;
        lower_margin=initial_margin;
#if EMBEDDED_CONTROL
        suggested_interval=span;
#endif
        counters[5]++;
        continue;
      }
      double margin=old_mode?old_mode*x[CLUTCH_STATE]:bob_read(STATIC_INDEX,0)-fabs(bob_read(TORQUE_INDEX,0));
      double tolerance=old_mode?1e-8:1e-7;
#if LOCALIZE_SHAFT
      if(!bracket) {
        double earliest=margin<0?initial_margin/(initial_margin-margin):2;
        for(int i=0;i<2;i++) {
          double final=shaft_sign[i]*x[MOTOR_STATE]+shaft_eps[i];
          if(final<0 && shaft_initial[i]>=-1e-10) {
            double fraction=shaft_initial[i]/(shaft_initial[i]-final);
            if(fraction<earliest) {event_type=i+1;earliest=fraction;}
          }
        }
      }
      if(event_type) {
        int event=event_type-1;
        margin=shaft_sign[event]*x[MOTOR_STATE]+shaft_eps[event];
        tolerance=1e-10;
        if(!bracket) lower_margin=shaft_initial[event];
      }
#endif
      if(event_trace_count<8192) {
        double *entry=event_trace[event_trace_count++];
        entry[0]=at;entry[1]=span;entry[2]=root_error;entry[3]=margin;entry[4]=event_type;
        entry[8]=root_error_state;entry[9]=root_absolute_error;
#if LOCALIZE_SHAFT
        entry[5]=x[MOTOR_STATE];entry[6]=bob_read(MOTOR_DIRECTION,0);entry[7]=bob_read(VCU_DIRECTION,0);
#endif
      }
      if(!bracket && margin>=-tolerance) {
        if(first_crossing<1 && span>1e-7) {span*=first_crossing;upper=span;continue;}
        at+=span;finished=1;
        status=settle_endpoint(at,x,dx,z,trial_u);
        if(status) return status;
#if EMBEDDED_CONTROL
        suggest_interval(span);
#endif
        break;
      }
      if(fabs(margin)<=tolerance || (bracket && upper-lower<(event_type?1e-10:ROOT_TIME_TOLERANCE))) {
        at+=span;
#if LOCALIZE_SHAFT
        if(event_type) {
          int event=event_type-1;
          x[MOTOR_STATE]=(-shaft_eps[event]-1e-10)/shaft_sign[event];
        } else
#endif
        {
          clutch_mode=old_mode?0:(bob_read(TORQUE_INDEX,0)>=0?1:-1);
          x[CLUTCH_STATE]=0;
        }
        valid=0;
        counters[3]++;
        status=settle_endpoint(at,x,dx,z,trial_u);
        if(status) return status;
#if EMBEDDED_CONTROL
        suggest_interval(span);
#endif
        finished=1;break;
      }
      if(margin<0) {upper=span;upper_margin=margin;bracket=1;}
      else {lower=span;lower_margin=margin;}
      double fraction=lower_margin/(lower_margin-upper_margin);
      /* Keep a bracket while allowing a nearly linear event surface to land
         close to an endpoint. Periodic bisection limits secant stagnation. */
      if(iteration%3==2) fraction=.5;
      span=lower+fmax(.001,fmin(.999,fraction))*(upper-lower);
      counters[5]++;
    }
    if(!finished) return -48;
  }
  return at>=end-1e-12?0:-49;
}
#endif

int lite_step(double t,double h,double *x,double *dx,double *z,const double *u0,const double *u1) {
#if LOCALIZE_CLUTCH
  return step_localized(t,h,x,dx,z,u0,u1);
#else
  return step_refined(t,h,x,dx,z,u0,u1,0,h/(1<<EVENT_REFINEMENT));
#endif
}
