/* Exact first-order-lag convolution moments for normalized time powers 0,1,2.
   The caller supplies the actuator time constant through r = interval/tau. */
#ifndef BOB_MOTOR_LAG_QUADRATURE_H
#define BOB_MOTOR_LAG_QUADRATURE_H
#include <math.h>
static void motor_lag_moments(double r,double *decay,double *m) {
  *decay=exp(-r);
  if(r<.05) {
    for(int k=0;k<3;k++) {
      double term=r/(k+1),sum=term;
      for(int n=1;n<16;n++) {term*=-r/(k+n+1);sum+=term;}
      m[k]=sum;
    }
  } else {
    m[0]=-expm1(-r);m[1]=1-m[0]/r;m[2]=1-2*m[1]/r;
  }
}
static double motor_lag_linear(double initial,double command0,double command1,double r) {
  double decay,m[3];motor_lag_moments(r,&decay,m);
  return decay*initial+command0*m[0]+(command1-command0)*m[1];
}
static double motor_lag_curvature_error(double command0,double middle,double command1,double node,double r) {
  double decay,m[3];motor_lag_moments(r,&decay,m);
  double quadratic=((middle-command0)/node-(command1-command0))/(node-1);
  return quadratic*(m[2]-m[1]);
}
/* Shifted integrating-factor RK stage. Commands and weights contain only
   already available stages. The current implicit command is added by caller. */
static double motor_lag_lawson(double initial,double command0,const double *commands,
    const double *weights,const double *nodes,int count,double node,double r) {
  double value=command0+exp(-node*r)*(initial-command0);
  for(int j=0;j<count;j++)value+=r*weights[j]*exp(-(node-nodes[j])*r)*(commands[j]-command0);
  return value;
}
#endif
