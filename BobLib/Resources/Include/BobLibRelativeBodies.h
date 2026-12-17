#ifndef BOBLIB_RELATIVE_BODIES_H
#define BOBLIB_RELATIVE_BODIES_H
#include "BobLibMovingBodies.h"

static void BobLib_assembleRelativeBodies(int bodies,int local,
    const double *mass,const double *inertia,const double *rotation,const double *offset,
    const double *linear,const double *angular,const double *relativeVelocity,
    const double *relativeOmega,const double *relativeLinearBias,const double *relativeAngularBias,
    const double *baseOmega,const double *gravity,const double *force,const double *moment,
    double *matrix,double *bias) {
  double omega[3*bodies],linearBias[3*bodies],angularBias[3*bodies],totalForce[3*bodies];
  for(int b=0;b<bodies;b++) {
    double first[3],centripetal[3],coriolis[3],angularTransport[3];
    bm_cross(baseOmega,offset+3*b,first);
    bm_cross(baseOmega,first,centripetal);
    bm_cross(baseOmega,relativeVelocity+3*b,coriolis);
    bm_cross(baseOmega,relativeOmega+3*b,angularTransport);
    for(int j=0;j<3;j++) {
      int k=3*b+j;
      omega[k]=baseOmega[j]+relativeOmega[k];
      linearBias[k]=centripetal[j]+2*coriolis[j]+relativeLinearBias[k];
      angularBias[k]=angularTransport[j]+relativeAngularBias[k];
      totalForce[k]=force[k]+mass[b]*gravity[j];
    }
  }
  BobLib_assembleMovingBodies(bodies,local,mass,inertia,rotation,offset,linear,angular,
    omega,linearBias,angularBias,totalForce,moment,matrix,bias);
}
#endif
