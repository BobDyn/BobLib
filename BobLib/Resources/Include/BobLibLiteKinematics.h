#ifndef BOBLIB_LITE_KINEMATICS_H
#define BOBLIB_LITE_KINEMATICS_H
#include "BobLibCornerGeometry.h"

/* Complete vehicle evaluation with caller-owned outputs and stack scratch.
   Array storage follows the Modelica external-C row-major convention. */
static void bl_cross(const double *a, const double *b, double *out) {
  double v[3] = {a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]};
  memcpy(out,v,sizeof(v));
}
static void bl_rotate(const double *r, const double *v, double *out) {
  double x[3]; int i,j;
  for(i=0;i<3;i++) { x[i]=0; for(j=0;j<3;j++) x[i]+=r[3*i+j]*v[j]; }
  memcpy(out,x,sizeof(x));
}
static void bl_spin(const double *r, const double *dr, double *w) {
  const int row[3]={2,0,1},col[3]={1,2,0}; int i,k;
  for(i=0;i<3;i++) { w[i]=0; for(k=0;k<3;k++) w[i]+=dr[3*row[i]+k]*r[3*col[i]+k]; }
}
static void BobLib_liteVehicleKinematicsUncached(const double *cg,const double *mid,
    const double *sourceMass,const double *sourceInertia,const double *geometry,
    const double *centers,const double *rack,const double *q,const double *qd,
    double *mass,double *inertia,double *position,double *rotation,
    double *jv,double *jw,double *velocity,double *omega,
    double *linearBias,double *angularBias,double *wheel) {
  int c,a,b,i,j,k,l,body,source;
  const double axis[3]={1,0,0};
  double rear[9]={1,0,0,0,cos(q[4]),-sin(q[4]),0,sin(q[4]),cos(q[4])};
  const double ident[9]={1,0,0,0,1,0,0,0,1};
  memset(position,0,51*sizeof(double)); memset(rotation,0,153*sizeof(double));
  memset(jv,0,306*sizeof(double)); memset(jw,0,306*sizeof(double));
  memset(velocity,0,51*sizeof(double)); memset(omega,0,51*sizeof(double));
  memset(linearBias,0,51*sizeof(double)); memset(angularBias,0,51*sizeof(double));
  mass[0]=sourceMass[0]; memcpy(inertia,sourceInertia,9*sizeof(double));
  memcpy(rotation,ident,9*sizeof(double));
  for(c=0;c<4;c++) {
    double key[42],mirror[3]={1,c%2?-1:1,1},transform[9];
    double rate=qd[c],travel=c<2?q[5]:0,travelRate=c<2?qd[5]:0;
    BobCornerPartials scratch; const BobCornerPartials *corner;
    double relativeOmega[3]={c<2?0:qd[4],0,0};
    a=c/2;
    for(i=0;i<24;i++) key[i]=geometry[24*a+i]*mirror[i%3];
    for(i=0;i<3;i++) key[24+i]=rack[3*a+i]*mirror[i];
    for(i=0;i<12;i++) key[27+i]=centers[12*a+i]*mirror[i%3];
    memcpy(key+39,axis,3*sizeof(double));
    corner=BobLib_cornerLookup(key,q[c],travel,&scratch);
    memcpy(transform,c<2?ident:rear,9*sizeof(double));
    {
      double x[3],y[3];
      for(i=0;i<3;i++) x[i]=corner->wheel[i][0]-mid[i];
      bl_rotate(transform,x,y);
      for(i=0;i<3;i++) wheel[3*c+i]=mid[i]-cg[i]+y[i];
    }
    for(b=0;b<4;b++) {
      double R[9],Rd[9],Rdd[9],Rq[9],Rs[9],angular[3],angularQ[3],angularS[3],ab[3];
      double local[3],offset[3],v[3],pb[3],x[3],y[3],z[3],dp[3],mapped[3];
      body=1+4*c+b; source=1+4*a+b;
      mass[body]=sourceMass[source];
      for(i=0;i<3;i++) for(j=0;j<3;j++) {
        k=3*i+j;
        inertia[9*body+k]=sourceInertia[9*source+k]*mirror[i]*mirror[j];
        R[k]=corner->rotation[b][i][j][0];
        Rq[k]=corner->rotation[b][i][j][1]; Rs[k]=corner->rotation[b][i][j][2];
        Rd[k]=bp_time(corner->rotation[b][i][j],rate,travelRate,1);
        Rdd[k]=bp_time(corner->rotation[b][i][j],rate,travelRate,2);
      }
      bl_spin(R,Rd,angular); bl_spin(R,Rq,angularQ); bl_spin(R,Rs,angularS);
      bl_spin(R,Rdd,ab);
      /* dR*dR' is symmetric, and cancels in the axial skew projection.
         Include its off-diagonal entries to match the analytical derivative. */
      for(i=0;i<3;i++) {
        int row=(i+2)%3,col=(i+1)%3;
        for(k=0;k<3;k++) ab[i]+=Rd[3*row+k]*Rd[3*col+k];
      }
      for(i=0;i<3;i++) {
        const double *point=corner->position[b][i];
        local[i]=point[0]-mid[i];
        v[i]=bp_time(point,rate,travelRate,1); pb[i]=bp_time(point,rate,travelRate,2);
      }
      bl_rotate(transform,local,offset);
      for(i=0;i<3;i++) position[3*body+i]=mid[i]-cg[i]+offset[i];
      for(i=0;i<3;i++) for(j=0;j<3;j++) {
        rotation[9*body+3*i+j]=0;
        for(l=0;l<3;l++) rotation[9*body+3*i+j]+=transform[3*i+l]*R[3*l+j];
      }
      for(k=0;k<2;k++) {
        int column=k==0?c:5;
        if(k==1 && c>=2) continue;
        for(i=0;i<3;i++) dp[i]=corner->position[b][i][k+1];
        bl_rotate(transform,dp,mapped);
        for(i=0;i<3;i++) jv[(3*body+i)*6+column]=mapped[i];
        bl_rotate(transform,k==0?angularQ:angularS,mapped);
        for(i=0;i<3;i++) jw[(3*body+i)*6+column]=mapped[i];
      }
      if(c>=2) {
        bl_cross(axis,offset,x);
        for(i=0;i<3;i++) { jv[(3*body+i)*6+4]=x[i]; jw[(3*body+i)*6+4]=axis[i]; }
      }
      bl_rotate(transform,v,x); bl_cross(relativeOmega,offset,y);
      for(i=0;i<3;i++) velocity[3*body+i]=x[i]+y[i];
      bl_cross(relativeOmega,x,z); bl_rotate(transform,pb,x); bl_cross(relativeOmega,y,y);
      for(i=0;i<3;i++) linearBias[3*body+i]=x[i]+2*z[i]+y[i];
      bl_rotate(transform,angular,x); bl_cross(relativeOmega,x,y); bl_rotate(transform,ab,z);
      for(i=0;i<3;i++) { omega[3*body+i]=relativeOmega[i]+x[i]; angularBias[3*body+i]=z[i]+y[i]; }
    }
  }
}
/* Exact last-call memoization. All calibration values participate in the key,
   so alternating vehicle instances on one thread cannot share stale results.
   Thread-local storage isolates simultaneous FMU instances. Unsupported
   compilers retain the uncached path. No simulation state is stored here. */
static void BobLib_liteVehicleKinematics(const double *cg,const double *mid,
    const double *sourceMass,const double *sourceInertia,const double *geometry,
    const double *centers,const double *rack,const double *q,const double *qd,
    double *mass,double *inertia,double *position,double *rotation,
    double *jv,double *jw,double *velocity,double *omega,
    double *linearBias,double *angularBias,double *wheel) {
#if (defined(__GNUC__) || defined(__clang__)) && !defined(BOBLIB_DISABLE_GEOMETRY_CACHE)
  static __thread int valid;
  static __thread double previous[186],result[1202];
  double key[186];
  const double *inputs[]={q,qd,cg,mid,sourceMass,sourceInertia,geometry,centers,rack};
  const int sizes[]={6,6,3,3,9,81,48,24,6};
  double *outputs[]={mass,inertia,position,rotation,jv,jw,velocity,omega,linearBias,angularBias,wheel};
  const int lengths[]={17,153,51,153,306,306,51,51,51,51,12};
  int offset=0;
  for(int i=0;i<9;i++) {
    memcpy(key+offset,inputs[i],sizes[i]*sizeof(double)); offset+=sizes[i];
  }
  if(valid && memcmp(key,previous,sizeof(key))==0) {
    offset=0;
    for(int i=0;i<11;i++) {
      memcpy(outputs[i],result+offset,lengths[i]*sizeof(double)); offset+=lengths[i];
    }
    return;
  }
  valid=0;
#endif
  BobLib_liteVehicleKinematicsUncached(cg,mid,sourceMass,sourceInertia,geometry,
    centers,rack,q,qd,mass,inertia,position,rotation,jv,jw,velocity,omega,
    linearBias,angularBias,wheel);
#if (defined(__GNUC__) || defined(__clang__)) && !defined(BOBLIB_DISABLE_GEOMETRY_CACHE)
  memcpy(previous,key,sizeof(key)); offset=0;
  for(int i=0;i<11;i++) {
    memcpy(result+offset,outputs[i],lengths[i]*sizeof(double)); offset+=lengths[i];
  }
  valid=1;
#endif
}
#endif
