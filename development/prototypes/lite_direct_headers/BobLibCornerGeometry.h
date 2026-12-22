#ifndef BOBLIB_CORNER_GEOMETRY_H
#define BOBLIB_CORNER_GEOMETRY_H

#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "ModelicaUtilities.h"

/* Value and first two directional derivatives, stored entirely on the stack. */
typedef struct { double d[3]; } BobCornerJet;
typedef struct { BobCornerJet e[3]; } BobCornerVector;

static BobCornerJet bc_j(double v, double d, double dd) {
  BobCornerJet a = {{v,d,dd}}; return a;
}
static BobCornerJet bc_add(BobCornerJet a, BobCornerJet b) {
  return bc_j(a.d[0]+b.d[0],a.d[1]+b.d[1],a.d[2]+b.d[2]);
}
static BobCornerJet bc_scale(BobCornerJet a, double s) {
  return bc_j(s*a.d[0],s*a.d[1],s*a.d[2]);
}
static BobCornerJet bc_sub(BobCornerJet a, BobCornerJet b) {
  return bc_add(a,bc_scale(b,-1));
}
static BobCornerJet bc_mul(BobCornerJet a, BobCornerJet b) {
  return bc_j(a.d[0]*b.d[0],a.d[1]*b.d[0]+a.d[0]*b.d[1],
    a.d[2]*b.d[0]+2*a.d[1]*b.d[1]+a.d[0]*b.d[2]);
}
static BobCornerJet bc_inv(BobCornerJet a) {
  double v=a.d[0];
  if (!(fabs(v)>1e-14)) ModelicaError("Singular corner coordinate mapping");
  return bc_j(1/v,-a.d[1]/(v*v),2*a.d[1]*a.d[1]/(v*v*v)-a.d[2]/(v*v));
}
static BobCornerJet bc_root(BobCornerJet a) {
  double v;
  if (!(a.d[0]>1e-14)) ModelicaError("Corner branch is unreachable or singular at a tangency");
  v=sqrt(a.d[0]);
  return bc_j(v,a.d[1]/(2*v),a.d[2]/(2*v)-a.d[1]*a.d[1]/(4*v*v*v));
}
static BobCornerVector bc_fixed(const double *a) {
  BobCornerVector v; int i;
  for(i=0;i<3;i++) v.e[i]=bc_j(a[i],0,0);
  return v;
}
static BobCornerVector bc_vadd(BobCornerVector a, BobCornerVector b) {
  BobCornerVector v; int i;
  for(i=0;i<3;i++) v.e[i]=bc_add(a.e[i],b.e[i]);
  return v;
}
static BobCornerVector bc_vscale(BobCornerVector a, BobCornerJet b) {
  BobCornerVector v; int i;
  for(i=0;i<3;i++) v.e[i]=bc_mul(a.e[i],b);
  return v;
}
static BobCornerVector bc_vsub(BobCornerVector a, BobCornerVector b) {
  return bc_vadd(a,bc_vscale(b,bc_j(-1,0,0)));
}
static BobCornerJet bc_dot(BobCornerVector a, BobCornerVector b) {
  BobCornerJet v=bc_j(0,0,0); int i;
  for(i=0;i<3;i++) v=bc_add(v,bc_mul(a.e[i],b.e[i]));
  return v;
}
static BobCornerVector bc_cross(BobCornerVector a, BobCornerVector b) {
  BobCornerVector v; int i;
  for(i=0;i<3;i++) {
    int j=(i+1)%3,k=(i+2)%3;
    v.e[i]=bc_sub(bc_mul(a.e[j],b.e[k]),bc_mul(a.e[k],b.e[j]));
  }
  return v;
}
static BobCornerVector bc_unit(BobCornerVector a) {
  return bc_vscale(a,bc_inv(bc_root(bc_dot(a,a))));
}
static double bc_length(BobCornerVector a) { return sqrt(bc_dot(a,a).d[0]); }
static double bc_sign(double x) { return x>0?1:(x<0?-1:0); }
static BobCornerVector bc_circle(BobCornerVector center,BobCornerVector e1,
    BobCornerVector e2,double radius,BobCornerVector sphere,double length,double branch,
    BobCornerJet *cosine,BobCornerJet *sine) {
  BobCornerVector d=bc_vsub(sphere,center);
  BobCornerJet a=bc_dot(d,e1), b=bc_dot(d,e2), c,den,disc;
  if (!(radius>1e-10 && fabs(branch)>0.5)) ModelicaError("Degenerate reference corner geometry");
  c=bc_scale(bc_add(bc_dot(d,d),bc_j(radius*radius-length*length,0,0)),1/(2*radius));
  den=bc_add(bc_mul(a,a),bc_mul(b,b));
  disc=bc_root(bc_sub(den,bc_mul(c,c)));
  *cosine=bc_mul(bc_add(bc_mul(a,c),bc_scale(bc_mul(b,disc),branch)),bc_inv(den));
  *sine=bc_mul(bc_sub(bc_mul(b,c),bc_scale(bc_mul(a,disc),branch)),bc_inv(den));
  return bc_vadd(center,bc_vscale(bc_vadd(bc_vscale(e1,*cosine),bc_vscale(e2,*sine)),bc_j(radius,0,0)));
}
static void bc_skew(BobCornerVector n,double k[3][3]) {
  int i,j;
  for(i=0;i<3;i++) for(j=0;j<3;j++) k[i][j]=0;
  k[0][1]=-n.e[2].d[0]; k[0][2]=n.e[1].d[0];
  k[1][0]=n.e[2].d[0]; k[1][2]=-n.e[0].d[0];
  k[2][0]=-n.e[1].d[0]; k[2][1]=n.e[0].d[0];
}
static void bc_axis_rotation(double k[3][3],BobCornerJet c,BobCornerJet s,
    BobCornerJet r[3][3]) {
  int i,j,l;
  for(i=0;i<3;i++) for(j=0;j<3;j++) {
    double kk=0; for(l=0;l<3;l++) kk+=k[i][l]*k[l][j];
    r[i][j]=bc_add(bc_j(i==j,0,0),bc_add(bc_scale(s,k[i][j]),bc_scale(bc_sub(bc_j(1,0,0),c),kk)));
  }
}
static BobCornerVector bc_rotate(BobCornerJet r[3][3],BobCornerVector a) {
  BobCornerVector v; int i,j;
  for(i=0;i<3;i++) {
    v.e[i]=bc_j(0,0,0);
    for(j=0;j<3;j++) v.e[i]=bc_add(v.e[i],bc_mul(r[i][j],a.e[j]));
  }
  return v;
}
static void bc_basis_rotation(BobCornerVector b[3],BobCornerVector b0[3],
    BobCornerJet r[3][3]) {
  int i,j,l;
  for(i=0;i<3;i++) for(j=0;j<3;j++) {
    r[i][j]=bc_j(0,0,0);
    for(l=0;l<3;l++) r[i][j]=bc_add(r[i][j],bc_scale(b[l].e[i],b0[l].e[j].d[0]));
  }
}
/* Geometry rows: lower fore/aft, upper fore/aft, lower outer, upper outer,
   tie outer, wheel center. All arrays follow Modelica's row-major C layout. */
static void BobLib_cornerJet(const double *q,const double *geometry,const double *rack,
    const double *centers,const double *tieAxis,const double *rackDisplacement,
    double *position,double *rotation,double *wheel) {
  BobCornerVector g[8],lowerPivot,upperPivot,nl,nu,movingRack,rl,ru,cc,e10,e20;
  BobCornerVector lower,upper,axis,e1,e2,center,tip,d0,t0,basis[3],basis0[3];
  BobCornerVector origins[4],offsets[4],p,w;
  BobCornerJet r[4][3][3],c,s;
  double kl[3][3],ku[3][3],radius,axial,branch;
  int i,j,k,l;
  for(i=0;i<8;i++) g[i]=bc_fixed(geometry+3*i);
  movingRack=bc_fixed(rack);
  for(i=0;i<3;i++) for(j=0;j<3;j++) movingRack.e[i].d[j]+=rackDisplacement[3*i+j];
  lowerPivot=bc_vscale(bc_vadd(g[0],g[1]),bc_j(0.5,0,0));
  upperPivot=bc_vscale(bc_vadd(g[2],g[3]),bc_j(0.5,0,0));
  nl=bc_unit(bc_vsub(g[0],g[1])); nu=bc_unit(bc_vsub(g[2],g[3]));
  bc_skew(nl,kl); bc_skew(nu,ku);
  c=bc_j(cos(q[0]),-sin(q[0])*q[1],-cos(q[0])*q[1]*q[1]-sin(q[0])*q[2]);
  s=bc_j(sin(q[0]),cos(q[0])*q[1],-sin(q[0])*q[1]*q[1]+cos(q[0])*q[2]);
  bc_axis_rotation(kl,c,s,r[0]);
  rl=bc_vsub(g[4],lowerPivot);
  lower=bc_vadd(lowerPivot,bc_rotate(r[0],rl));
  ru=bc_vsub(g[5],upperPivot);
  cc=bc_vadd(upperPivot,bc_vscale(nu,bc_dot(nu,ru)));
  radius=bc_length(bc_vsub(g[5],cc));
  e10=bc_vscale(bc_vsub(g[5],cc),bc_j(1/radius,0,0)); e20=bc_cross(nu,e10);
  branch=bc_sign(bc_dot(bc_vsub(g[4],cc),e20).d[0]);
  upper=bc_circle(cc,e10,e20,radius,lower,bc_length(bc_vsub(g[5],g[4])),branch,&c,&s);
  bc_axis_rotation(ku,c,s,r[1]);
  d0=bc_unit(bc_vsub(g[5],g[4])); t0=bc_vsub(g[6],g[4]);
  axial=bc_dot(t0,d0).d[0]; radius=bc_length(bc_vsub(t0,bc_vscale(d0,bc_j(axial,0,0))));
  axis=bc_unit(bc_vsub(upper,lower));
  e1=bc_unit(bc_vsub(t0,bc_vscale(axis,bc_dot(t0,axis)))); e2=bc_cross(axis,e1);
  center=bc_vadd(lower,bc_vscale(axis,bc_j(axial,0,0)));
  e10=bc_vscale(bc_vsub(t0,bc_vscale(d0,bc_j(axial,0,0))),bc_j(1/radius,0,0));
  e20=bc_cross(d0,e10);
  branch=bc_sign(bc_dot(bc_vsub(bc_vsub(bc_fixed(rack),g[4]),bc_vscale(d0,bc_j(axial,0,0))),e20).d[0]);
  tip=bc_circle(center,e1,e2,radius,movingRack,bc_length(bc_vsub(g[6],bc_fixed(rack))),branch,&c,&s);
  basis[0]=bc_vscale(bc_vsub(tip,center),bc_j(1/radius,0,0));
  basis[1]=bc_cross(axis,basis[0]); basis[2]=axis;
  basis0[0]=e10; basis0[1]=e20; basis0[2]=d0;
  bc_basis_rotation(basis,basis0,r[2]);
  basis[0]=bc_unit(bc_vsub(tip,movingRack));
  basis[1]=bc_unit(bc_cross(bc_fixed(tieAxis),basis[0])); basis[2]=bc_cross(basis[0],basis[1]);
  e10=bc_unit(bc_vsub(g[6],bc_fixed(rack))); e20=bc_unit(bc_cross(bc_fixed(tieAxis),e10));
  basis0[0]=e10; basis0[1]=e20; basis0[2]=bc_cross(e10,e20);
  bc_basis_rotation(basis,basis0,r[3]);
  origins[0]=lowerPivot; origins[1]=upperPivot; origins[2]=lower; origins[3]=movingRack;
  offsets[0]=bc_vsub(bc_fixed(centers),lowerPivot);
  offsets[1]=bc_vsub(bc_fixed(centers+3),upperPivot);
  offsets[2]=bc_vsub(bc_fixed(centers+6),g[4]);
  offsets[3]=bc_vsub(bc_fixed(centers+9),bc_fixed(rack));
  for(i=0;i<4;i++) {
    p=bc_vadd(origins[i],bc_rotate(r[i],offsets[i]));
    for(j=0;j<3;j++) for(k=0;k<3;k++) {
      position[(i*3+j)*3+k]=p.e[j].d[k];
      for(l=0;l<3;l++) rotation[((i*3+j)*3+l)*3+k]=r[i][j][l].d[k];
    }
  }
  w=bc_vadd(lower,bc_rotate(r[2],bc_vsub(g[7],g[4])));
  for(i=0;i<3;i++) for(j=0;j<3;j++) wheel[3*i+j]=w.e[i].d[j];
}
static void BobLib_cornerPacked(const double *q,const double *geometry,const double *rack,
    const double *centers,const double *tieAxis,const double *rackDisplacement,
    int order,double *value) {
  double position[36],rotation[108],wheel[9];
  int i,j,k;
  if(order<0 || order>2) ModelicaError("Corner derivative order must be zero, one or two");
  BobLib_cornerJet(q,geometry,rack,centers,tieAxis,rackDisplacement,position,rotation,wheel);
  for(i=0;i<4;i++) {
    for(j=0;j<3;j++) value[i*12+j]=position[(i*3+j)*3+order];
    for(j=0;j<3;j++) for(k=0;k<3;k++)
      value[i*12+3+j*3+k]=rotation[((i*3+j)*3+k)*3+order];
  }
}
/* Exact argument reuse within solver evaluations. Every geometry and mass-center
   input participates in the key. Thread-local storage keeps concurrent models
   independent, and the fixed capacity requires no allocation or cleanup. */
#if defined(__cplusplus)
#define BOB_CORNER_TLS thread_local
#elif defined(_MSC_VER)
#define BOB_CORNER_TLS __declspec(thread)
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#define BOB_CORNER_TLS _Thread_local
#elif defined(__GNUC__)
#define BOB_CORNER_TLS __thread
#else
#define BOBLIB_DISABLE_GEOMETRY_CACHE
#endif

static void BobLib_cornerPackedFields(double q,double s,double qd,double sd,
    const double *lowerFore,const double *lowerAft,const double *upperFore,const double *upperAft,
    const double *lowerOuter,const double *upperOuter,const double *tieOuter,const double *wheelCenter,
    const double *rack,const double *centers,const double *tieAxis,int order,double *value) {
  const double *points[8]={lowerFore,lowerAft,upperFore,upperAft,lowerOuter,upperOuter,tieOuter,wheelCenter};
  double key[47],qjet[3]={q,qd,0},rackJet[9]={0,0,0,s,sd,0,0,0,0};
  int i,j;
#ifndef BOBLIB_DISABLE_GEOMETRY_CACHE
  typedef struct { double key[47]; double value[48]; int valid; } BobCornerCacheEntry;
  static BOB_CORNER_TLS BobCornerCacheEntry cache[32];
  static BOB_CORNER_TLS unsigned next;
#endif
  key[0]=q; key[1]=s; key[2]=qd; key[3]=sd; key[4]=(double)order;
  for(i=0;i<8;i++) for(j=0;j<3;j++) key[5+3*i+j]=points[i][j];
  memcpy(key+29,rack,3*sizeof(double));
  memcpy(key+32,centers,12*sizeof(double));
  memcpy(key+44,tieAxis,3*sizeof(double));
#ifndef BOBLIB_DISABLE_GEOMETRY_CACHE
  for(i=0;i<32;i++) if(cache[i].valid && memcmp(cache[i].key,key,sizeof(key))==0) {
    memcpy(value,cache[i].value,48*sizeof(double));
    return;
  }
#endif
  BobLib_cornerPacked(qjet,key+5,rack,centers,tieAxis,rackJet,order,value);
#ifndef BOBLIB_DISABLE_GEOMETRY_CACHE
  memcpy(cache[next].key,key,sizeof(key));
  memcpy(cache[next].value,value,48*sizeof(double));
  cache[next].valid=1;
  next=(next+1)%32;
#endif
}

/* Scalar access avoids Modelica result-array allocation in differentiated equations. */
static double BobLib_cornerComponentFields(double q,double s,double qd,double sd,
    const double *lowerFore,const double *lowerAft,const double *upperFore,const double *upperAft,
    const double *lowerOuter,const double *upperOuter,const double *tieOuter,const double *wheelCenter,
    const double *rack,const double *centers,const double *tieAxis,int order,int body,int component) {
  double value[48];
  if(body<1 || body>4 || component<1 || component>12)
    ModelicaError("Corner component index is outside the packed pose");
  BobLib_cornerPackedFields(q,s,qd,sd,lowerFore,lowerAft,upperFore,upperAft,
      lowerOuter,upperOuter,tieOuter,wheelCenter,rack,centers,tieAxis,order,value);
  return value[(body-1)*12+component-1];
}

/* Immutable calibration owned by a Modelica ExternalObject. */
typedef struct {
  double fields[42];
  double key[5],value[48];
  int valid,lock;
} BobLibCornerContext;

static void *BobLib_cornerContextCreate(
    const double *lowerFore,const double *lowerAft,const double *upperFore,const double *upperAft,
    const double *lowerOuter,const double *upperOuter,const double *tieOuter,const double *wheelCenter,
    const double *rack,const double *centers,const double *tieAxis) {
  BobLibCornerContext *context=(BobLibCornerContext *)malloc(sizeof(BobLibCornerContext));
  double *p;
  if(!context) { ModelicaError("Unable to allocate corner geometry context"); return NULL; }
  context->valid=0; context->lock=0;
  p=context->fields;
  memcpy(p,lowerFore,3*sizeof(double)); memcpy(p+3,lowerAft,3*sizeof(double));
  memcpy(p+6,upperFore,3*sizeof(double)); memcpy(p+9,upperAft,3*sizeof(double));
  memcpy(p+12,lowerOuter,3*sizeof(double)); memcpy(p+15,upperOuter,3*sizeof(double));
  memcpy(p+18,tieOuter,3*sizeof(double)); memcpy(p+21,wheelCenter,3*sizeof(double));
  memcpy(p+24,rack,3*sizeof(double)); memcpy(p+27,centers,12*sizeof(double));
  memcpy(p+39,tieAxis,3*sizeof(double));
  return context;
}

static void BobLib_cornerContextDestroy(void *context) { free(context); }

static double BobLib_cornerContextComponent(void *context,double q,double s,double qd,double sd,
    int order,int body,int component) {
  BobLibCornerContext *object=(BobLibCornerContext *)context;
  const double *p=object->fields;
#if (defined(__GNUC__) || defined(__clang__)) && !defined(BOBLIB_DISABLE_GEOMETRY_CACHE)
  /* Calibration belongs to this immutable object, so scalar pose queries
     only need to compare the five changing inputs. Concurrent callers fall
     back to their thread-local cache instead of waiting for this cache.
     Geometry evaluation stays outside the lock, including error paths. */
  double key[5]={q,s,qd,sd,(double)order},value[48],result;
  if(body<1 || body>4 || component<1 || component>12) {
    ModelicaError("Corner component index is outside the packed pose");
    return 0;
  }
  if(__atomic_exchange_n(&object->lock,1,__ATOMIC_ACQUIRE))
    return BobLib_cornerComponentFields(q,s,qd,sd,p,p+3,p+6,p+9,p+12,p+15,p+18,p+21,
        p+24,p+27,p+39,order,body,component);
  if(object->valid && !memcmp(key,object->key,sizeof(key))) {
    result=object->value[(body-1)*12+component-1];
    __atomic_store_n(&object->lock,0,__ATOMIC_RELEASE);
    return result;
  }
  __atomic_store_n(&object->lock,0,__ATOMIC_RELEASE);
  BobLib_cornerPackedFields(q,s,qd,sd,p,p+3,p+6,p+9,p+12,p+15,p+18,p+21,
      p+24,p+27,p+39,order,value);
  result=value[(body-1)*12+component-1];
  if(__atomic_exchange_n(&object->lock,1,__ATOMIC_ACQUIRE)) return result;
  memcpy(object->key,key,sizeof(key));
  memcpy(object->value,value,sizeof(value));
  object->valid=1;
  __atomic_store_n(&object->lock,0,__ATOMIC_RELEASE);
  return result;
#else
  return BobLib_cornerComponentFields(q,s,qd,sd,p,p+3,p+6,p+9,p+12,p+15,p+18,p+21,
      p+24,p+27,p+39,order,body,component);
#endif
}

#endif
