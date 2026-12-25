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
/* One corner at one (q, s): value, d/dq, d/ds, d2/dq2, d2/dqds and d2/ds2.
   Every velocity, bias and Jacobian column is a linear combination of these
   six numbers, so one evaluation serves all of them. */
typedef struct { double d[6]; } BobPartial;
typedef struct { BobPartial e[3]; } BobPartialVector;
typedef struct {
  double position[4][3][6],rotation[4][3][3][6],wheel[3][6];
} BobCornerPartials;

static BobPartial bp_lift(BobCornerJet a) {
  BobPartial v={{a.d[0],a.d[1],0,a.d[2],0,0}}; return v;
}
static BobPartialVector bp_liftVector(BobCornerVector a) {
  BobPartialVector v; int i;
  for(i=0;i<3;i++) v.e[i]=bp_lift(a.e[i]);
  return v;
}
static BobPartial bp_combine(BobPartial a,double x,BobPartial b,double y) {
  BobPartial v; int i;
  for(i=0;i<6;i++) v.d[i]=x*a.d[i]+y*b.d[i];
  return v;
}
static BobPartial bp_mul(BobPartial a,BobPartial b) {
  BobPartial v={{a.d[0]*b.d[0],
    a.d[1]*b.d[0]+a.d[0]*b.d[1],
    a.d[2]*b.d[0]+a.d[0]*b.d[2],
    a.d[3]*b.d[0]+2*a.d[1]*b.d[1]+a.d[0]*b.d[3],
    a.d[4]*b.d[0]+a.d[1]*b.d[2]+a.d[2]*b.d[1]+a.d[0]*b.d[4],
    a.d[5]*b.d[0]+2*a.d[2]*b.d[2]+a.d[0]*b.d[5]}};
  return v;
}
/* f(a), from the scalar derivatives f, f' and f'' at a. */
static BobPartial bp_chain(BobPartial a,double f,double df,double ddf) {
  BobPartial v={{f,df*a.d[1],df*a.d[2],
    df*a.d[3]+ddf*a.d[1]*a.d[1],df*a.d[4]+ddf*a.d[1]*a.d[2],
    df*a.d[5]+ddf*a.d[2]*a.d[2]}};
  return v;
}
static BobPartial bp_inv(BobPartial a) {
  double v=a.d[0];
  if (!(fabs(v)>1e-14)) ModelicaError("Singular corner coordinate mapping");
  return bp_chain(a,1/v,-1/(v*v),2/(v*v*v));
}
static BobPartial bp_root(BobPartial a) {
  double v;
  if (!(a.d[0]>1e-14)) ModelicaError("Corner branch is unreachable or singular at a tangency");
  v=sqrt(a.d[0]);
  return bp_chain(a,v,0.5/v,-0.25/(v*v*v));
}
static BobPartialVector bp_vcombine(BobPartialVector a,double x,BobPartialVector b,double y) {
  BobPartialVector v; int i;
  for(i=0;i<3;i++) v.e[i]=bp_combine(a.e[i],x,b.e[i],y);
  return v;
}
static BobPartialVector bp_vscale(BobPartialVector a,BobPartial b) {
  BobPartialVector v; int i;
  for(i=0;i<3;i++) v.e[i]=bp_mul(a.e[i],b);
  return v;
}
static BobPartial bp_dot(BobPartialVector a,BobPartialVector b) {
  return bp_combine(bp_combine(bp_mul(a.e[0],b.e[0]),1,bp_mul(a.e[1],b.e[1]),1),1,
    bp_mul(a.e[2],b.e[2]),1);
}
static BobPartialVector bp_cross(BobPartialVector a,BobPartialVector b) {
  BobPartialVector v; int i;
  for(i=0;i<3;i++) {
    int j=(i+1)%3,k=(i+2)%3;
    v.e[i]=bp_combine(bp_mul(a.e[j],b.e[k]),1,bp_mul(a.e[k],b.e[j]),-1);
  }
  return v;
}
/* Fixed vector crossed with a varying one. */
static BobPartialVector bp_crossFixed(const double *a,BobPartialVector b) {
  BobPartialVector v; int i;
  for(i=0;i<3;i++) {
    int j=(i+1)%3,k=(i+2)%3;
    v.e[i]=bp_combine(b.e[k],a[j],b.e[j],-a[k]);
  }
  return v;
}
static BobPartialVector bp_unit(BobPartialVector a) {
  return bp_vscale(a,bp_inv(bp_root(bp_dot(a,a))));
}
static void bp_basisRotation(BobPartialVector b[3],const double b0[3][3],double r[3][3][6]) {
  int i,j,k;
  for(i=0;i<3;i++) for(j=0;j<3;j++) for(k=0;k<6;k++)
    r[i][j][k]=b[0].e[i].d[k]*b0[0][j]+b[1].e[i].d[k]*b0[1][j]+b[2].e[i].d[k]*b0[2][j];
}

/* Everything in the closure that depends on the reference geometry alone. */
typedef struct {
  double key[42];
  double lowerPivot[3],upperPivot[3],lower[3],rack[3],tieAxis[3];
  double lowerAxis[3],upperAxis[3],lowerArm[3];
  double circle[3],circle1[3],circle2[3],upperRadius,uprightLength,upperBranch;
  double tie[3],tieAxial,tieRadius,tieLength,tieBranch;
  double uprightBasis[3][3],tieBasis[3][3],offsets[4][3],wheel[3];
} BobCornerConstants;

static double bd_dot(const double *a,const double *b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
static void bd_sub(const double *a,const double *b,double *v) {
  int i; for(i=0;i<3;i++) v[i]=a[i]-b[i];
}
static void bd_cross(const double *a,const double *b,double *v) {
  v[0]=a[1]*b[2]-a[2]*b[1]; v[1]=a[2]*b[0]-a[0]*b[2]; v[2]=a[0]*b[1]-a[1]*b[0];
}
static double bd_unit(double *a) {
  double n=sqrt(bd_dot(a,a)); int i;
  if (!(n>1e-14)) ModelicaError("Degenerate reference corner geometry");
  for(i=0;i<3;i++) a[i]/=n;
  return n;
}
/* key: eight geometry rows, the rack pickup, four mass centers, the tie axis. */
static void BobLib_cornerConstants(const double *key,BobCornerConstants *g) {
  const double *fixed=key+24,*centers=key+27,*tieAxis=key+39;
  const double *origins[4]; double v[3],n; int i;
  memcpy(g->key,key,42*sizeof(double));
  memcpy(g->rack,fixed,3*sizeof(double)); memcpy(g->tieAxis,tieAxis,3*sizeof(double));
  memcpy(g->lower,key+12,3*sizeof(double));
  for(i=0;i<3;i++) {
    g->lowerPivot[i]=(key[i]+key[3+i])*0.5; g->upperPivot[i]=(key[6+i]+key[9+i])*0.5;
  }
  bd_sub(key,key+3,g->lowerAxis); bd_unit(g->lowerAxis);
  bd_sub(key+6,key+9,g->upperAxis); bd_unit(g->upperAxis);
  bd_sub(g->lower,g->lowerPivot,g->lowerArm);
  /* Upper ball joint: a circle about the upper pivot axis. */
  bd_sub(key+15,g->upperPivot,v); n=bd_dot(g->upperAxis,v);
  for(i=0;i<3;i++) g->circle[i]=g->upperPivot[i]+n*g->upperAxis[i];
  bd_sub(key+15,g->circle,g->circle1); g->upperRadius=bd_unit(g->circle1);
  bd_cross(g->upperAxis,g->circle1,g->circle2);
  bd_sub(g->lower,g->circle,v); g->upperBranch=bc_sign(bd_dot(v,g->circle2));
  /* Tie-rod outer joint: a circle about the kingpin. */
  bd_sub(key+15,g->lower,g->uprightBasis[2]); g->uprightLength=bd_unit(g->uprightBasis[2]);
  bd_sub(key+18,g->lower,g->tie); g->tieAxial=bd_dot(g->tie,g->uprightBasis[2]);
  for(i=0;i<3;i++) g->uprightBasis[0][i]=g->tie[i]-g->tieAxial*g->uprightBasis[2][i];
  g->tieRadius=bd_unit(g->uprightBasis[0]);
  bd_cross(g->uprightBasis[2],g->uprightBasis[0],g->uprightBasis[1]);
  for(i=0;i<3;i++) v[i]=fixed[i]-g->lower[i]-g->tieAxial*g->uprightBasis[2][i];
  g->tieBranch=bc_sign(bd_dot(v,g->uprightBasis[1]));
  bd_sub(key+18,fixed,g->tieBasis[0]); g->tieLength=bd_unit(g->tieBasis[0]);
  bd_cross(tieAxis,g->tieBasis[0],g->tieBasis[1]); bd_unit(g->tieBasis[1]);
  bd_cross(g->tieBasis[0],g->tieBasis[1],g->tieBasis[2]);
  if (!(g->upperRadius>1e-10 && g->tieRadius>1e-10
      && fabs(g->upperBranch)>0.5 && fabs(g->tieBranch)>0.5))
    ModelicaError("Degenerate reference corner geometry");
  origins[0]=g->lowerPivot; origins[1]=g->upperPivot; origins[2]=g->lower; origins[3]=g->rack;
  for(i=0;i<4;i++) bd_sub(centers+3*i,origins[i],g->offsets[i]);
  bd_sub(key+21,g->lower,g->wheel);
}

static void bp_store(const double r[3][3][6],const double *offset,const BobPartial *origin,
    double p[3][6]) {
  int i,k;
  for(i=0;i<3;i++) for(k=0;k<6;k++)
    p[i][k]=origin[i].d[k]+r[i][0][k]*offset[0]+r[i][1][k]*offset[1]+r[i][2][k]*offset[2];
}
/* The arms and kingpin depend on q alone and use the one-variable jets. Only the
   tie-rod closure and the poses behind it depend on the rack as well. */
static void BobLib_cornerPartials(const BobCornerConstants *g,double q,double s,
    BobCornerPartials *out) {
  BobCornerVector lower,upper,axis,e1,center;
  BobPartialVector rack,E1,E2,C,A,L,d,basis[3],tip;
  BobPartial a,b,c,den,disc,cosine,sine,fixed[3];
  BobCornerJet ct=bc_j(cos(q),-sin(q),-cos(q)),st=bc_j(sin(q),cos(q),-sin(q)),cu,su;
  double k[3][3]; BobCornerJet r[2][3][3]; int i,j,l,m;
  bc_skew(bc_fixed(g->lowerAxis),k); bc_axis_rotation(k,ct,st,r[0]);
  lower=bc_vadd(bc_fixed(g->lowerPivot),bc_rotate(r[0],bc_fixed(g->lowerArm)));
  upper=bc_circle(bc_fixed(g->circle),bc_fixed(g->circle1),bc_fixed(g->circle2),
    g->upperRadius,lower,g->uprightLength,g->upperBranch,&cu,&su);
  bc_skew(bc_fixed(g->upperAxis),k); bc_axis_rotation(k,cu,su,r[1]);
  axis=bc_unit(bc_vsub(upper,lower));
  e1=bc_unit(bc_vsub(bc_fixed(g->tie),bc_vscale(axis,bc_dot(bc_fixed(g->tie),axis))));
  center=bc_vadd(lower,bc_vscale(axis,bc_j(g->tieAxial,0,0)));
  for(m=0;m<2;m++) {
    for(i=0;i<3;i++) for(j=0;j<3;j++) {
      BobPartial v=bp_lift(r[m][i][j]);
      for(l=0;l<6;l++) out->rotation[m][i][j][l]=v.d[l];
    }
    for(i=0;i<3;i++) fixed[i]=bp_lift(bc_j(m?g->upperPivot[i]:g->lowerPivot[i],0,0));
    bp_store(out->rotation[m],g->offsets[m],fixed,out->position[m]);
  }
  E1=bp_liftVector(e1); E2=bp_liftVector(bc_cross(axis,e1));
  A=bp_liftVector(axis); C=bp_liftVector(center); L=bp_liftVector(lower);
  rack=bp_liftVector(bc_fixed(g->rack));
  rack.e[1].d[0]+=s; rack.e[1].d[2]=1;
  d=bp_vcombine(rack,1,C,-1);
  a=bp_dot(d,E1); b=bp_dot(d,E2);
  c=bp_dot(d,d); c.d[0]+=g->tieRadius*g->tieRadius-g->tieLength*g->tieLength;
  c=bp_combine(c,0.5/g->tieRadius,c,0);
  den=bp_combine(bp_mul(a,a),1,bp_mul(b,b),1);
  disc=bp_root(bp_combine(den,1,bp_mul(c,c),-1));
  den=bp_inv(den);
  cosine=bp_mul(bp_combine(bp_mul(a,c),1,bp_mul(b,disc),g->tieBranch),den);
  sine=bp_mul(bp_combine(bp_mul(b,c),1,bp_mul(a,disc),-g->tieBranch),den);
  basis[0]=bp_vcombine(bp_vscale(E1,cosine),1,bp_vscale(E2,sine),1);
  basis[1]=bp_cross(A,basis[0]); basis[2]=A;
  bp_basisRotation(basis,g->uprightBasis,out->rotation[2]);
  bp_store(out->rotation[2],g->offsets[2],L.e,out->position[2]);
  bp_store(out->rotation[2],g->wheel,L.e,out->wheel);
  tip=bp_vcombine(C,1,basis[0],g->tieRadius);
  basis[0]=bp_unit(bp_vcombine(tip,1,rack,-1));
  basis[1]=bp_unit(bp_crossFixed(g->tieAxis,basis[0]));
  basis[2]=bp_cross(basis[0],basis[1]);
  bp_basisRotation(basis,g->tieBasis,out->rotation[3]);
  bp_store(out->rotation[3],g->offsets[3],rack.e,out->position[3]);
}

/* Time derivative of the given order along (qd, sd), without accelerations. */
static double bp_time(const double *v,double qd,double sd,int order) {
  if(order==0) return v[0];
  if(order==1) return v[1]*qd+v[2]*sd;
  return (v[3]*qd+2*v[4]*sd)*qd+v[5]*sd*sd;
}

/* Exact reuse within a thread. Each slot belongs to one complete calibration and
   keeps the three poses it used last: the base state and a central difference to
   either side of it. Rates are not part of a pose, so they never
   cause a new evaluation. Fixed storage needs no allocation or cleanup. */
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

#ifndef BOBLIB_DISABLE_GEOMETRY_CACHE
#define BOB_CORNER_POSES 3
typedef struct { double q,s; int valid; unsigned used; BobCornerPartials partials; } BobCornerPose;
typedef struct { BobCornerConstants constants; BobCornerPose pose[BOB_CORNER_POSES]; int valid; unsigned clock; } BobCornerSlot;
#endif
/* The result stays valid until the next lookup on this thread. */
static const BobCornerPartials *BobLib_cornerLookup(const double *key,double q,double s,
    BobCornerPartials *scratch) {
#ifndef BOBLIB_DISABLE_GEOMETRY_CACHE
  static BOB_CORNER_TLS BobCornerSlot slots[8];
  static BOB_CORNER_TLS unsigned next;
  BobCornerSlot *slot=NULL; BobCornerPose *pose; int i;
  (void)scratch;
  for(i=0;i<8;i++) if(slots[i].valid && !memcmp(slots[i].constants.key,key,42*sizeof(double))) {
    slot=&slots[i]; break;
  }
  if(!slot) {
    slot=&slots[next];
    slot->valid=0;
    for(i=0;i<BOB_CORNER_POSES;i++) slot->pose[i].valid=0;
    BobLib_cornerConstants(key,&slot->constants);
    slot->valid=1; next=(next+1)%8;
  }
  pose=&slot->pose[0];
  for(i=0;i<BOB_CORNER_POSES;i++) {
    BobCornerPose *candidate=&slot->pose[i];
    if(candidate->valid && candidate->q==q && candidate->s==s) {
      candidate->used=++slot->clock;
      return &candidate->partials;
    }
    if(!candidate->valid || (pose->valid && candidate->used<pose->used)) pose=candidate;
  }
  pose->valid=0;
  BobLib_cornerPartials(&slot->constants,q,s,&pose->partials);
  pose->q=q; pose->s=s; pose->used=++slot->clock; pose->valid=1;
  return &pose->partials;
#else
  BobCornerConstants constants;
  BobLib_cornerConstants(key,&constants);
  BobLib_cornerPartials(&constants,q,s,scratch);
  return scratch;
#endif
}

static double bp_component(const BobCornerPartials *p,double qd,double sd,int order,
    int body,int component) {
  if(order<0 || order>2) { ModelicaError("Corner derivative order must be zero, one or two"); return 0; }
  if(body<1 || body>4 || component<1 || component>12) {
    ModelicaError("Corner component index is outside the packed pose"); return 0;
  }
  return bp_time(component<4 ? p->position[body-1][component-1]
    : p->rotation[body-1][(component-4)/3][(component-4)%3],qd,sd,order);
}
static void BobLib_cornerKey(
    const double *lowerFore,const double *lowerAft,const double *upperFore,const double *upperAft,
    const double *lowerOuter,const double *upperOuter,const double *tieOuter,const double *wheelCenter,
    const double *rack,const double *centers,const double *tieAxis,double *key) {
  const double *points[9]={lowerFore,lowerAft,upperFore,upperAft,lowerOuter,upperOuter,
    tieOuter,wheelCenter,rack};
  int i;
  for(i=0;i<9;i++) memcpy(key+3*i,points[i],3*sizeof(double));
  memcpy(key+27,centers,12*sizeof(double)); memcpy(key+39,tieAxis,3*sizeof(double));
}
static void BobLib_cornerPackedFields(double q,double s,double qd,double sd,
    const double *lowerFore,const double *lowerAft,const double *upperFore,const double *upperAft,
    const double *lowerOuter,const double *upperOuter,const double *tieOuter,const double *wheelCenter,
    const double *rack,const double *centers,const double *tieAxis,int order,double *value) {
  double key[42]; BobCornerPartials scratch; const BobCornerPartials *p; int i;
  BobLib_cornerKey(lowerFore,lowerAft,upperFore,upperAft,lowerOuter,upperOuter,tieOuter,
    wheelCenter,rack,centers,tieAxis,key);
  p=BobLib_cornerLookup(key,q,s,&scratch);
  for(i=0;i<48;i++) value[i]=bp_component(p,qd,sd,order,i/12+1,i%12+1);
}
/* Immutable calibration owned by a Modelica ExternalObject. */
static void *BobLib_cornerContextCreate(
    const double *lowerFore,const double *lowerAft,const double *upperFore,const double *upperAft,
    const double *lowerOuter,const double *upperOuter,const double *tieOuter,const double *wheelCenter,
    const double *rack,const double *centers,const double *tieAxis) {
  double *key=(double *)malloc(42*sizeof(double));
  if(!key) { ModelicaError("Unable to allocate corner geometry context"); return NULL; }
  BobLib_cornerKey(lowerFore,lowerAft,upperFore,upperAft,lowerOuter,upperOuter,tieOuter,
    wheelCenter,rack,centers,tieAxis,key);
  return key;
}
static void BobLib_cornerContextDestroy(void *context) { free(context); }
/* Scalar access avoids Modelica result-array allocation in differentiated equations. */
static double BobLib_cornerContextComponent(void *context,double q,double s,double qd,double sd,
    int order,int body,int component) {
  BobCornerPartials scratch;
  return bp_component(BobLib_cornerLookup((const double *)context,q,s,&scratch),
    qd,sd,order,body,component);
}

#endif
