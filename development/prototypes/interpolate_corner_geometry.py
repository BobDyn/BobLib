"""Experimental bicubic Hermite geometry derived from calibrated native closure."""
import math
from pathlib import Path

WRAPPER=r'''
static void BobLib_cornerJet(const double *q,const double *geometry,const double *rack,
    const double *centers,const double *tieAxis,const double *displacement,
    double *position,double *rotation,double *wheel) {
  if(displacement[1]!=0 || displacement[2]!=0 || displacement[7]!=0 ||
      displacement[8]!=0 || fabs(q[0])>.3 || fabs(displacement[3])>.03) {
    BobLib_cornerExactJet(q,geometry,rack,centers,tieAxis,displacement,position,rotation,wheel);return;
  }
  typedef struct {int valid,iq,is;double coefficients[51][16];} Cell;
  typedef struct {int valid;double key[44];Cell cells[64];} Table;
  static _Thread_local Table tables[8];
  static _Thread_local unsigned replacement;
  double key[44];
  memcpy(key,geometry,24*sizeof(double));memcpy(key+24,rack,3*sizeof(double));
  memcpy(key+27,centers,12*sizeof(double));memcpy(key+39,tieAxis,3*sizeof(double));
  key[42]=displacement[0];key[43]=displacement[6];
  int slot=-1;
  for(int i=0;i<8;i++) if(tables[i].valid && !memcmp(tables[i].key,key,sizeof(key))) {slot=i;break;}
  if(slot<0) {slot=(replacement++)%8;memset(&tables[slot],0,sizeof(Table));memcpy(tables[slot].key,key,sizeof(key));tables[slot].valid=1;}
  const double dq=ANGLE_STEP,ds=RACK_STEP;
  int iq=(int)floor(q[0]/dq),is=(int)floor(displacement[3]/ds);
  unsigned hash=((unsigned)iq*73856093u)^((unsigned)is*19349663u);
  Cell *cell=&tables[slot].cells[hash%64];
  if(!cell->valid || cell->iq!=iq || cell->is!=is) {
    cell->valid=0;
    /* A cell vertex may be outside a particular mechanism's reachable branch.
       In that case retain exact closure at the requested coordinate. */
    if(setjmp(bob_geometry_failure)) {
      bob_geometry_sampling=0;
      BobLib_cornerExactJet(q,geometry,rack,centers,tieAxis,displacement,position,rotation,wheel);return;
    }
    bob_geometry_sampling=1;
    double vertices[2][2][3][153];
    for(int x=0;x<2;x++) for(int y=0;y<2;y++) for(int direction=0;direction<3;direction++) {
      double seed[3]={(iq+x)*dq,direction==1?0:1,0};
      double moving[9]={displacement[0],0,0,(is+y)*ds,direction==0?0:1,0,displacement[6],0,0};
      double *out=vertices[x][y][direction];
      BobLib_cornerExactJet(seed,geometry,rack,centers,tieAxis,moving,out,out+36,out+144);
    }
    bob_geometry_sampling=0;
    static const double H[4][4]={{1,0,0,0},{0,0,1,0},{-3,3,-2,-1},{2,-2,1,1}};
    for(int component=0;component<51;component++) {
      double G[4][4],temp[4][4]={{0}};int k=3*component;
      for(int x=0;x<2;x++) for(int y=0;y<2;y++) {
        double *a=vertices[x][y][0],*b=vertices[x][y][1],*both=vertices[x][y][2];
        G[x][y]=a[k];G[x+2][y]=a[k+1]*dq;G[x][y+2]=b[k+1]*ds;
        G[x+2][y+2]=.5*(both[k+2]-a[k+2]-b[k+2])*dq*ds;
      }
      for(int i=0;i<4;i++) for(int j=0;j<4;j++) for(int k=0;k<4;k++) temp[i][j]+=H[i][k]*G[k][j];
      for(int i=0;i<4;i++) for(int j=0;j<4;j++) {
        double value=0;for(int k=0;k<4;k++) value+=temp[i][k]*H[j][k];
        cell->coefficients[component][4*i+j]=value;
      }
    }
    cell->iq=iq;cell->is=is;cell->valid=1;
  }
  double u=q[0]/dq-iq,v=displacement[3]/ds-is;
  double ud=q[1]/dq,vd=displacement[4]/ds,udd=q[2]/dq,vdd=displacement[5]/ds,result[153];
  for(int component=0;component<51;component++) {
    const double *c=cell->coefficients[component];double r[4],s[4],ss[4];
    for(int i=0;i<4;i++) {
      r[i]=((c[4*i+3]*v+c[4*i+2])*v+c[4*i+1])*v+c[4*i];
      s[i]=(3*c[4*i+3]*v+2*c[4*i+2])*v+c[4*i+1];
      ss[i]=6*c[4*i+3]*v+2*c[4*i+2];
    }
    double du=(3*r[3]*u+2*r[2])*u+r[1],duu=6*r[3]*u+2*r[2];
    double dv=((s[3]*u+s[2])*u+s[1])*u+s[0],duv=(3*s[3]*u+2*s[2])*u+s[1];
    double dvv=((ss[3]*u+ss[2])*u+ss[1])*u+ss[0];
    result[3*component]=((r[3]*u+r[2])*u+r[1])*u+r[0];
    result[3*component+1]=du*ud+dv*vd;
    result[3*component+2]=duu*ud*ud+2*duv*ud*vd+dvv*vd*vd+du*udd+dv*vdd;
  }
  memcpy(position,result,36*sizeof(double));memcpy(rotation,result+36,108*sizeof(double));
  memcpy(wheel,result+144,9*sizeof(double));
}
'''


def transform(source,angle_step=.002,rack_step=.0001):
    if not all(math.isfinite(v) and v>0 for v in [angle_step,rack_step]):
        raise ValueError('Grid intervals must be positive and finite')
    marker='static void BobLib_cornerJet('
    if source.count(marker)!=1 or 'BobLib_cornerExactJet' in source:
        raise ValueError('Expected original geometry')
    source=source.replace(marker,'static void BobLib_cornerExactJet(',1)
    source=source.replace('ModelicaError(', 'bob_geometry_error(')
    prefix='''
#include <setjmp.h>
static _Thread_local jmp_buf bob_geometry_failure;
static _Thread_local int bob_geometry_sampling;
static void bob_geometry_error(const char *text) {
  if(bob_geometry_sampling) longjmp(bob_geometry_failure,1);
  ModelicaError(text);
}
'''
    marker='typedef struct'
    start=source.index(marker)
    source=source[:start]+prefix+source[start:]
    marker='static void BobLib_cornerPacked('
    if source.count(marker)!=1:
        raise ValueError('Missing packed entry point')
    wrapper=WRAPPER.replace('ANGLE_STEP',repr(angle_step)).replace('RACK_STEP',repr(rack_step))
    return source.replace(marker,wrapper+'\n'+marker,1)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('header',type=Path)
    parser.add_argument('--angle-step',type=float,default=.002)
    parser.add_argument('--rack-step',type=float,default=.0001)
    args=parser.parse_args()
    args.header.write_text(transform(args.header.read_text(),args.angle_step,args.rack_step))
