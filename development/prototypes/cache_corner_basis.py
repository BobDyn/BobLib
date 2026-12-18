"""Reuse exact corner derivative bases across velocity and Jacobian queries."""
import argparse
from pathlib import Path


def transform(source):
    marker = 'static void BobLib_cornerJet('
    if source.count(marker) != 1:
        raise ValueError('Unsupported or already patched corner implementation')
    source = source.replace(marker, 'static void BobLib_cornerDirectionalJet(', 1)
    wrapper = r'''
/* A corner has two coordinates, lower-arm angle and lateral rack motion.
   Three directional evaluations recover their complete second derivative.
   Calibration and position form the key. Velocity and acceleration are
   contracted afterward, without interpolating or freezing geometry. */
static void BobLib_cornerJet(const double *q,const double *geometry,const double *rack,
    const double *centers,const double *tieAxis,const double *displacement,
    double *position,double *rotation,double *wheel) {
#if defined(__GNUC__) && !defined(BOBLIB_DISABLE_GEOMETRY_CACHE)
  if(displacement[1]==0 && displacement[2]==0 &&
      displacement[7]==0 && displacement[8]==0) {
    typedef struct {int valid,complete;double key[46],basis[3][153];} BasisEntry;
    static __thread BasisEntry entries[16];
    static __thread unsigned next;
    double key[46];int slot=-1;
    memcpy(key,geometry,24*sizeof(double));memcpy(key+24,rack,3*sizeof(double));
    memcpy(key+27,centers,12*sizeof(double));memcpy(key+39,tieAxis,3*sizeof(double));
    key[42]=q[0];
    for(int i=0;i<3;i++) key[43+i]=displacement[3*i];
    for(int i=0;i<16;i++) if(entries[i].valid && !memcmp(key,entries[i].key,sizeof(key))) {slot=i;break;}
    if(slot<0) {
      slot=(next++)%16;entries[slot].valid=0;
      entries[slot].complete=0;
      for(int direction=0;direction<1;direction++) {
        double seed[3]={q[0],direction==1?0:1,0};
        double moving[9]={displacement[0],0,0,displacement[3],direction==0?0:1,0,displacement[6],0,0};
        double *out=entries[slot].basis[direction];
        BobLib_cornerDirectionalJet(seed,geometry,rack,centers,tieAxis,moving,out,out+36,out+144);
      }
      memcpy(entries[slot].key,key,sizeof(key));entries[slot].valid=1;
    }
    int full=displacement[4]!=0 || displacement[5]!=0;
    if(full && !entries[slot].complete) {
      for(int direction=1;direction<3;direction++) {
        double seed[3]={q[0],direction==1?0:1,0};
        double moving[9]={displacement[0],0,0,displacement[3],1,0,displacement[6],0,0};
        double *out=entries[slot].basis[direction];
        BobLib_cornerDirectionalJet(seed,geometry,rack,centers,tieAxis,moving,out,out+36,out+144);
      }
      entries[slot].complete=1;
    }
    const double *a=entries[slot].basis[0],*b=entries[slot].basis[1],*both=entries[slot].basis[2];
    double result[153],v=q[1],w=displacement[4];
    for(int i=0;i<153;i+=3) {
      result[i]=a[i];
      if(!full) {
        result[i+1]=a[i+1]*v;
        result[i+2]=a[i+2]*v*v+a[i+1]*q[2];
        continue;
      }
      result[i+1]=a[i+1]*v+b[i+1]*w;
      result[i+2]=a[i+2]*v*v+(both[i+2]-a[i+2]-b[i+2])*v*w+b[i+2]*w*w
          +a[i+1]*q[2]+b[i+1]*displacement[5];
    }
    memcpy(position,result,36*sizeof(double));memcpy(rotation,result+36,108*sizeof(double));
    memcpy(wheel,result+144,9*sizeof(double));return;
  }
#endif
  BobLib_cornerDirectionalJet(q,geometry,rack,centers,tieAxis,displacement,position,rotation,wheel);
}
'''
    marker = 'static void BobLib_cornerPacked('
    if source.count(marker) != 1:
        raise ValueError('Unsupported packed corner entry point')
    return source.replace(marker, wrapper+'\n'+marker, 1)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('header', type=Path)
    args = parser.parse_args()
    args.header.write_text(transform(args.header.read_text()))
