"""Reuse position-dependent inertia and projection maps during local solves.

Experimental source transformation. Every physical input to the cached terms
is compared bitwise. Velocity biases and applied loads are evaluated each call.
"""
import argparse
from pathlib import Path


def transform(source):
    marker = 'static void BobLib_assembleMovingBodies('
    if source.count(marker) != 1:
        raise ValueError('Unsupported or already patched moving-body implementation')
    source = source.replace(marker, 'static void BobLib_assembleMovingBodies_uncached(', 1)
    wrapper = r'''
/* Exact dependency reuse. Keys include calibration, geometry and both velocity
   maps. No approximation of changing positions, velocities or reaction loads. */
static void BobLib_assembleMovingBodies(
    int bodies, int local, const double *mass, const double *bodyInertia,
    const double *rotation, const double *offset, const double *linear,
    const double *angular, const double *omega, const double *linearBias,
    const double *angularBias, const double *force, const double *moment,
    double *matrix, double *bias) {
#if defined(__GNUC__) && !defined(BOBLIB_DISABLE_PROJECTION_CACHE)
  if(bodies>0 && bodies<=32 && local>=0 && local<=12) {
    typedef struct {
      int valid,bodies,local;
      double key[32*(22+6*12)],matrix[18*18];
      double inertia[32*9],vmap[32*18*3],wmap[32*18*3];
    } Entry;
    static __thread Entry entries[2];
    static __thread unsigned next;
    const int speeds=6+local;
    const double *parts[]={mass,bodyInertia,rotation,offset,linear,angular};
    const int sizes[]={bodies,9*bodies,9*bodies,3*bodies,3*local*bodies,3*local*bodies};
    int slot=-1;
    for(int s=0;s<2;s++) {
      if(!entries[s].valid || entries[s].bodies!=bodies || entries[s].local!=local) continue;
      int same=1,at=0;
      for(int p=0;p<6;p++) {
        if(memcmp(entries[s].key+at,parts[p],sizes[p]*sizeof(double))) {same=0;break;}
        at+=sizes[p];
      }
      if(same) {slot=s;break;}
    }
    if(slot<0) {
      slot=(next++)%2;
      Entry *e=entries+slot;e->valid=0;e->bodies=bodies;e->local=local;
      int at=0;
      for(int p=0;p<6;p++) {memcpy(e->key+at,parts[p],sizes[p]*sizeof(double));at+=sizes[p];}
      memset(e->matrix,0,speeds*speeds*sizeof(double));
      for(int b=0;b<bodies;b++) {
        double temp[9]={0},*I=e->inertia+9*b;
        const double *R=rotation+9*b,*Ib=bodyInertia+9*b;
        memset(I,0,9*sizeof(double));
        for(int j=0;j<3;j++) for(int k=0;k<3;k++) for(int h=0;h<3;h++)
          temp[3*j+k]+=R[3*j+h]*Ib[3*h+k];
        for(int j=0;j<3;j++) for(int k=0;k<3;k++) for(int h=0;h<3;h++)
          I[3*j+k]+=temp[3*j+h]*R[3*k+h];
        for(int j=0;j<speeds;j++) bm_column(local,j,offset+3*b,linear+3*local*b,
            angular+3*local*b,e->vmap+3*(b*speeds+j),e->wmap+3*(b*speeds+j));
        int active[18],count=0;
        for(int j=0;j<speeds;j++) {
          const double *v=e->vmap+3*(b*speeds+j),*w=e->wmap+3*(b*speeds+j);
          if(v[0]!=0 || v[1]!=0 || v[2]!=0 || w[0]!=0 || w[1]!=0 || w[2]!=0)
            active[count++]=j;
        }
        for(int aj=0;aj<count;aj++) {
          int j=active[aj];
          const double *vj=e->vmap+3*(b*speeds+j),*wj=e->wmap+3*(b*speeds+j);
          double Iw[3]={0};
          for(int h=0;h<3;h++) for(int k=0;k<3;k++) Iw[h]+=I[3*h+k]*wj[k];
          for(int ak=0;ak<count;ak++) {
            int k=active[ak];
            const double *vk=e->vmap+3*(b*speeds+k),*wk=e->wmap+3*(b*speeds+k);
            for(int h=0;h<3;h++)
              e->matrix[k*speeds+j]+=mass[b]*vk[h]*vj[h]+wk[h]*Iw[h];
          }
        }
      }
      e->valid=1;
    }
    Entry *e=entries+slot;
    memcpy(matrix,e->matrix,speeds*speeds*sizeof(double));
    memset(bias,0,speeds*sizeof(double));
    for(int b=0;b<bodies;b++) {
      const double *I=e->inertia+9*b,*w=omega+3*b;
      double momentum[3]={0},torque[3]={0},load[3],gyro[3];
      for(int j=0;j<3;j++) {
        load[j]=mass[b]*linearBias[3*b+j]-force[3*b+j];
        for(int k=0;k<3;k++) {
          momentum[j]+=I[3*j+k]*w[k];
          torque[j]+=I[3*j+k]*angularBias[3*b+k];
        }
      }
      bm_cross(w,momentum,gyro);
      for(int j=0;j<3;j++) torque[j]+=gyro[j]-moment[3*b+j];
      for(int j=0;j<speeds;j++) {
        const double *v=e->vmap+3*(b*speeds+j),*a=e->wmap+3*(b*speeds+j);
        if(v[0]!=0 || v[1]!=0 || v[2]!=0 || a[0]!=0 || a[1]!=0 || a[2]!=0)
          for(int h=0;h<3;h++) bias[j]+=v[h]*load[h]+a[h]*torque[h];
      }
    }
    return;
  }
#endif
  BobLib_assembleMovingBodies_uncached(bodies,local,mass,bodyInertia,rotation,offset,
      linear,angular,omega,linearBias,angularBias,force,moment,matrix,bias);
}
'''
    marker = '/* Directional derivative of the complete assembly.'
    if source.count(marker) != 1:
        raise ValueError('Unsupported derivative boundary')
    return '#include <string.h>\n'+source.replace(marker, wrapper+'\n'+marker)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('header', type=Path)
    args = parser.parse_args()
    args.header.write_text(transform(args.header.read_text()))
