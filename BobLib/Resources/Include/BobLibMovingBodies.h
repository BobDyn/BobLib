#ifndef BOBLIB_MOVING_BODIES_H
#define BOBLIB_MOVING_BODIES_H

/* Spatial projection in one common orthonormal basis. All C arrays use
   Modelica's row-major external-C layout. No persistent state or allocation. */
static void bm_cross(const double *a, const double *b, double *out) {
  out[0]=a[1]*b[2]-a[2]*b[1];
  out[1]=a[2]*b[0]-a[0]*b[2];
  out[2]=a[0]*b[1]-a[1]*b[0];
}

static void bm_column(int local, int column, const double *r,
                      const double *linear, const double *angular,
                      double *v, double *w) {
  for (int k=0;k<3;k++) { v[k]=0; w[k]=0; }
  if (column<3) v[column]=1;
  else if (column<6) {
    w[column-3]=1;
    bm_cross(w,r,v);
  } else {
    for (int k=0;k<3;k++) {
      v[k]=linear[k*local+column-6];
      w[k]=angular[k*local+column-6];
    }
  }
}

static void BobLib_assembleMovingBodies(
    int bodies, int local, const double *mass, const double *bodyInertia,
    const double *rotation, const double *offset, const double *linear,
    const double *angular, const double *omega, const double *linearBias,
    const double *angularBias, const double *force, const double *moment,
    double *matrix, double *bias) {
  const int speeds=6+local;
  for (int j=0;j<speeds;j++) {
    bias[j]=0;
    for (int k=0;k<speeds;k++) matrix[j*speeds+k]=0;
  }
  for (int b=0;b<bodies;b++) {
    double inertia[9]={0}, temp[9]={0};
    const double *R=rotation+9*b, *I=bodyInertia+9*b;
    const double *r=offset+3*b, *Jv=linear+3*local*b, *Jw=angular+3*local*b;
    const double *w=omega+3*b;
    double momentum[3]={0}, torque[3]={0}, load[3], gyro[3];
    for (int j=0;j<3;j++) for (int k=0;k<3;k++)
      for (int h=0;h<3;h++) temp[3*j+k]+=R[3*j+h]*I[3*h+k];
    for (int j=0;j<3;j++) for (int k=0;k<3;k++)
      for (int h=0;h<3;h++) inertia[3*j+k]+=temp[3*j+h]*R[3*k+h];
    for (int j=0;j<3;j++) {
      load[j]=mass[b]*linearBias[3*b+j]-force[3*b+j];
      for (int k=0;k<3;k++) {
        momentum[j]+=inertia[3*j+k]*w[k];
        torque[j]+=inertia[3*j+k]*angularBias[3*b+k];
      }
    }
    bm_cross(w,momentum,gyro);
    for (int j=0;j<3;j++) torque[j]+=gyro[j]-moment[3*b+j];
    /* A body only responds to a subset of local coordinates. Prepare each
       velocity column once and omit exactly zero columns from projection. */
    double vmap[3*speeds],wmap[3*speeds];
    int active[speeds],count=0;
    for (int j=0;j<speeds;j++) {
      double *v=vmap+3*j,*a=wmap+3*j;
      bm_column(local,j,r,Jv,Jw,v,a);
      if (v[0]!=0 || v[1]!=0 || v[2]!=0 || a[0]!=0 || a[1]!=0 || a[2]!=0)
        active[count++]=j;
    }
    for (int aj=0;aj<count;aj++) {
      int j=active[aj];
      const double *vj=vmap+3*j,*wj=wmap+3*j;
      double Iw[3]={0};
      for (int h=0;h<3;h++) {
        bias[j]+=vj[h]*load[h]+wj[h]*torque[h];
        for (int k=0;k<3;k++) Iw[h]+=inertia[3*h+k]*wj[k];
      }
      for (int ak=0;ak<count;ak++) {
        int k=active[ak];
        const double *vk=vmap+3*k,*wk=wmap+3*k;
        for (int h=0;h<3;h++)
          matrix[k*speeds+j]+=mass[b]*vk[h]*vj[h]+wk[h]*Iw[h];
      }
    }
  }
}
/* Directional derivative of the complete assembly. Derivatives include mass
   properties, moving bases, velocity maps and applied loads. */
static inline void BobLib_assembleMovingBodies_der(
    int bodies, int local, const double *mass, const double *bodyInertia,
    const double *rotation, const double *offset, const double *linear,
    const double *angular, const double *omega, const double *linearBias,
    const double *angularBias, const double *force, const double *moment,
    const double *dmass, const double *dbodyInertia, const double *drotation,
    const double *doffset, const double *dlinear, const double *dangular,
    const double *domega, const double *dlinearBias, const double *dangularBias,
    const double *dforce, const double *dmoment, double *matrix, double *bias) {
  const int speeds=6+local;
  for (int j=0;j<speeds;j++) {
    bias[j]=0;
    for (int k=0;k<speeds;k++) matrix[j*speeds+k]=0;
  }
  for (int b=0;b<bodies;b++) {
    double inertia[9]={0}, dinertia[9]={0};
    const double *R=rotation+9*b, *I=bodyInertia+9*b;
    const double *dR=drotation+9*b, *dI=dbodyInertia+9*b;
    double momentum[3]={0}, dmomentum[3]={0}, load[3], dload[3];
    double torque[3]={0}, dtorque[3]={0}, gyro[3], dgyro1[3], dgyro2[3];
    for (int j=0;j<3;j++) for (int k=0;k<3;k++)
      for (int h=0;h<3;h++) for (int g=0;g<3;g++) {
        inertia[3*j+k]+=R[3*j+h]*I[3*h+g]*R[3*k+g];
        dinertia[3*j+k]+=dR[3*j+h]*I[3*h+g]*R[3*k+g]
          +R[3*j+h]*dI[3*h+g]*R[3*k+g]
          +R[3*j+h]*I[3*h+g]*dR[3*k+g];
      }
    for (int j=0;j<3;j++) {
      load[j]=mass[b]*linearBias[3*b+j]-force[3*b+j];
      dload[j]=dmass[b]*linearBias[3*b+j]+mass[b]*dlinearBias[3*b+j]-dforce[3*b+j];
      for (int k=0;k<3;k++) {
        momentum[j]+=inertia[3*j+k]*omega[3*b+k];
        dmomentum[j]+=dinertia[3*j+k]*omega[3*b+k]+inertia[3*j+k]*domega[3*b+k];
        torque[j]+=inertia[3*j+k]*angularBias[3*b+k];
        dtorque[j]+=dinertia[3*j+k]*angularBias[3*b+k]+inertia[3*j+k]*dangularBias[3*b+k];
      }
    }
    bm_cross(omega+3*b,momentum,gyro);
    bm_cross(domega+3*b,momentum,dgyro1);
    bm_cross(omega+3*b,dmomentum,dgyro2);
    for (int j=0;j<3;j++) {
      torque[j]+=gyro[j]-moment[3*b+j];
      dtorque[j]+=dgyro1[j]+dgyro2[j]-dmoment[3*b+j];
    }
    for (int j=0;j<speeds;j++) {
      double vj[3],wj[3],dvj[3],dwj[3],Iw[3]={0},dIw[3]={0};
      bm_column(local,j,offset+3*b,linear+3*local*b,angular+3*local*b,vj,wj);
      bm_column(local,j,doffset+3*b,dlinear+3*local*b,dangular+3*local*b,dvj,dwj);
      if (j<3) for (int h=0;h<3;h++) dvj[h]=0;
      if (j<6) for (int h=0;h<3;h++) dwj[h]=0;
      for (int h=0;h<3;h++) {
        bias[j]+=dvj[h]*load[h]+vj[h]*dload[h]+dwj[h]*torque[h]+wj[h]*dtorque[h];
        for (int k=0;k<3;k++) {
          Iw[h]+=inertia[3*h+k]*wj[k];
          dIw[h]+=dinertia[3*h+k]*wj[k]+inertia[3*h+k]*dwj[k];
        }
      }
      for (int k=0;k<speeds;k++) {
        double vk[3],wk[3],dvk[3],dwk[3];
        bm_column(local,k,offset+3*b,linear+3*local*b,angular+3*local*b,vk,wk);
        bm_column(local,k,doffset+3*b,dlinear+3*local*b,dangular+3*local*b,dvk,dwk);
        if (k<3) for (int h=0;h<3;h++) dvk[h]=0;
        if (k<6) for (int h=0;h<3;h++) dwk[h]=0;
        for (int h=0;h<3;h++) matrix[k*speeds+j]+=dmass[b]*vk[h]*vj[h]
          +mass[b]*(dvk[h]*vj[h]+vk[h]*dvj[h])+dwk[h]*Iw[h]+wk[h]*dIw[h];
      }
    }
  }
}
#endif
