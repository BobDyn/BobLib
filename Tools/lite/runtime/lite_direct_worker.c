#define _POSIX_C_SOURCE 200809L
/* Process-isolated research runtime. Native-endian pipe protocol, version 1.
 * Request: eight doubles [operation, interval, input_start[3], input_end[3]].
 * Operations: 1 step, 2 quit, 3 snapshot. Response layout is in worker.json.
 * Model initialization and integration are entirely native. */
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "worker_config.h"
extern int bob_init(int,char**),bob_nx(void),bob_nz(void),bob_nu(void);
extern void bob_initial(double*,double*,double*);
extern int bob_find(const char*,int),bob_update_mode(double*);
extern double bob_read(int,int);
extern uint64_t bob_mode_signature(void);
extern const char*bob_input_name(int);
extern int bob_direct_rhs(double,const double*,const double*,const double*,double*,double*,int*);
extern int bob_res(double,const double*,const double*,const double*,const double*,double*);
extern int lite_init(void),lite_prepare(double,const double*,const double*,const double*,const double*);
extern int lite_step(double,double,double*,double*,double*,const double*,const double*);
static double x[NX],dx[NX],z[NZ],time_value;
static int output_fd,indices[OUTPUT_COUNT];
static double now(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+1e-9*t.tv_nsec;}
static int transfer(int fd,void*buffer,size_t length,int writing){
 char*p=buffer;
 while(length){ssize_t n=writing?write(fd,p,length):read(fd,p,length);
  if(n<0&&errno==EINTR)continue;
  if(n<=0)return -1;
  p+=n;length-=(size_t)n;
 }return 0;
}
static int response(int status,double elapsed){
 double result[RESPONSE_COUNT]={0};result[0]=status;result[1]=time_value;result[2]=elapsed;
 memcpy(result+3,x,sizeof(x));memcpy(result+3+NX,dx,sizeof(dx));memcpy(result+3+2*NX,z,sizeof(z));
 if(!status)for(int i=0;i<OUTPUT_COUNT;i++)result[3+2*NX+NZ+i]=output_signs[i]*bob_read(indices[i],output_kinds[i]);
 return transfer(output_fd,result,sizeof(result),1);
}
static int initialize(int argc,char**argv){
 double u[3]={0};
#ifdef VEHICLE_PARAMETERS
 /* The wrapper passes three initial commands and indexed parameter values.
    Build the compiler override list only from names in the generated header. */
 if(argc<8)return -2010;
 for(int i=0;i<3;i++)u[i]=strtod(argv[4+i],NULL);
 int n=argc-8;
 char*overrides=calloc(1,131072);
 if(!overrides)return -2011;
 strcpy(overrides,"-override=");
 size_t used=strlen(overrides);
 for(int i=0;i<n;i++){
  int j=atoi(argv[8+i]);
  if(j<0||j>=PARAM_COUNT)return -2012;
  char *value=strchr(argv[8+i],'=');
  if(!value)return -2013;
  int len=snprintf(overrides+used,131072-used,"%s%s=%s",i?",":"",param_names[j],value+1);
  if(len<0||(size_t)len>=131072-used)return -2014;
  used+=len;
 }
 char*args[]={argv[0],argv[1],argv[2],argv[3],n?overrides:NULL,NULL};
 int status=bob_init(n?5:4,args);if(status)return status;
 for(int i=0;i<n;i++){
  int j=atoi(argv[8+i]),field=bob_find(param_names[j],1);
  if(field<0||bob_read(field,1)!=strtod(strchr(argv[8+i],'=')+1,NULL))return -2015;
 }
#else
 int status=bob_init(argc,argv);if(status)return status;
#endif
 if(bob_nx()!=NX||bob_nz()!=NZ||bob_nu()!=3)return -2001;
 for(int i=0;i<3;i++)if(strcmp(input_names[i],bob_input_name(i)))return -2002;
 for(int i=0;i<OUTPUT_COUNT;i++){indices[i]=bob_find(output_names[i],output_kinds[i]);if(indices[i]<0)return -2003;}
 bob_initial(x,dx,z);
 double projected[NZ],reset[NX],residual[NX+NZ];
 int settled=0;
 for(int i=0;i<16;i++){
  int iterations=0;status=bob_direct_rhs(0,x,z,u,dx,projected,&iterations);if(status)return status;
  memcpy(z,projected,sizeof(z));
  status=bob_res(0,x,dx,z,u,residual);if(status)return status;
  uint64_t before=bob_mode_signature();status=bob_update_mode(reset);if(status)return status;
  int same=!memcmp(x,reset,sizeof(x));memcpy(x,reset,sizeof(x));
  if(same&&before==bob_mode_signature()){settled=1;break;}
 }
 if(!settled)return -2004;
 status=bob_res(0,x,dx,z,u,residual);if(status)return status;
 for(int i=0;i<NX+NZ;i++)if(!isfinite(residual[i])||fabs(residual[i])>(i==13?1e-7:1e-8))return -2005;
 status=lite_init();if(status)return status;
 return lite_prepare(0,x,dx,z,u);
}
int main(int argc,char**argv){
 /* Keep OpenModelica diagnostics off the binary response pipe. */
 output_fd=dup(STDOUT_FILENO);if(output_fd<0||dup2(STDERR_FILENO,STDOUT_FILENO)<0)return 2;
 double start=now();int status=initialize(argc,argv);
 if(response(status,now()-start)||status)return 3;
 for(;;){
  double request[8];if(transfer(STDIN_FILENO,request,sizeof(request),0))break;
  if(request[0]==2)break;
  start=now();status=0;
  if(request[0]==1){
   for(int i=1;i<8;i++)if(!isfinite(request[i]))status=-2006;
   if(!(request[1]>0)||request[1]>1.0/120+1e-12)status=-2006;
   if(!status){status=lite_step(time_value,request[1],x,dx,z,request+2,request+5);if(!status)time_value+=request[1];}
  }else if(request[0]!=3)status=-2007;
  if(response(status,now()-start)||status)break;
 }
 close(output_fd);return status?4:0;
}
