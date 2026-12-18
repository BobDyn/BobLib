#define _GNU_SOURCE
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fmi2Functions.h"
#include "fmu_config.h"

extern void *lite_client_open(const char*,char*const[],int,double*,size_t,int,int*);
extern void lite_client_close(void*);
extern int lite_client_request(void*,const double*,double*,size_t,int);

enum Stage { CREATED, INITIALIZING, RUNNING, STOPPED, FAILED };
typedef struct {
    fmi2CallbackFunctions callbacks;
    char *name, *directory;
    void *client;
    enum Stage stage;
    double time, u[3], slope[3], parameters[PARAM_COUNT], response[RESPONSE_COUNT];
} Vehicle;

static fmi2Status fail(Vehicle *v,const char *reason,int status){
    if(v){
        v->stage=FAILED;
        if(v->callbacks.logger)
            v->callbacks.logger(v->callbacks.componentEnvironment,v->name,fmi2Error,
                "runtime","%s (%d), worker status %.0f",reason,status,v->response[0]);
    }
    return fmi2Error;
}

static char *resource_path(const char *uri){
    if(!uri||strncmp(uri,"file:///",8))return NULL;
    char *path=strdup(uri+7);
    if(!path)return NULL;
    char *out=path;
    for(char *p=path;*p;p++){
        if(*p!='%'){*out++=*p;continue;}
        if(!isxdigit((unsigned char)p[1])||!isxdigit((unsigned char)p[2])){free(path);return NULL;}
        char hex[3]={p[1],p[2],0};
        long ch=strtol(hex,NULL,16);
        if(!ch){free(path);return NULL;}
        *out++=(char)ch;
        p+=2;
    }
    *out=0;
    return path;
}

const char *fmi2GetVersion(void){return "2.0";}
const char *fmi2GetTypesPlatform(void){return "default";}
fmi2Status fmi2SetDebugLogging(fmi2Component c,int enabled,size_t n,const fmi2String categories[]){
    return c&&!n?fmi2OK:fmi2Error;
}
fmi2Status fmi2Reset(fmi2Component c){
    Vehicle *v=c;
    if(!v)return fmi2Error;
    lite_client_close(v->client);
    v->client=NULL;
    v->time=0;
    v->stage=CREATED;
    memset(v->u,0,sizeof(v->u));
    memset(v->slope,0,sizeof(v->slope));
    memset(v->response,0,sizeof(v->response));
    memcpy(v->parameters,param_defaults,sizeof(v->parameters));
    return fmi2OK;
}
void fmi2FreeInstance(fmi2Component c){
    Vehicle *v=c;
    if(!v)return;
    lite_client_close(v->client);
    free(v->directory);
    free(v->name);
    v->callbacks.freeMemory(v);
}
fmi2Component fmi2Instantiate(const char *name,fmi2Type type,const char *guid,const char *uri,
                             const fmi2CallbackFunctions *cb,int visible,int logging){
    if(!name||!*name||!guid||strcmp(guid,MODEL_GUID)||type!=fmi2CoSimulation||
       !cb||!cb->allocateMemory||!cb->freeMemory)return NULL;
    Vehicle *v=cb->allocateMemory(1,sizeof(*v));
    if(!v)return NULL;
    memset(v,0,sizeof(*v));
    memcpy(&v->callbacks,cb,sizeof(*cb));
    v->directory=resource_path(uri);
    v->name=strdup(name);
    if(!v->directory||!v->name){fmi2FreeInstance(v);return NULL;}
    fmi2Reset(v);
    return v;
}
fmi2Status fmi2SetupExperiment(fmi2Component c,int defined,double tol,double t,int stop,double end){
    Vehicle *v=c;
    if(!v||v->stage!=CREATED||t!=0||(defined&&(!(tol>0)||!isfinite(tol)))||
        (stop&&(!(end>t)||!isfinite(end))))return fmi2Error;
    return fmi2OK;
}
fmi2Status fmi2EnterInitializationMode(fmi2Component c){
    Vehicle *v=c;
    if(!v||v->stage!=CREATED)return fmi2Error;
    v->stage=INITIALIZING;
    return fmi2OK;
}
fmi2Status fmi2ExitInitializationMode(fmi2Component c){
    Vehicle *v=c;
    if(!v||v->stage!=INITIALIZING)return fmi2Error;
    char *program=NULL,*xml=NULL,*directory=NULL;
    int error=-1;
    if(asprintf(&program,"%s/worker",v->directory)<0||
       asprintf(&xml,"-f=%s/model_init.xml",v->directory)<0||
       asprintf(&directory,"-inputPath=%s",v->directory)<0)goto done;
    /* An unpacker may omit the worker's executable bit. Use the Linux ELF loader. */
    char *loader="/lib64/ld-linux-x86-64.so.2";
    char values[PARAM_COUNT+3][64];
    char *argv[PARAM_COUNT+12]={loader,"--library-path",v->directory,program,"-lv=-LOG_STDOUT",xml,directory};
    for(int i=0;i<3;i++){
        snprintf(values[i],64,"%.17g",v->u[i]);
        argv[7+i]=values[i];
    }
    argv[10]="--parameters";
    int n=11;
    for(int i=0;i<PARAM_COUNT;i++)if(v->parameters[i]!=param_native[i]){
        snprintf(values[3+i],64,"%d=%.17g",i,v->parameters[i]);
        argv[n++]=values[3+i];
    }
    argv[n]=NULL;
    v->client=lite_client_open(loader,argv,2,v->response,RESPONSE_COUNT,15000,&error);
done:
    free(program);free(xml);free(directory);
    if(!v->client)return fail(v,"Initialization failed",error);
    v->stage=RUNNING;
    return fmi2OK;
}
fmi2Status fmi2Terminate(fmi2Component c){
    Vehicle *v=c;
    if(!v||v->stage!=RUNNING)return fmi2Error;
    lite_client_close(v->client);
    v->client=NULL;
    v->stage=STOPPED;
    return fmi2OK;
}

typedef fmi2ValueReference VR;
fmi2Status fmi2SetReal(fmi2Component c,const VR refs[],size_t n,const double values[]){
    Vehicle *v=c;
    if(!v||v->stage>RUNNING||(n&&(!refs||!values)))return fmi2Error;
    for(size_t i=0;i<n;i++){
        unsigned j=refs[i];
        if(!isfinite(values[i])||j>=OUTPUT_BASE||(j>=3&&v->stage==RUNNING))return fmi2Error;
        if(j>=3&&(values[i]<param_min[j-3]||values[i]>param_max[j-3]))return fmi2Error;
    }
    for(size_t i=0;i<n;i++){
        unsigned j=refs[i];
        if(j<3)v->u[j]=values[i];
        else v->parameters[j-3]=values[i];
    }
    return fmi2OK;
}
fmi2Status fmi2GetReal(fmi2Component c,const VR refs[],size_t n,double values[]){
    Vehicle *v=c;
    if(!v||v->stage==FAILED||(n&&(!refs||!values)))return fmi2Error;
    for(size_t i=0;i<n;i++){
        unsigned j=refs[i];
        if(j<3)values[i]=v->u[j];
        else if(j<OUTPUT_BASE)values[i]=v->parameters[j-3];
        else if(j<OUTPUT_BASE+OUTPUT_COUNT&&v->stage>=RUNNING)
            values[i]=v->response[RESPONSE_COUNT-OUTPUT_COUNT+j-OUTPUT_BASE];
        else return fmi2Error;
    }
    return fmi2OK;
}
fmi2Status fmi2SetRealInputDerivatives(fmi2Component c,const VR refs[],size_t n,const int order[],const double values[]){
    Vehicle *v=c;
    if(!v||v->stage!=RUNNING||(n&&(!refs||!values||!order)))return fmi2Error;
    for(size_t i=0;i<n;i++)if(refs[i]>=3||order[i]!=1||!isfinite(values[i]))return fmi2Error;
    for(size_t i=0;i<n;i++)v->slope[refs[i]]=values[i];
    return fmi2OK;
}
fmi2Status fmi2DoStep(fmi2Component c,double t,double h,int noRollback){
    Vehicle *v=c;
    if(!v||v->stage!=RUNNING||!isfinite(t)||fabs(t-v->time)>1e-9||!isfinite(h)||h<=0||h>1||t+h<=t)return fmi2Error;
    int steps=(int)ceil(h*120-1e-12);
    if(steps<1)steps=1;
    for(int j=0;j<steps;j++){
        double a=h*j/steps,b=h*(j+1)/steps,request[8]={1,b-a};
        for(int i=0;i<3;i++){
            request[2+i]=v->u[i]+a*v->slope[i];
            request[5+i]=v->u[i]+b*v->slope[i];
        }
        int status=lite_client_request(v->client,request,v->response,RESPONSE_COUNT,1000);
        if(status)return fail(v,"Vehicle step failed",status);
        if(fabs(v->response[1]-(t+b))>1e-8)return fail(v,"Clock mismatch",-1);
    }
    v->time=t+h;
    memset(v->slope,0,sizeof(v->slope));
    return fmi2OK;
}
#define NO_VARIABLES(T,N) \
fmi2Status fmi2Get##N(fmi2Component c,const VR r[],size_t n,T x[]){return c&&!n?fmi2OK:fmi2Error;} \
fmi2Status fmi2Set##N(fmi2Component c,const VR r[],size_t n,const T x[]){return c&&!n?fmi2OK:fmi2Error;}
NO_VARIABLES(fmi2Integer,Integer)
NO_VARIABLES(fmi2Boolean,Boolean)
NO_VARIABLES(fmi2String,String)
#define UNSUPPORTED(N,...) fmi2Status fmi2##N(fmi2Component c,__VA_ARGS__){return fmi2Error;}
UNSUPPORTED(GetFMUstate,fmi2FMUstate *s)
UNSUPPORTED(SetFMUstate,fmi2FMUstate s)
UNSUPPORTED(FreeFMUstate,fmi2FMUstate *s)
UNSUPPORTED(SerializedFMUstateSize,fmi2FMUstate s,size_t *n)
UNSUPPORTED(SerializeFMUstate,fmi2FMUstate s,fmi2Byte b[],size_t n)
UNSUPPORTED(DeSerializeFMUstate,const fmi2Byte b[],size_t n,fmi2FMUstate *s)
UNSUPPORTED(GetDirectionalDerivative,const VR a[],size_t m,const VR b[],size_t n,const double x[],double y[])
UNSUPPORTED(GetRealOutputDerivatives,const VR a[],size_t n,const int order[],double y[])
fmi2Status fmi2CancelStep(fmi2Component c){return fmi2Error;}
#define NO_STATUS(T,N) fmi2Status fmi2Get##N(fmi2Component c,fmi2StatusKind k,T *out){return fmi2Discard;}
NO_STATUS(fmi2Status,Status)
NO_STATUS(fmi2String,StringStatus)
NO_STATUS(fmi2Integer,IntegerStatus)
NO_STATUS(fmi2Boolean,BooleanStatus)
NO_STATUS(fmi2Real,RealStatus)
