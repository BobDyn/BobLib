#define _GNU_SOURCE
/* Linux native parent transport for the process-isolated vehicle prototype. */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <stdint.h>
#include <pthread.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
extern char **environ;
typedef struct {pid_t pid;int fd;int failed;} Client;
static int64_t milliseconds(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return (int64_t)t.tv_sec*1000+t.tv_nsec/1000000;}
static ssize_t safe_write(int fd,const void*data,size_t count){
 sigset_t mask,old,pending;sigemptyset(&mask);sigaddset(&mask,SIGPIPE);
 if(pthread_sigmask(SIG_BLOCK,&mask,&old))return -1;
 sigpending(&pending);ssize_t n=write(fd,data,count);int saved=errno;
 if(n<0&&saved==EPIPE&&!sigismember(&pending,SIGPIPE)){
  struct timespec zero={0,0};while(sigtimedwait(&mask,NULL,&zero)<0&&errno==EINTR){}
 }
 pthread_sigmask(SIG_SETMASK,&old,NULL);errno=saved;return n;
}
static int exchange_bytes(Client*c,void*data,size_t count,int sending,int timeout){
 char*p=data;int64_t deadline=milliseconds()+timeout;
 while(count){
  int64_t remaining=deadline-milliseconds();if(remaining<=0)return -2;
  struct pollfd item={c->fd,sending?POLLOUT:POLLIN,0};
  int ready=poll(&item,1,(int)remaining);
  if(ready<0&&errno==EINTR)continue;
  if(ready<=0)return -2;
  ssize_t n=sending?safe_write(c->fd,p,count):read(c->fd,p,count);
  if(n<0&&(errno==EINTR||errno==EAGAIN))continue;
  if(n<=0)return -3;
  p+=n;count-=(size_t)n;
 }return 0;
}
void lite_client_close(void*handle){
 Client*c=handle;if(!c)return;
 if(c->fd>=0){shutdown(c->fd,SHUT_RDWR);close(c->fd);}
 if(c->pid>0){
  int status;pid_t result=waitpid(c->pid,&status,WNOHANG);
  if(result==0){kill(c->pid,SIGTERM);int64_t end=milliseconds()+250;
   while((result=waitpid(c->pid,&status,WNOHANG))==0&&milliseconds()<end){struct timespec delay={0,1000000};nanosleep(&delay,0);}
   if(result==0){kill(c->pid,SIGKILL);while(waitpid(c->pid,&status,0)<0&&errno==EINTR){}}
  }
 }
 free(c);
}
void*lite_client_open(const char*executable,char*const argv[],int log_fd,double*initial,size_t count,int timeout,int*error){
 *error=-1;int pair[2];if(socketpair(AF_UNIX,SOCK_STREAM|SOCK_CLOEXEC,0,pair))return NULL;
 for(int i=0;i<2;i++)if(pair[i]<3){int fd=fcntl(pair[i],F_DUPFD_CLOEXEC,3);if(fd<0){close(pair[0]);close(pair[1]);return NULL;}close(pair[i]);pair[i]=fd;}
 if(fcntl(pair[0],F_SETFL,O_NONBLOCK)<0){close(pair[0]);close(pair[1]);return NULL;}
 Client*c=calloc(1,sizeof(*c));if(!c){close(pair[0]);close(pair[1]);return NULL;}c->fd=pair[0];
 posix_spawn_file_actions_t actions;int status=posix_spawn_file_actions_init(&actions);
 if(status){close(pair[1]);lite_client_close(c);return NULL;}
 status=posix_spawn_file_actions_adddup2(&actions,pair[1],STDIN_FILENO);
 if(!status)status=posix_spawn_file_actions_adddup2(&actions,pair[1],STDOUT_FILENO);
 if(!status)status=posix_spawn_file_actions_adddup2(&actions,log_fd,STDERR_FILENO);
 if(!status)status=posix_spawn_file_actions_addclose(&actions,pair[0]);
 if(!status)status=posix_spawn_file_actions_addclose(&actions,pair[1]);
 if(!status)status=posix_spawn(&c->pid,executable,&actions,NULL,argv,environ);
 posix_spawn_file_actions_destroy(&actions);close(pair[1]);
 if(status){*error=status;lite_client_close(c);return NULL;}
 *error=exchange_bytes(c,initial,count*sizeof(double),0,timeout);
 if(!*error&&initial[0]!=0)*error=-4;
 if(*error){lite_client_close(c);return NULL;}
 return c;
}
int lite_client_request(void*handle,const double*request,double*response,size_t count,int timeout){
 Client*c=handle;if(!c||c->failed||timeout<=0)return -1;
 int status=exchange_bytes(c,(void*)request,8*sizeof(double),1,timeout);
 if(!status)status=exchange_bytes(c,response,count*sizeof(double),0,timeout);
 if(!status&&response[0]!=0)status=-4;
 if(status)c->failed=1;
 return status;
}
