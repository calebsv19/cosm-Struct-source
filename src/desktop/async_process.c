#define _POSIX_C_SOURCE 200809L
#include "async_process.h"
#include <spawn.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/wait.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <time.h>
extern char **environ;
static uint64_t now_ns(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return (uint64_t)t.tv_sec*1000000000u+(uint64_t)t.tv_nsec;}
static void stop_group(SSAsyncProcess *p){if(p->group>0){kill(-p->group,SIGKILL);p->group=0;}}
bool ss_async_start(SSAsyncProcess *p,char *const argv[]){
 if(p->active&&!p->done)return false;
 ss_async_dispose(p);memset(p,0,sizeof(*p));p->out_fd=p->err_fd=-1;p->exit_code=-1;
 int out[2],err[2];if(pipe(out))return false;if(pipe(err)){close(out[0]);close(out[1]);return false;}
 int result=0;
 for(int i=0;i<2;i++)if(fcntl(out[i],F_SETFD,FD_CLOEXEC)<0||fcntl(err[i],F_SETFD,FD_CLOEXEC)<0)result=errno;
 if(fcntl(out[0],F_SETFL,O_NONBLOCK)<0||fcntl(err[0],F_SETFL,O_NONBLOCK)<0)result=errno;
 posix_spawn_file_actions_t actions;posix_spawnattr_t attr;bool actions_ok=false,attr_ok=false;
 if(!result){result=posix_spawn_file_actions_init(&actions);actions_ok=!result;}
 if(!result){result=posix_spawnattr_init(&attr);attr_ok=!result;}
 if(!result)result=posix_spawnattr_setflags(&attr,POSIX_SPAWN_SETPGROUP);
 if(!result)result=posix_spawnattr_setpgroup(&attr,0);
 if(!result)result=posix_spawn_file_actions_adddup2(&actions,out[1],STDOUT_FILENO);
 if(!result)result=posix_spawn_file_actions_adddup2(&actions,err[1],STDERR_FILENO);
 if(!result)result=posix_spawn_file_actions_addclose(&actions,out[0]);
 if(!result)result=posix_spawn_file_actions_addclose(&actions,err[0]);
 if(!result)result=posix_spawnp(&p->pid,argv[0],&actions,&attr,argv,environ);
 if(actions_ok)posix_spawn_file_actions_destroy(&actions);
 if(attr_ok)posix_spawnattr_destroy(&attr);
 close(out[1]);close(err[1]);
 if(result){close(out[0]);close(err[0]);p->pid=0;return false;}
 p->group=p->pid;p->out_fd=out[0];p->err_fd=err[0];p->active=true;return true;
}
static void drain(int *fd,char **buffer,size_t *size,size_t *capacity,size_t limit,bool *overflow){
 if(*fd<0)return;char chunk[8192];size_t budget=256*1024;
 while(budget){ssize_t n=read(*fd,chunk,budget<sizeof(chunk)?budget:sizeof(chunk));
  if(n>0){budget-=(size_t)n;if(*size+(size_t)n>limit){*overflow=true;continue;}size_t needed=*size+(size_t)n+1;
   if(needed>*capacity){size_t next=*capacity?*capacity*2:16384;while(next<needed)next*=2;char *copy=realloc(*buffer,next);if(!copy){*overflow=true;continue;}*buffer=copy;*capacity=next;}
   memcpy(*buffer+*size,chunk,(size_t)n);*size+=(size_t)n;(*buffer)[*size]=0;
  }else if(n==0){close(*fd);*fd=-1;break;}else{if(errno!=EAGAIN&&errno!=EWOULDBLOCK&&errno!=EINTR){close(*fd);*fd=-1;}break;}
 }
}
void ss_async_cancel(SSAsyncProcess *p,bool worker){
 if(!p->active||p->done)return;
 if(!p->cancel_pending){p->cancel_pending=true;p->cancel_ns=now_ns();p->worker_cancel=worker;}
 /* Readers can be interrupted immediately; durable workers first install their
  * case-boundary handler. A missing ready announcement cannot stall forever. */
 if(!worker&&!p->force_ns)p->force_ns=now_ns()+2000000000u;
 if(p->pid>0&&!p->cancel_sent&&(!p->worker_cancel||p->ready||now_ns()-p->cancel_ns>=1000000000u)){
  kill(p->pid,SIGTERM);p->cancel_sent=true;
  if(!p->ready&&!p->force_ns)p->force_ns=now_ns()+2000000000u;
 }
}
void ss_async_shutdown(SSAsyncProcess *p,bool worker){
 if(!p->active||p->done)return;
 if(!p->force_ns)p->force_ns=now_ns()+2000000000u;
 ss_async_cancel(p,worker);
}
void ss_async_poll(SSAsyncProcess *p){
 if(!p->active||p->done)return;
 drain(&p->out_fd,&p->out,&p->out_size,&p->out_capacity,32u*1024u*1024u,&p->overflow);
 drain(&p->err_fd,&p->err,&p->err_size,&p->err_capacity,64u*1024u,&p->overflow);
 if(p->out&&strstr(p->out,"\"worker_ready\":true"))p->ready=true;
 if(p->cancel_pending)ss_async_cancel(p,p->worker_cancel);
 if(p->force_ns&&now_ns()>=p->force_ns)stop_group(p);
 if(p->pid>0){int status;pid_t got;do{got=waitpid(p->pid,&status,WNOHANG);}while(got<0&&errno==EINTR);
  if(got==p->pid){p->pid=0;p->exit_code=WIFEXITED(status)?WEXITSTATUS(status):128+WTERMSIG(status);stop_group(p);}
 }
 p->done=p->pid==0&&p->out_fd<0&&p->err_fd<0;
}
const char *ss_async_json(const SSAsyncProcess *p){if(!p->out)return "";const char *start=p->out;if(p->ready){const char *line=strchr(start,'\n');if(line)start=line+1;}return start;}
void ss_async_dispose(SSAsyncProcess *p){
 if(p->active&&!p->done)return;
 if(p->active){if(p->out_fd>=0)close(p->out_fd);if(p->err_fd>=0)close(p->err_fd);}
 free(p->out);free(p->err);memset(p,0,sizeof(*p));p->out_fd=p->err_fd=-1;
}
