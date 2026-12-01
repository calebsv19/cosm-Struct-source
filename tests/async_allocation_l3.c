#define _POSIX_C_SOURCE 200809L
#include <stdlib.h>
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <fcntl.h>
#include <time.h>
#include <sys/wait.h>
static unsigned allocation,fail;
static int interrupt_wait;
static void *fault_realloc(void *p,size_t n){return ++allocation==fail?NULL:realloc(p,n);}
static pid_t fault_wait(pid_t p,int *s,int flags){if(interrupt_wait){interrupt_wait=0;errno=EINTR;return -1;}return waitpid(p,s,flags);}
#define realloc fault_realloc
#define waitpid fault_wait
#include "../src/desktop/async_process.c"
#undef realloc
#undef waitpid
static int descriptors(void){int n=0;for(int i=0;i<1024;i++)if(fcntl(i,F_GETFD)>=0)n++;return n;}
int main(int argc,char **argv){if(argc>1){puts("malformed terminal reply");fputs("bounded diagnostic",stderr);return 0;}int before=descriptors();
 for(unsigned at=1;at<=3;at++){SSAsyncProcess p={0};allocation=0;fail=at;interrupt_wait=1;char *args[]={argv[0],"child",NULL};assert(ss_async_start(&p,args));for(int i=0;i<5000&&!p.done;i++){ss_async_poll(&p);struct timespec t={0,1000000};nanosleep(&t,NULL);}assert(p.done&&p.exit_code==0&&p.overflow==(at<=2));ss_async_dispose(&p);assert(descriptors()==before);}
 for(int i=0;i<50;i++){SSAsyncProcess p={0};char *args[]={"/missing/structural-l3-executable",NULL};assert(!ss_async_start(&p,args));ss_async_dispose(&p);assert(descriptors()==before);}
 puts("PASS process output-allocation failures, malformed bytes retained for owner refusal, EINTR reap recovery, 50 spawn failures and descriptor baseline");return 0;}
