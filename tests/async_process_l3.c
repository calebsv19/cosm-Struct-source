#define _POSIX_C_SOURCE 200809L
#include "../src/desktop/async_process.h"
#include <assert.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/wait.h>
static void tick(void){struct timespec t={0,10000000};nanosleep(&t,NULL);}
int main(int argc,char **argv){
 if(argc>1&&!strcmp(argv[1],"child")){const char *m=argv[2];if(!strcmp(m,"eof")){close(1);close(2);for(int i=0;i<20;i++)tick();return 7;}if(!strcmp(m,"descendant")){pid_t c=fork();assert(c>=0);if(c==0){signal(SIGTERM,SIG_IGN);for(int i=0;i<150;i++)tick();puts("ESCAPED");return 0;}printf("descendant=%d\n",c);fflush(stdout);return 0;}if(!strcmp(m,"ignore")){signal(SIGTERM,SIG_IGN);puts("{\"worker_ready\":true}");fflush(stdout);}for(;;)tick();}
 const char *modes[]={"never-ready","ignore","descendant","eof"};bool repro=argc>1;
 for(int k=0;k<4;k++){SSAsyncProcess p={0};char *args[]={argv[0],"child",(char*)modes[k],NULL};assert(ss_async_start(&p,args));pid_t owned=p.pid;assert(!ss_async_start(&p,args));for(int i=0;i<20;i++){ss_async_poll(&p);tick();}
 if(k<2){
#ifdef SS_L3_FIXED
 ss_async_shutdown(&p,true);
#else
 ss_async_cancel(&p,true);
#endif
 }
 for(int i=0;i<350&&!p.done;i++){ss_async_poll(&p);tick();}
 bool escaped=p.out&&strstr(p.out,"ESCAPED");if(repro){printf("BEFORE %s done=%d descendant_escaped=%d\n",modes[k],p.done,escaped);if(p.pid>0){kill(p.pid,SIGKILL);while(waitpid(p.pid,NULL,0)<0){}p.pid=0;}ss_async_dispose(&p);continue;}
 assert(p.done&&!escaped&&p.pid==0&&p.out_fd<0&&p.err_fd<0);assert(waitpid(owned,NULL,WNOHANG)==-1);if(k==3)assert(p.exit_code==7);ss_async_dispose(&p);assert(!p.out&&!p.err);
 }
 puts(repro?"Reproduction complete":"PASS process never-ready/ignored TERM bounded shutdown, descendant cleanup, EOF/exit ordering, direct-child reap and repeated disposal");return 0;
}
