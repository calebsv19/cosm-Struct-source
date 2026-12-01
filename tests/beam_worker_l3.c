#define _POSIX_C_SOURCE 200809L
#include "../src/beam_lab/plastic.h"
#include <assert.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <stdio.h>
#include <time.h>
#include <string.h>
static atomic_int entered,released,steps;
static double seen[260];
static void tick(void){struct timespec t={0,1000000};nanosleep(&t,NULL);}
static void await_count(int n){for(int i=0;i<5000&&atomic_load(&steps)<n;i++)tick();assert(atomic_load(&steps)==n);}
bool ss_lab_solve(SSLabParameters p,SSLabSolution *out){out->parameters=p;return true;}
void ss_lab_plastic_destroy(SSLabPlastic *p){memset(p,0,sizeof(*p));}
bool ss_lab_plastic_step(SSLabPlastic *p,SSLabParameters v,size_t n,SSLabSolution *out){(void)n;atomic_store(&entered,1);while(!atomic_load(&released))tick();int i=atomic_load(&steps);seen[i]=v.load_n;atomic_fetch_add(&steps,1);if(v.load_n<0){strcpy(out->error,"injected solve refusal");return false;}if(p->epoch!=v.epoch){p->epoch=v.epoch;p->peak_load=0;p->accepted.step=0;}p->accepted.step++;if(v.load_n>p->peak_load)p->peak_load=v.load_n;out->parameters=v;out->peak_load=p->peak_load;out->result=p->accepted;return true;}
#include "../src/beam_lab/worker.c"
static void *stop_owner(void *p){ss_lab_worker_stop(p);return NULL;}
int main(int argc,char **argv){
 SSLabWorker *w=calloc(1,sizeof(*w));assert(w&&ss_lab_worker_start(w));SSLabParameters p={.plastic=true,.epoch=1,.load_n=10};assert(ss_lab_worker_request(w,p)==1);while(!atomic_load(&entered))tick();
 for(int i=0;i<128;i++){p.load_n=i==127?-1:(i%2?0:100+i);assert(ss_lab_worker_request(w,p)==(uint64_t)i+2);}
 assert(w->count==128);assert(ss_lab_worker_request(w,p)==0);atomic_store(&released,1);await_count(129);
 SSLabSolution *out=calloc(1,sizeof(*out));assert(out);for(int i=0;i<5000;i++){if(ss_lab_worker_poll(w,out)&&out->revision==129)break;tick();}assert(out->revision==129&&!out->ok&&out->refused==1);for(int i=0;i<127;i++)assert(seen[i+1]==(i%2?0:100+i));
 if(argc>1&&!strcmp(argv[1],"reproduce")){assert(out->result.step==0);puts("REPRODUCED: final refusal erases presentation of 128 accepted plastic increments");ss_lab_worker_stop(w);free(out);free(w);return 0;}
 assert(out->result.step==128&&out->peak_load==226);assert(out->accepted_revision==128);
 p.epoch=2;p.load_n=0;assert(ss_lab_worker_request(w,p)==130);await_count(130);for(int i=0;i<5000;i++){if(ss_lab_worker_poll(w,out)&&out->revision==130)break;tick();}assert(out->ok&&out->result.step==1&&out->peak_load==0);
 ss_lab_worker_stop(w);assert(!ss_lab_worker_request(w,p));
 atomic_store(&entered,0);atomic_store(&released,0);atomic_store(&steps,0);assert(ss_lab_worker_start(w));assert(ss_lab_worker_request(w,p));while(!atomic_load(&entered))tick();for(int i=0;i<128;i++)assert(ss_lab_worker_request(w,p));pthread_t stopper;assert(!pthread_create(&stopper,NULL,stop_owner,w));
 for(;;){pthread_mutex_lock(&w->mutex);bool stopped=w->stopping;pthread_mutex_unlock(&w->mutex);if(stopped)break;tick();}atomic_store(&released,1);pthread_join(stopper,NULL);assert(atomic_load(&steps)==1&&!w->started);free(out);free(w);puts("PASS beam FIFO128 refusal, exact 128-increment accepted prefix/peak/reversals, final failure accounting, virgin reset and joined stop");return 0;
}
