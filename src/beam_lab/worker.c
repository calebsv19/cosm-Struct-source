#include "lab.h"
#include "plastic.h"
#include <string.h>
#include <stdio.h>
/* Elastic previews coalesce. Plastic commands are an ordered bounded FIFO:
 * admitted peaks/reversals cannot be replaced by later slider targets. Only
 * reset/preset epochs explicitly discard pending commands and material history. */
static void *run(void *context){
 SSLabWorker *w=context;SSLabPlastic plastic={0};SSLabSolution accepted={0};uint64_t epoch=0;unsigned refused=0;char refusal[192]={0};pthread_mutex_lock(&w->mutex);
 while(!w->stopping){
  while(!w->stopping&&!w->count)pthread_cond_wait(&w->changed,&w->mutex);
  if(w->stopping)break;
  unsigned at=w->head;SSLabParameters p=w->queue[at];uint64_t revision=w->queued_revision[at];w->head=(at+1)%128;w->count--;pthread_mutex_unlock(&w->mutex);
  if(epoch!=p.epoch){epoch=p.epoch;memset(&accepted,0,sizeof(accepted));refused=0;refusal[0]=0;}
  SSLabSolution solution={0};solution.ok=p.plastic?ss_lab_plastic_step(&plastic,p,64,&solution):ss_lab_solve(p,&solution);solution.revision=revision;
  if(!solution.ok){
   refused++;snprintf(refusal,sizeof(refusal),"%s",solution.error);
   if(accepted.accepted_revision){solution=accepted;solution.ok=false;solution.revision=revision;snprintf(solution.error,sizeof(solution.error),"%s",refusal);}
  }else{solution.accepted_revision=revision;accepted=solution;}
  solution.refused=refused;snprintf(solution.refusal,sizeof(solution.refusal),"%s",refusal);
  if(!p.plastic)ss_lab_plastic_destroy(&plastic);
  pthread_mutex_lock(&w->mutex);if(!w->stopping){w->completed=solution;w->ready=true;}
 }
 pthread_mutex_unlock(&w->mutex);ss_lab_plastic_destroy(&plastic);return NULL;
}
bool ss_lab_worker_start(SSLabWorker *w){
 memset(w,0,sizeof(*w));if(pthread_mutex_init(&w->mutex,NULL))return false;
 if(pthread_cond_init(&w->changed,NULL)){pthread_mutex_destroy(&w->mutex);return false;}
 if(pthread_create(&w->thread,NULL,run,w)){pthread_cond_destroy(&w->changed);pthread_mutex_destroy(&w->mutex);return false;}
 w->started=true;return true;
}
uint64_t ss_lab_worker_request(SSLabWorker *w,SSLabParameters p){
 if(!w->started)return 0;pthread_mutex_lock(&w->mutex);uint64_t revision=0;
 if(!w->stopping&&w->revision<UINT64_MAX){
  if(w->queued_epoch!=p.epoch||w->queued_plastic!=p.plastic){w->count=w->head=0;w->ready=false;w->queued_epoch=p.epoch;w->queued_plastic=p.plastic;}
  if(!p.plastic&&w->count)w->count=1;
  if(w->count<128){unsigned at=!p.plastic&&w->count?w->head:(w->head+w->count)%128;if(p.plastic||!w->count)w->count++;w->queue[at]=p;w->queued_revision[at]=revision=++w->revision;pthread_cond_signal(&w->changed);}
 }
 pthread_mutex_unlock(&w->mutex);return revision;
}
bool ss_lab_worker_poll(SSLabWorker *w,SSLabSolution *out){
 if(!w->started||!out)return false;pthread_mutex_lock(&w->mutex);bool ready=w->ready;if(ready){*out=w->completed;w->ready=false;}pthread_mutex_unlock(&w->mutex);return ready;
}
void ss_lab_worker_stop(SSLabWorker *w){
 if(!w->started)return;pthread_mutex_lock(&w->mutex);w->stopping=true;pthread_cond_signal(&w->changed);pthread_mutex_unlock(&w->mutex);pthread_join(w->thread,NULL);pthread_cond_destroy(&w->changed);pthread_mutex_destroy(&w->mutex);w->started=false;
}
