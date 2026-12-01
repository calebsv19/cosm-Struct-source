/* Exercise the actual owner; deterministic solver doubles isolate scheduling. */
#include "../src/scene_lab/lab.h"
#include <assert.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
static atomic_int allocations, fail_at, entered, released;
static int fail_thread;
static void *test_malloc(size_t n){int i=atomic_fetch_add(&allocations,1)+1;return i==atomic_load(&fail_at)?NULL:malloc(n);}
static void *test_calloc(size_t n,size_t z){int i=atomic_fetch_add(&allocations,1)+1;return i==atomic_load(&fail_at)?NULL:calloc(n,z);}
static int test_thread(pthread_t *t,const pthread_attr_t *a,void *(*f)(void *),void *p){return fail_thread?1:pthread_create(t,a,f,p);}
#define malloc test_malloc
#define calloc test_calloc
#define pthread_create test_thread
#include "../src/scene_lab/worker.c"
#undef malloc
#undef calloc
#undef pthread_create
static void pause_tick(void){struct timespec t={0,1000000};nanosleep(&t,NULL);}
static void wait_entered(void){for(int i=0;i<5000&&!atomic_load(&entered);i++)pause_tick();assert(atomic_load(&entered));}
void cJSON_Delete(cJSON *p){free(p);}
void ss_vibration_display(SSSceneLab *s){(void)s;}
void ss_vibration_present(const SSScene *s,const SSVibrationFrame *f,SSSceneResult *r){(void)s;(void)f;memset(r,0,sizeof(*r));}
bool ss_scene_solve(const SSScene *s,double force,double position,SSSceneResult *r,CoreStructuralDiagnostic *d){(void)s;(void)d;atomic_store(&entered,1);while(!atomic_load(&released))pause_tick();memset(r,0,sizeof(*r));r->force=force;r->position=position;return true;}
bool ss_vibration_run(const SSScene *s,SSVibrationRun **r,SSVibrationCancel cancel,void *ctx,CoreStructuralDiagnostic *d){(void)s;(void)r;atomic_store(&entered,1);while(!cancel(ctx))pause_tick();snprintf(d->message,sizeof(d->message),"cancelled");return false;}
static SSSceneLab *owner(void){atomic_store(&allocations,0);atomic_store(&fail_at,0);atomic_store(&entered,0);atomic_store(&released,0);SSSceneLab *s=ss_scene_lab_create();assert(s);s->document=calloc(1,1);assert(s->document);s->requested_scene.maximum=1000;return s;}
static void settle(SSSceneLab *s){for(int i=0;i<5000;i++){ss_scene_lab_poll(s);if(s->accepted_revision==s->requested_revision)return;pause_tick();}assert(!"worker failed to settle");}
int main(int argc,char **argv){
 if(argc>1&&!strcmp(argv[1],"reproduce")){atomic_store(&fail_at,2);SSSceneLab *s=ss_scene_lab_create();assert(s);pthread_join(s->thread,NULL);s->document=calloc(1,1);s->requested_scene.maximum=1000;assert(ss_scene_lab_set(s,10,0.5));assert(s->pending&&!s->ready);puts("REPRODUCED: successful creation accepts a request after worker allocation failure and exit");pthread_cond_destroy(&s->changed);pthread_mutex_destroy(&s->mutex);free(s->document);free(s);return 0;}
 for(int i=1;i<=3;i++){atomic_store(&allocations,0);atomic_store(&fail_at,i);assert(!ss_scene_lab_create());}
 atomic_store(&fail_at,0);fail_thread=1;assert(!ss_scene_lab_create());fail_thread=0;
 SSSceneLab *s=owner();assert(ss_scene_lab_set(s,1,0));wait_entered();for(int i=2;i<=1000;i++)assert(ss_scene_lab_set(s,i,0.5));atomic_store(&released,1);settle(s);assert(s->accepted.force==1000&&s->accepted_revision==1000);
 /* Hold accepted presentation while an obsolete completion crosses file epoch. */
 atomic_store(&entered,0);atomic_store(&released,0);assert(ss_scene_lab_set(s,17,0));wait_entered();pthread_mutex_lock(&s->mutex);s->minimum_revision=s->requested_revision+1;pthread_mutex_unlock(&s->mutex);atomic_store(&released,1);
 for(int i=0;i<5000;i++){pthread_mutex_lock(&s->mutex);bool ready=s->ready;pthread_mutex_unlock(&s->mutex);if(ready)break;pause_tick();}
 ss_scene_lab_poll(s);assert(s->accepted.force==1000);assert(ss_scene_lab_set(s,42,0));settle(s);assert(s->accepted.force==42);ss_scene_lab_destroy(s);
 s=owner();s->requested_scene.vibration=true;assert(ss_scene_lab_set(s,1,0));wait_entered();ss_scene_lab_destroy(s);
 puts("PASS: three allocation refusals, thread-submit refusal, 1000-command coalescing, held result/epoch rejection, recovery, in-flight vibration cancellation/join");return 0;
}
