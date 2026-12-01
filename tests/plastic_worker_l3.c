#define _POSIX_C_SOURCE 200809L
#include "../src/plastic_frame/lab.h"
#include "../src/beam_lab/lab.h"
#include <assert.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
static SSPlasticFrameLab *watched;
static atomic_int hold,entered,released,fail_create,fail_step,step_calls;
static void tick(void){struct timespec t={0,1000000};nanosleep(&t,NULL);}
static int unlock_gate(pthread_mutex_t *m){int rc=pthread_mutex_unlock(m);if(watched&&m==&watched->mutex&&pthread_equal(pthread_self(),watched->thread)&&atomic_exchange(&hold,0)){atomic_store(&entered,1);while(!atomic_load(&released))tick();}return rc;}
static CoreStructuralStatus create_fault(const CoreStructuralPlasticFrameModel *m,CoreStructuralPlasticFrame **o,CoreStructuralDiagnostic *d){if(atomic_load(&fail_create)){d->status=CORE_STRUCTURAL_ALLOCATION_FAILED;snprintf(d->message,sizeof(d->message),"allocation injection");return d->status;}return core_structural_plastic_frame_create(m,o,d);}
static CoreStructuralStatus motion_fault(CoreStructuralFrameMotion *m,uint64_t t,CoreStructuralFiberBeamCancel c,void *x,CoreStructuralFrameMotionState *s,CoreStructuralDiagnostic *d){int call=atomic_fetch_add(&step_calls,1)+1;if(call==atomic_load(&fail_step)){d->status=CORE_STRUCTURAL_ALLOCATION_FAILED;snprintf(d->message,sizeof(d->message),"tick allocation injection");return d->status;}return core_structural_frame_motion_step(m,t,c,x,s,d);}
static CoreStructuralStatus progressive_fault(CoreStructuralProgressiveFrame *m,uint64_t t,CoreStructuralFiberBeamCancel c,void *x,CoreStructuralProgressiveFrameState *s,CoreStructuralDiagnostic *d){int call=atomic_fetch_add(&step_calls,1)+1;if(call==atomic_load(&fail_step)){d->status=CORE_STRUCTURAL_ALLOCATION_FAILED;snprintf(d->message,sizeof(d->message),"progressive allocation injection");return d->status;}return core_structural_progressive_frame_step(m,t,c,x,s,d);}
#define pthread_mutex_unlock unlock_gate
#define core_structural_plastic_frame_create create_fault
#define core_structural_frame_motion_step motion_fault
#define core_structural_progressive_frame_step progressive_fault
#include "../src/plastic_frame/worker.c"
#undef core_structural_progressive_frame_step
#undef pthread_mutex_unlock
#undef core_structural_plastic_frame_create
#undef core_structural_frame_motion_step
static void settle(SSPlasticFrameLab *s){for(int i=0;i<10000;i++){ss_pf_poll(s);if(s->settled_revision==s->requested_revision)return;tick();}assert(!"frame settlement timeout");}
static void block(SSPlasticFrameLab *s){watched=s;atomic_store(&entered,0);atomic_store(&released,0);atomic_store(&hold,1);}
static void wait_block(void){for(int i=0;i<5000&&!atomic_load(&entered);i++)tick();assert(atomic_load(&entered));}
static void *destroy_owner(void *p){ss_pf_destroy(p);return NULL;}
int main(int argc,char **argv){assert(argc==4);SSLab *lab=calloc(1,sizeof(*lab));assert(lab);assert(ss_pf_open(lab,argv[1]));SSPlasticFrameLab *s=lab->plastic_frame;settle(s);uint64_t base=s->accepted.state.step;block(s);assert(ss_pf_request(s,.5,false));wait_block();for(int i=0;i<128;i++)assert(ss_pf_request(s,i%2?0:1,false));uint64_t revision=s->requested_revision;assert(!ss_pf_request(s,0,false)&&s->requested_revision==revision);atomic_store(&released,1);settle(s);assert(s->accepted.state.step==base+129&&s->accepted_factor==0&&s->peak_factor==1);
 /* A virgin replacement that cannot allocate leaves prior presentation intact. */
 CoreStructuralPlasticFrameResult *prior=malloc(sizeof(*prior));assert(prior);*prior=s->accepted;atomic_store(&fail_create,1);assert(ss_pf_request(s,0,true));settle(s);assert(s->error[0]&&s->accepted.state.step==prior->state.step);atomic_store(&fail_create,0);assert(ss_pf_request(s,0,true));settle(s);assert(!s->error[0]&&s->accepted.state.step==1&&s->peak_factor==0);free(prior);
 /* Reset drops pending old history, while an executing old result cannot publish. */
 block(s);assert(ss_pf_request(s,1,false));wait_block();for(int i=0;i<128;i++)assert(ss_pf_request(s,1,false));assert(ss_pf_request(s,0,true));atomic_store(&released,1);settle(s);assert(s->accepted.state.step==1&&s->accepted_factor==0);watched=NULL;ss_pf_destroy(s);lab->plastic_frame=NULL;
 assert(ss_pf_open(lab,argv[2]));s=lab->plastic_frame;settle(s);assert(ss_pf_request(s,1,false));settle(s);assert(s->accepted.failure_reached);uint64_t old_tick=s->motion.tick;atomic_store(&step_calls,0);atomic_store(&fail_step,4);assert(ss_pf_motion_request(s,8));settle(s);assert(s->error[0]&&s->refused==1&&s->motion.tick==old_tick+3);assert(s->accepted_revision==s->requested_revision);atomic_store(&fail_step,0);assert(ss_pf_motion_request(s,1));settle(s);assert(!s->error[0]&&s->motion.tick==old_tick+4);ss_pf_destroy(s);lab->plastic_frame=NULL;
 assert(ss_pf_open(lab,argv[3]));s=lab->plastic_frame;settle(s);assert(ss_pf_request(s,1,false));settle(s);assert(s->progressive.events);old_tick=s->motion.tick;atomic_store(&step_calls,0);atomic_store(&fail_step,4);assert(ss_pf_motion_request(s,8));settle(s);assert(s->error[0]&&s->motion.tick==old_tick+3&&s->accepted_revision==s->requested_revision);atomic_store(&fail_step,0);ss_pf_destroy(s);lab->plastic_frame=NULL;
 assert(ss_pf_open(lab,argv[1]));s=lab->plastic_frame;settle(s);block(s);assert(ss_pf_request(s,1,false));wait_block();for(int i=0;i<128;i++)assert(ss_pf_request(s,1,false));pthread_t closer;assert(!pthread_create(&closer,NULL,destroy_owner,s));for(;;){pthread_mutex_lock(&s->mutex);bool stopping=s->stopping;pthread_mutex_unlock(&s->mutex);if(stopping)break;tick();}atomic_store(&released,1);pthread_join(closer,NULL);watched=NULL;free(lab);puts("PASS real plastic FIFO128, exact accepted reversals/peak, allocation refusal/recovery, epoch reset, 3-of-8 motion/progressive prefixes after allocation failure, and full-queue shutdown");return 0;}
