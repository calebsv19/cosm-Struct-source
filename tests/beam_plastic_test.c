#include "../src/beam_lab/plastic.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"plastic line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static SSLabParameters parameters(double force,uint64_t epoch){return (SSLabParameters){0,force,.5,20,0,true,epoch,{0}};}
static void wait_for(SSLab *lab){for(unsigned i=0;i<5000&&lab->accepted_revision!=lab->requested_revision;i++){ss_lab_poll(lab);SDL_Delay(1);}CHECK(lab->accepted_revision==lab->requested_revision);CHECK(!lab->error[0]);}
int main(int argc,char **argv){
 SSLabPlastic s={0};SSLabSolution out={0};SSBeamHistory *history=calloc(1,sizeof(*history));CHECK(history);double peakq=0,peakv=0;
 for(unsigned cycle=0;cycle<2;cycle++)for(unsigned tick=0;tick<=14;tick++){
  double load=tick<=7?tick*(32000./7):(14-tick)*(32000./7);if(!ss_lab_plastic_step(&s,parameters(load,1),64,&out)){fprintf(stderr,"load %.0f step %u: %s\n",load,tick,out.error);return 1;}CHECK(out.ok);
  CHECK(out.result.step==cycle*15+tick+1);CHECK(out.result.residual_n<1e-5&&out.result.residual_nm<1e-5);
  double q=0;for(unsigned p=0;p<64;p++)q=fmax(q,out.result.material[p].accumulated_plastic_strain);
  CHECK(q+1e-12>=peakq);peakq=q;if(tick==7)peakv=out.result.displacement[4];
  if(tick==14){CHECK(q>1e-5);CHECK(out.result.displacement[4]<-1e-5);CHECK(fabs(out.result.displacement[4])<fabs(peakv));CHECK(out.result.dissipation_j>0);}
  if(argc>1&&!strcmp(argv[1],"--probe")){history->model=out.model;history->law=out.law;history->thermal=true;history->count=1;history->result[0]=out.result;cJSON *row=ss_beam_result_json(history,0);char *bytes=cJSON_PrintUnformatted(row);puts(bytes);free(bytes);cJSON_Delete(row);}
 }
 /* Qualify fine drags and rapid reversals within the delivered envelope. */
 unsigned commands=0,seed=12345;
 for(unsigned path=0;path<20;path++)for(unsigned i=0;i<600;i++){
  double t=(i<=300?i:600-i)/300.;double force=path<10?32000*pow(t,1+path*.1):32000*(double)((seed=1664525*seed+1013904223u)%10001)/10000;
  CHECK(ss_lab_plastic_step(&s,parameters(force,path+10),64,&out));commands++;
 }
 CoreStructuralFiberBeamResult before=s.accepted;SSLabSolution prior=out;
 CHECK(!ss_lab_plastic_step(&s,parameters(40001,29),64,&out));CHECK(!memcmp(&before,&s.accepted,sizeof(before)));CHECK(!memcmp(&prior.result,&out.result,sizeof(out.result)));
 CHECK(!ss_lab_plastic_step(&s,parameters(32000,29),1,&out));CHECK(!memcmp(&before,&s.accepted,sizeof(before)));CoreStructuralFiberBeamResult actual;CoreStructuralDiagnostic diagnostic;CHECK(core_structural_fiber_beam_read(s.owner,&actual,&diagnostic)==CORE_STRUCTURAL_OK);CHECK(!memcmp(&before,&actual,sizeof(before)));
 CHECK(ss_lab_plastic_step(&s,parameters(0,2),64,&out));CHECK(out.result.step==1&&out.result.displacement[4]==0&&out.result.dissipation_j==0);ss_lab_plastic_destroy(&s);free(history);
 SSLab lab;CHECK(ss_lab_init(&lab));CHECK(ss_lab_select(&lab,6));wait_for(&lab);CHECK(lab.accepted.plastic&&lab.accepted.load_n==0);
 /* Queue a peak and immediate unload before polling: the worker must commit
  * both, even when only the final completion is drawn. */
 CHECK(ss_lab_set(&lab,32000,.5));uint64_t peak_revision=lab.requested_revision;CHECK(ss_lab_set(&lab,0,.5));wait_for(&lab);CHECK(lab.peak_load==32000);CHECK(lab.view.history->result[0].displacement[4]<-1e-5);CHECK(lab.view.history->result[0].step>=3);
 SSLabSolution stale={.revision=peak_revision,.ok=true};ss_lab_reset(&lab);CHECK(!ss_lab_accept(&lab,&stale));wait_for(&lab);CHECK(lab.view.history->result[0].dissipation_j==0&&lab.view.history->result[0].displacement[4]==0);
 CHECK(!ss_lab_set(&lab,1000,.6));CHECK(ss_lab_temperature(&lab,30,0));CHECK(ss_lab_set(&lab,32000,.5));ss_lab_unload(&lab);wait_for(&lab);
 for(unsigned i=0;i<50&&lab.ramping;i++){ss_lab_poll(&lab);ss_lab_advance(&lab,.1);SDL_Delay(1);}wait_for(&lab);CHECK(!lab.ramping&&lab.accepted.load_n==0&&lab.view.history->result[0].displacement[4]<-1e-5);
 CHECK(ss_lab_select(&lab,0));wait_for(&lab);CHECK(!lab.accepted.plastic&&lab.accepted.load_n==1000);ss_lab_destroy(&lab);
 /* Bounded admission fixture, intentionally no consumer: an unconsumed peak
  * cannot disappear when all 128 command slots are occupied. */
 SSLabWorker w={0};CHECK(!pthread_mutex_init(&w.mutex,NULL));CHECK(!pthread_cond_init(&w.changed,NULL));w.started=true;
 for(unsigned i=0;i<128;i++)CHECK(ss_lab_worker_request(&w,parameters(i==63?32000:0,8))!=0);
 CHECK(ss_lab_worker_request(&w,parameters(1234,8))==0);CHECK(w.revision==128&&w.queue[63].load_n==32000);CHECK(ss_lab_worker_request(&w,parameters(0,9))==129);CHECK(w.count==1);pthread_cond_destroy(&w.changed);pthread_mutex_destroy(&w.mutex);
 if(argc==1)printf("Live plastic PASS %u checks; 30 ordered equilibria, peak retention, rollback, reset epochs, unload and queue bounds\n",checks);if(argc==1)printf("Fine drag/reversal admission: %u commands across20 paths PASS\n",commands);
 return 0;
}
