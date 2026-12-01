#include "../src/beam_lab/lab.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
void ss_test_yield_region_controller(void);
void ss_test_cyclic_frame_controller(void);
void ss_test_static_stability_history(void);
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static void near(double x,double y,double tolerance){CHECK(isfinite(x)&&fabs(x-y)<=tolerance+1e-8*fabs(y));}
static void wait_for(SSLab *lab){for(unsigned i=0;i<5000&&lab->accepted_revision!=lab->requested_revision;i++){ss_lab_poll(lab);SDL_Delay(1);}CHECK(lab->accepted_revision==lab->requested_revision);}
int main(void){
 ss_test_yield_region_controller();
 ss_test_cyclic_frame_controller();
 ss_test_static_stability_history();
 SSLabPresetList list=ss_lab_preset_list(900,80,0);CHECK(list.maximum>0);CHECK(ss_lab_preset_hit(list,141,80)==0);
 list=ss_lab_preset_list(900,80,112);CHECK(ss_lab_preset_hit(list,141,80)==2);CHECK(ss_lab_preset_hit(list,139,80)==-1);
 near(ss_lab_preset_thumb(list,100000),list.maximum,1e-12);near(ss_lab_preset_thumb(list,-100),0,1e-12);
 list=ss_lab_preset_list(900,7,10000);CHECK(list.maximum==0&&list.scroll==0);CHECK(ss_lab_preset_hit(list,140+6*56+10,7)==6);
 SSLabSolution solution;unsigned cases=0;
 for(unsigned support=0;support<3;support++)for(unsigned position=1;position<=19;position++)for(unsigned force=0;force<=4;force++){
  SSLabParameters p={support,1250.*force,position/20.,20,0,false,0,{0}};CHECK(ss_lab_solve(p,&solution));cases++;
  double a=2*p.position,b=2-a,I=0;for(size_t f=0;f<16;f++)I+=solution.model.fiber_area_m2[f]*pow(solution.model.fiber_y_m[f],2);double EI=2e11*I;
  double v=support==0?-p.load_n*a*a*a/(3*EI):support==1?-p.load_n*a*a*b*b/(3*EI*2):-p.load_n*a*a*a*b*b*b/(3*EI*8);
  near(solution.result.displacement[4],v,1e-12);
  near(solution.result.displacement[7],support?0:-p.load_n*a*a*(6-a)/(6*EI),1e-12);
  near(solution.result.reaction[1]+solution.result.reaction[7],p.load_n,1e-6);
  near(solution.result.reaction[2]+solution.result.reaction[8]+2*solution.result.reaction[7],p.load_n*a,1e-6);
  for(size_t point=0;point<64;point++)CHECK(solution.result.material[point].accumulated_plastic_strain==0);
 }
 /* Independent superposition references: uniform thermal expansion and exact
  * Euler-Bernoulli curvature from the imposed linear fiber temperature. */
 unsigned thermal_cases=0;
 for(unsigned support=0;support<3;support++)for(unsigned pos=1;pos<=19;pos+=3)for(unsigned force=0;force<3;force++)for(int mean=-10;mean<=50;mean+=30)for(int gradient=-40;gradient<=40;gradient+=40){
  SSLabParameters p={support,2500.*force,pos/20.,mean,gradient,false,0,{0}};CHECK(ss_lab_solve(p,&solution));thermal_cases++;
  double a=2*p.position,b=2-a,I=0;for(unsigned f=0;f<16;f++)I+=.005/16*pow(.1*((f+.5)/16-.5),2);
  double k=-12e-6*gradient/.1,vm=support==0?-p.load_n*a*a*a/(3*2e11*I):support==1?-p.load_n*a*a*b*b/(6*2e11*I):-p.load_n*a*a*a*b*b*b/(24*2e11*I);
  near(solution.result.displacement[4],vm+(support==0?k*a*a/2:support==1?k*a*(a-2)/2:0),1e-11);
  near(solution.result.displacement[6],support==2?0:12e-6*(mean-20)*2,1e-11);
  near(solution.result.displacement[7],support?0:-p.load_n*a*a*(6-a)/(6*2e11*I)+k*2,1e-11);
  near(solution.result.reaction[0],support==2?2e11*.005*12e-6*(mean-20):0,1e-5);
  near(solution.result.reaction[1]+solution.result.reaction[7],p.load_n,1e-5);
  for(unsigned point=0;point<64;point++){
   unsigned f=point%16;double temp=273.15+mean+gradient*.1*((f+.5)/16-.5)/.1;
   near(solution.result.temperature_k[point],temp,1e-10);near(solution.result.thermal_strain[point],12e-6*(temp-293.15),1e-12);CHECK(solution.result.material[point].accumulated_plastic_strain==0);
  }
 }
 CHECK(!ss_lab_solve((SSLabParameters){0,1000,.5,NAN,0,false,0,{0}},&solution));CHECK(!ss_lab_solve((SSLabParameters){0,1000,.5,51,0,false,0,{0}},&solution));CHECK(!ss_lab_solve((SSLabParameters){0,1000,.5,20,41,false,0,{0}},&solution));
 CHECK(!ss_lab_solve((SSLabParameters){0,NAN,.5,20,0,false,0,{0}},&solution));CHECK(!ss_lab_solve((SSLabParameters){0,5001,.5,20,0,false,0,{0}},&solution));CHECK(!ss_lab_solve((SSLabParameters){0,1000,0,20,0,false,0,{0}},&solution));
 SSLab lab;CHECK(ss_lab_init(&lab));CHECK(lab.browser);CHECK(ss_lab_select(&lab,0));wait_for(&lab);CoreStructuralFiberBeamResult accepted=lab.view.history->result[0];
 SSLabSolution stale={0};stale.revision=lab.accepted_revision;stale.ok=true;CHECK(ss_lab_set(&lab,2500,.77));CHECK(!ss_lab_accept(&lab,&stale));CHECK(!memcmp(&accepted,&lab.view.history->result[0],sizeof(accepted)));wait_for(&lab);
 accepted=lab.view.history->result[0];SSLabSolution failed={0};failed.revision=lab.requested_revision;snprintf(failed.error,sizeof(failed.error),"Injected candidate refusal");CHECK(!ss_lab_accept(&lab,&failed));CHECK(!memcmp(&accepted,&lab.view.history->result[0],sizeof(accepted)));CHECK(strstr(lab.error,"refusal"));
 for(unsigned i=0;i<500;i++)CHECK(ss_lab_set(&lab,(double)(i%5001),.05+.9*((i%100)/100.)));
 CHECK(ss_lab_set(&lab,3000,.77));wait_for(&lab);CHECK(lab.accepted.load_n==3000&&lab.accepted.position==.77);
 accepted=lab.view.history->result[0];SSLabParameters before=lab.requested;CHECK(!ss_lab_set(&lab,-1,.5));CHECK(!memcmp(&before,&lab.requested,sizeof(before)));CHECK(!memcmp(&accepted,&lab.view.history->result[0],sizeof(accepted)));
 SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_r;CHECK(ss_lab_event(&lab,&e));wait_for(&lab);CHECK(lab.accepted.load_n==1000&&lab.accepted.position==.5);
 e.key.keysym.sym=SDLK_SPACE;CHECK(ss_lab_event(&lab,&e));CHECK(lab.ramping);for(unsigned i=0;i<40;i++)ss_lab_advance(&lab,.1);wait_for(&lab);near(lab.accepted.load_n,1000,1e-8);CHECK(!lab.ramping);
 /* A completed older request in the current experiment must publish while
  * newer input is pending. Truly old/preset/reset results must still refuse. */
 CHECK(ss_lab_set(&lab,1200,.5));SSLabSolution middle={0};CHECK(ss_lab_solve(lab.requested,&middle));middle.revision=lab.requested_revision;
 CHECK(ss_lab_set(&lab,1300,.5));CHECK(ss_lab_accept(&lab,&middle));CHECK(lab.accepted.load_n==1200);wait_for(&lab);
 ss_lab_reset(&lab);CHECK(!ss_lab_accept(&lab,&middle));wait_for(&lab);
 CHECK(ss_lab_temperature(&lab,45,30));wait_for(&lab);CHECK(lab.accepted.temperature_c==45&&lab.accepted.gradient_k==30);
 before=lab.requested;CHECK(!ss_lab_temperature(&lab,NAN,0));CHECK(!ss_lab_temperature(&lab,20,41));CHECK(!memcmp(&before,&lab.requested,sizeof(before)));
 CHECK(ss_lab_temperature(&lab,20,0));wait_for(&lab);near(lab.view.history->result[0].thermal_strain[0],0,1e-14);
 e.key.keysym.sym=SDLK_p;CHECK(ss_lab_event(&lab,&e));CHECK(lab.browser);
 for(unsigned i=3;i<6;i++){CHECK(ss_lab_select(&lab,i));CHECK(lab.history_mode&&!lab.browser&&lab.view.history->count==10);cJSON *read=ss_lab_readback(&lab);CHECK(read);cJSON_Delete(read);}
 CHECK(ss_lab_select(&lab,1));wait_for(&lab);lab.view.width=1400;lab.view.height=900;
 e=(SDL_Event){0};e.type=SDL_MOUSEBUTTONDOWN;e.button.button=SDL_BUTTON_LEFT;e.button.x=1400-345+171;e.button.y=225;CHECK(ss_lab_event(&lab,&e));CHECK(lab.slider==1);
 e.type=SDL_MOUSEBUTTONUP;CHECK(ss_lab_event(&lab,&e));CHECK(!lab.slider);wait_for(&lab);near(lab.accepted.load_n,3000,1e-9);
 CHECK(!ss_lab_select(&lab,SS_LAB_PRESETS));/* A final refused command must expose an unpolled accepted plastic prefix. */
 CHECK(ss_lab_select(&lab,6));wait_for(&lab);uint64_t prefix_step=lab.view.history->result[0].step;
 SSLabParameters peak=lab.requested;peak.load_n=32000;uint64_t accepted_prefix=ss_lab_worker_request(&lab.worker,peak);CHECK(accepted_prefix);
 peak.temperature_c=201;lab.requested_revision=ss_lab_worker_request(&lab.worker,peak);CHECK(lab.requested_revision);
 for(unsigned n=0;n<5000;n++){pthread_mutex_lock(&lab.worker.mutex);bool terminal=lab.worker.ready&&lab.worker.completed.revision==lab.requested_revision;pthread_mutex_unlock(&lab.worker.mutex);if(terminal)break;SDL_Delay(1);}
 ss_lab_poll(&lab);CHECK(lab.accepted_revision==accepted_prefix&&lab.settled_revision==lab.requested_revision);CHECK(lab.error[0]&&lab.refused==1&&lab.peak_load==32000);CHECK(lab.view.history->result[0].step==prefix_step+1);
 ss_lab_destroy(&lab);CHECK(!lab.worker.started);
 printf("Beam lab PASS %u checks; %u independent analytical equilibria; 500 coalesced updates; stale completion, ramp, presets and teardown\n",checks,cases);printf("Thermal analytical cases %u; intermediate publication, reset epochs, cooling and invalid-temperature atomicity PASS\n",thermal_cases);return 0;
}
