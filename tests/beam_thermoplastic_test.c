#include "../src/beam_lab/plastic.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"thermoplastic line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static double qmax(const CoreStructuralFiberBeamResult *r){double q=0;for(unsigned i=0;i<64;i++)q=fmax(q,r->material[i].accumulated_plastic_strain);return q;}
static void wait_for(SSLab *l){for(unsigned i=0;i<5000&&l->accepted_revision!=l->requested_revision;i++){ss_lab_poll(l);SDL_Delay(1);}CHECK(l->accepted_revision==l->requested_revision);CHECK(!l->error[0]);}
int main(void){
 SSLabPlastic s={0};SSLabSolution out={0};SSLabParameters p={2,0,.5,20,0,true,1,{0}};
 /* Independent fully restrained material return mapping: total strain is zero. */
 double ep[64]={0},q[64]={0};
 for(unsigned tick=0;tick<121;tick++){
  p.temperature_c=tick<=40?20+180*tick/40.:tick<=80?200-180*(tick-40)/40.:20-120*(tick-80)/40.;
  p.gradient_k=0;CHECK(ss_lab_plastic_step(&s,p,64,&out));
  for(unsigned i=0;i<64;i++){
   double strain=-12e-6*(p.temperature_c-20),trial=2e11*(strain-ep[i]),dq=fmax(0,(fabs(trial)-2.5e8-5e9*q[i])/2.05e11),sign=copysign(1,trial);ep[i]+=sign*dq;q[i]+=dq;
   CHECK(fabs(out.result.material[i].stress_pa-(trial-sign*2e11*dq))<.1);CHECK(fabs(out.result.material[i].plastic_strain-ep[i])<1e-11);CHECK(fabs(out.result.material[i].accumulated_plastic_strain-q[i])<1e-11);
  }
  for(unsigned i=0;i<9;i++)CHECK(fabs(out.result.displacement[i])<1e-11);
  if(tick==40)CHECK(qmax(&out.result)>1e-4);if(tick==80)CHECK(out.result.material[0].stress_pa>1e8&&qmax(&out.result)>1e-4);
 }
 ss_lab_plastic_destroy(&s);
 memset(ep,0,sizeof(ep));memset(q,0,sizeof(q));p.epoch=8;
 for(unsigned tick=0;tick<=120;tick++){
  p.temperature_c=150;p.gradient_k=tick<=40?4.*tick:tick<=80?160.-8.*(tick-40):-160.+4.*(tick-80);CHECK(ss_lab_plastic_step(&s,p,64,&out));
  for(unsigned i=0;i<64;i++){
   double strain=-12e-6*(130+p.gradient_k*out.model.fiber_y_m[i%16]/.1),trial=2e11*(strain-ep[i]),dq=fmax(0,(fabs(trial)-2.5e8-5e9*q[i])/2.05e11),sign=copysign(1,trial);ep[i]+=sign*dq;q[i]+=dq;
   CHECK(fabs(out.result.material[i].stress_pa-(trial-sign*2e11*dq))<.1);CHECK(fabs(out.result.material[i].plastic_strain-ep[i])<1e-11);CHECK(fabs(out.result.material[i].accumulated_plastic_strain-q[i])<1e-11);
  }
  for(unsigned i=0;i<9;i++)CHECK(fabs(out.result.displacement[i])<1e-11);
 }
 ss_lab_plastic_destroy(&s);
 /* Thermal-assisted bending: the same cold load remains elastic. */
 p=(SSLabParameters){2,12000,.5,20,0,true,2,{0}};CHECK(ss_lab_plastic_step(&s,p,64,&out));CHECK(qmax(&out.result)==0);double cold=out.result.displacement[4];
 for(unsigned i=0;i<=120;i++){p.temperature_c=20+180*i/120.;CHECK(ss_lab_plastic_step(&s,p,64,&out));}
 CHECK(qmax(&out.result)>1e-4);double hot=out.result.displacement[4];
 for(unsigned i=0;i<=120;i++){p.temperature_c=200-180*i/120.;CHECK(ss_lab_plastic_step(&s,p,64,&out));}
 for(unsigned i=0;i<=120;i++){p.load_n=12000*(1-i/120.);CHECK(ss_lab_plastic_step(&s,p,64,&out));}
 printf("Bending cold %.12g hot %.12g residual %.12g q %.12g\n",cold,hot,out.result.displacement[4],qmax(&out.result));CHECK(fabs(out.result.displacement[4])>1e-6);CHECK(out.result.dissipation_j>0);
 CoreStructuralFiberBeamResult before=s.accepted;SSLabSolution prior=out;p.temperature_c=201;CHECK(!ss_lab_plastic_step(&s,p,64,&out));CHECK(!memcmp(&before,&s.accepted,sizeof(before)));CHECK(!memcmp(&prior.result,&out.result,sizeof(before)));p.temperature_c=20;p.support=0;CHECK(!ss_lab_plastic_step(&s,p,64,&out));CHECK(!memcmp(&before,&s.accepted,sizeof(before)));ss_lab_plastic_destroy(&s);
 /* Free thermal expansion/curvature must remain stress free. */
 p=(SSLabParameters){0,0,.5,20,0,true,3,{0}};for(unsigned i=0;i<=120;i++){p.temperature_c=-100+300*i/120.;p.gradient_k=-40+80*i/120.;CHECK(ss_lab_plastic_step(&s,p,64,&out));CHECK(qmax(&out.result)==0);CHECK(fabs(out.result.displacement[7]+2*12e-6*p.gradient_k/.1)<1e-10);CHECK(fabs(out.result.displacement[6]-2*12e-6*(p.temperature_c-20))<1e-10);}ss_lab_plastic_destroy(&s);
 /* Arbitrary rapid reversals may hit the bounded global solver limits. Every
  * refusal must preserve the exact accepted owner and caller output. */
 unsigned admitted=0,refused=0,seed=56;
 for(unsigned support=0;support<=2;support+=2){
  for(unsigned i=0;i<3000;i++){
   seed=1664525*seed+1013904223u;double force=32000*(seed%1001)/1000.;seed=1664525*seed+1013904223u;double t=-100+300*(seed%1001)/1000.;seed=1664525*seed+1013904223u;double g=(support==2?160:40)*(2*(seed%1001)/1000.-1);
   p=(SSLabParameters){support,force,.5,t,g,true,100+support,{0}};CoreStructuralFiberBeamResult saved=s.accepted;SSLabSolution old=out;
   if(ss_lab_plastic_step(&s,p,64,&out))admitted++;else{refused++;CHECK(!memcmp(&saved,&s.accepted,sizeof(saved)));CHECK(!memcmp(&old.result,&out.result,sizeof(saved)));CoreStructuralFiberBeamResult read;CoreStructuralDiagnostic d;CHECK(core_structural_fiber_beam_read(s.owner,&read,&d)==CORE_STRUCTURAL_OK);CHECK(!memcmp(&saved,&read,sizeof(saved)));}
  }ss_lab_plastic_destroy(&s);
 }
 printf("Rapid combined reversals: %u converged, %u atomic bounded refusals\n",admitted,refused);CHECK(admitted>0&&refused>0);
 SSLab lab;CHECK(ss_lab_init(&lab));CHECK(ss_lab_select(&lab,7));wait_for(&lab);CHECK(lab.accepted.support==2&&lab.accepted.plastic);
 CHECK(ss_lab_set(&lab,12000,.5));CHECK(ss_lab_temperature(&lab,200,0));CHECK(ss_lab_temperature(&lab,20,0));CHECK(ss_lab_set(&lab,0,.5));wait_for(&lab);CHECK(qmax(&lab.view.history->result[0])>1e-4);CHECK(fabs(lab.view.history->result[0].displacement[4])>1e-6);
 /* A rejected final command settles without replacing the accepted state. */
 SSLabParameters bad=lab.requested;bad.temperature_c=201;lab.requested_revision=ss_lab_worker_request(&lab.worker,bad);for(unsigned i=0;i<5000&&lab.settled_revision!=lab.requested_revision;i++){ss_lab_poll(&lab);SDL_Delay(1);}CHECK(lab.settled_revision==lab.requested_revision&&lab.error[0]&&lab.refused==1);ss_lab_unload(&lab);ss_lab_advance(&lab,.1);wait_for(&lab);lab.ramping=false;CHECK(lab.refused==1&&lab.refusal[0]);
 bad=lab.requested;bad.temperature_c=201;CHECK(ss_lab_worker_request(&lab.worker,bad));CHECK(ss_lab_set(&lab,0,.5));wait_for(&lab);CHECK(lab.refused==2&&lab.refusal[0]);
 lab.view.width=1400;lab.view.height=900;SDL_Event drag={0};drag.type=SDL_MOUSEBUTTONDOWN;drag.button.button=SDL_BUTTON_LEFT;drag.button.x=1400-345+142;drag.button.y=435;CHECK(ss_lab_event(&lab,&drag));CHECK(lab.slider==4);drag.type=SDL_MOUSEMOTION;drag.motion.x=1400-345+285;CHECK(ss_lab_event(&lab,&drag));wait_for(&lab);CHECK(lab.accepted.gradient_k==160);drag.type=SDL_MOUSEBUTTONUP;drag.button.button=SDL_BUTTON_LEFT;CHECK(ss_lab_event(&lab,&drag));
 CHECK(ss_lab_temperature(&lab,160,80));ss_lab_unload(&lab);wait_for(&lab);for(unsigned i=0;i<50&&lab.ramping;i++){ss_lab_advance(&lab,.1);wait_for(&lab);}CHECK(!lab.ramping&&lab.accepted.temperature_c==160&&lab.accepted.gradient_k==80);
 SDL_Event key={0};key.type=SDL_KEYDOWN;key.key.keysym.sym=SDLK_c;CHECK(ss_lab_event(&lab,&key));for(unsigned i=0;i<50&&lab.ramping;i++){ss_lab_advance(&lab,.1);wait_for(&lab);}CHECK(!lab.ramping&&lab.accepted.temperature_c==20&&lab.accepted.gradient_k==0);CHECK(qmax(&lab.view.history->result[0])>0);
 ss_lab_reset(&lab);wait_for(&lab);CHECK(qmax(&lab.view.history->result[0])==0&&lab.view.history->result[0].dissipation_j==0);CHECK(!ss_lab_temperature(&lab,NAN,0));CHECK(!ss_lab_temperature(&lab,20,161));ss_lab_destroy(&lab);
 printf("Thermoplastic PASS %u checks: independent restrained thermal return, free expansion / curvature, thermal-assisted residual bow, ordered heat/cool/unload, cooling without reset, admission rollback\n",checks);return 0;
}
