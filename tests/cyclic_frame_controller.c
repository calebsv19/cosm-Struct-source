#define _DARWIN_C_SOURCE 1
#define _POSIX_C_SOURCE 200809L
#include "../src/beam_lab/lab.h"
#include "../src/plastic_frame/lab.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"cyclic controller %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static void settle(SSPlasticFrameLab *s){for(unsigned i=0;i<10000;i++){ss_pf_poll(s);if(s->accepted_revision&&s->settled_revision==s->requested_revision)return;SDL_Delay(1);}CHECK(false);}
void ss_test_cyclic_frame_controller(void){
 SSLab lab;CHECK(ss_lab_init(&lab));CHECK(ss_lab_select(&lab,28));CHECK(lab.selected_preset==28);SSPlasticFrameLab *s=lab.plastic_frame;settle(s);CHECK(s->doc.minimum==-1&&s->accepted_factor==0);
 const double levels[]={0,1,0,-1,0,1,0};double first_p=0,first_q=0,last_D=0;
 for(unsigned leg=1;leg<7;leg++){
  for(unsigned i=1;i<=6;i++)CHECK(ss_pf_request(s,levels[leg-1]+(levels[leg]-levels[leg-1])*i/6,false));settle(s);
  CHECK(s->accepted_factor==levels[leg]);CHECK(s->accepted.state.dissipation_j>=last_D-1e-10);last_D=s->accepted.state.dissipation_j;
  if(leg==1){first_p=s->accepted.state.material[15].plastic_strain;first_q=s->accepted.state.material[15].accumulated_plastic_strain;CHECK(first_p<0);}
  if(leg==3){CHECK(s->accepted.state.material[15].plastic_strain>0);CHECK(s->accepted.state.material[15].accumulated_plastic_strain>first_q);}
 }
 CHECK(s->refused==0);CHECK(s->accepted.state.displacement[25]>.00019&&s->accepted.state.displacement[25]<.00022);
 CoreStructuralPlasticFrameResult accepted=s->accepted;uint64_t revision=s->requested_revision;CHECK(!ss_pf_request(s,-1.01,false));CHECK(!ss_pf_request(s,1.01,false));CHECK(s->requested_revision==revision);CHECK(!memcmp(&accepted,&s->accepted,sizeof(accepted)));
 // Held slider movement traverses both signed endpoints; release has no jump.
 SDL_Event e={0};e.type=SDL_MOUSEBUTTONDOWN;e.button.button=SDL_BUTTON_LEFT;e.button.x=1055;e.button.y=225;CHECK(ss_pf_event(s,&e,1400,900));settle(s);CHECK(s->slider&&s->accepted_factor==-1);
 e.type=SDL_MOUSEMOTION;e.motion.x=1340;e.motion.y=225;CHECK(ss_pf_event(s,&e,1400,900));settle(s);CHECK(s->slider&&s->accepted_factor==1);e.type=SDL_MOUSEBUTTONUP;e.button.button=SDL_BUTTON_LEFT;e.button.x=1340;e.button.y=225;CHECK(ss_pf_event(s,&e,1400,900));settle(s);CHECK(!s->slider&&s->accepted_factor==1);
 // Duplicate lower bounds refuse without publishing any decoded destination.
 cJSON *bad=cJSON_Duplicate(s->document,true),*controls=cJSON_GetObjectItemCaseSensitive(bad,"controls");cJSON_AddNumberToObject(controls,"minimum_load_factor",-.5);
 SSPlasticFrameDocument *out=malloc(sizeof(*out)),*before=malloc(sizeof(*before));CHECK(out&&before);memset(out,0x5a,sizeof(*out));memcpy(before,out,sizeof(*out));CoreStructuralDiagnostic d={0};CHECK(!ss_pf_decode(bad,out,&d));CHECK(!memcmp(before,out,sizeof(*out)));free(out);free(before);cJSON_Delete(bad);
 // Save a negative accepted setup; Open reconstructs virgin state at that load.
 CHECK(ss_pf_request(s,-.25,false));settle(s);char dir[]="/private/tmp/ss-cyclic-save-XXXXXX";CHECK(mkdtemp(dir));char path[256];snprintf(path,sizeof(path),"%s/negative.json",dir);CHECK(ss_pf_save(s,path));CHECK(!ss_pf_save(s,path));CHECK(ss_pf_open(&lab,path));s=lab.plastic_frame;settle(s);CHECK(s->doc.minimum==-1&&s->accepted_factor==-.25);CHECK(s->accepted.state.material[15].accumulated_plastic_strain==0);CHECK(fabs(s->accepted.state.displacement[25]+.0034375)<1e-10);
 CHECK(ss_pf_request(s,0,true));settle(s);CHECK(s->accepted_factor==0&&s->accepted.state.displacement[25]==0);CHECK(unlink(path)==0);CHECK(rmdir(dir)==0);ss_lab_destroy(&lab);printf("Cyclic frame controller PASS %u checks; signed drag, reversal history, refused bounds, Save Copy and virgin reset\n",checks);
}
