#include "../src/beam_lab/lab.h"
#include "../src/plastic_frame/lab.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"member-loss UI %d %s\n",__LINE__,#x);exit(1);}}while(0)
static void settle(SSPlasticFrameLab *s){for(unsigned i=0;i<20000;i++){ss_pf_poll(s);if(s->settled_revision==s->requested_revision)return;struct timespec t={0,1000000};nanosleep(&t,NULL);}CHECK(false);}
int main(void){SSLab *lab=calloc(1,sizeof(*lab));CHECK(lab&&ss_lab_init(lab));CHECK(ss_lab_select(lab,20));CHECK(ss_lab_scene_open(lab,SS_GUI_SOURCE_ROOT "/examples/redundant_frame_authored_failure.json"));SSPlasticFrameLab *s=lab->plastic_frame;settle(s);CHECK(s->doc.failure&&!s->accepted.failure_reached);SDL_Event e={0};e.type=SDL_MOUSEBUTTONDOWN;e.button.button=SDL_BUTTON_LEFT;e.button.x=1055;e.button.y=225;CHECK(ss_pf_event(s,&e,1400,900));
 for(unsigned i=1;i<=20;i++){e.type=SDL_MOUSEMOTION;e.motion.x=1055+285*i/20;e.motion.y=225;CHECK(ss_pf_event(s,&e,1400,900));settle(s);CHECK(s->slider);CHECK(!s->error[0]);CHECK(s->accepted.failure_reached==(s->accepted_factor>=.5));}CHECK(s->accepted.member_failed[3]&&s->accepted.event_dissipation_j>0);CHECK(s->published>15);CHECK(s->accepted.state.residual_n<1e-5);CHECK(ss_pf_request(s,0,false));settle(s);CHECK(s->accepted.failure_reached&&s->accepted.member_failed[3]);
 char dir[]="/tmp/ss-redundant-ui-XXXXXX";CHECK(mkdtemp(dir));char path[4096];snprintf(path,sizeof(path),"%s/copy.json",dir);CHECK(ss_pf_save(s,path));CHECK(ss_lab_scene_open(lab,path));s=lab->plastic_frame;settle(s);CHECK(s->doc.failure&&!s->accepted.failure_reached&&lab->selected_preset==20);CHECK(ss_pf_request(s,1,false));settle(s);CHECK(s->accepted.failure_reached);CHECK(ss_pf_request(s,0,true));settle(s);CHECK(!s->accepted.failure_reached&&!s->accepted.member_failed[3]);CHECK(!ss_lab_scene_open(lab,"/nonexistent-failure.json"));CHECK(lab->plastic_frame==s);CHECK(ss_lab_select(lab,11));CHECK(!lab->plastic_frame->doc.failure);ss_lab_destroy(lab);free(lab);unlink(path);rmdir(dir);printf("PASS redundant-frame UI %u checks\n",checks);return 0;}
