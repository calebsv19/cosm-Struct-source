#include "../src/beam_lab/lab.h"
#include "../src/softening_beam/lab.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"soft beam UI %d %s\n",__LINE__,#x);exit(1);}}while(0)
int main(void){SSLab *lab=calloc(1,sizeof(*lab));CHECK(lab&&ss_lab_init(lab));lab->view.width=1280;lab->view.height=900;CHECK(ss_lab_select(lab,18));CHECK(lab->softening_beam_mode&&!lab->browser);SSSofteningBeamLab *s=lab->softening_beam;
 SDL_Event e={0};e.type=SDL_MOUSEBUTTONDOWN;e.button.button=SDL_BUTTON_LEFT;e.button.x=935;e.button.y=225;CHECK(ss_lab_event(lab,&e));CHECK(s->slider);
 for(unsigned i=1;i<=100;i++){e.type=SDL_MOUSEMOTION;e.motion.x=935+(int)(285*i/100.);e.motion.y=225;CHECK(ss_lab_event(lab,&e));CHECK(s->slider);CHECK(s->accepted.residual_n<1e-7);}
 e.type=SDL_MOUSEBUTTONUP;e.button.button=SDL_BUTTON_LEFT;e.button.x=1220;e.button.y=225;CHECK(ss_lab_event(lab,&e));CHECK(!s->slider);CHECK(s->published>90&&s->accepted.moment_nm<.7*s->accepted.peak_moment_nm&&s->accepted.peak_damage>.9);CoreStructuralSofteningBeamResult before=s->accepted;CHECK(!ss_sb_set(s,.002));CHECK(!memcmp(&before,&s->accepted,sizeof(before)));CHECK(!ss_lab_scene_open(lab,"/nonexistent-softening-file"));CHECK(lab->softening_beam_mode&&lab->softening_beam==s);
 e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_u;CHECK(ss_lab_event(lab,&e));CHECK(fabs(s->accepted.moment_nm)<1e-6&&s->accepted.sag_m>0&&s->accepted.peak_damage==before.peak_damage);
 char dir[]="/tmp/ss-soft-beam-ui-XXXXXX";CHECK(mkdtemp(dir)!=NULL);char path[4096];snprintf(path,sizeof(path),"%s/copy.json",dir);CHECK(ss_sb_save(s,path));CHECK(!ss_sb_save(s,path));double sag=s->accepted.sag_m;CHECK(ss_lab_scene_open(lab,path));s=lab->softening_beam;CHECK(fabs(s->accepted.sag_m-sag)<1e-12);CHECK(s->accepted.peak_damage==0);unlink(path);rmdir(dir);
 CHECK(ss_sb_reset(s));CHECK(s->accepted.sag_m==0&&s->accepted.peak_damage==0);s->ramping=true;s->start=0;s->seconds=0;for(unsigned i=0;i<240;i++)ss_lab_advance(lab,1./60);ss_lab_advance(lab,.001);CHECK(!s->ramping&&s->accepted.sag_m==s->doc.maximum);CHECK(s->accepted.moment_nm<.7*s->accepted.peak_moment_nm);
 cJSON *j=ss_lab_readback(lab);CHECK(j&&cJSON_GetObjectItemCaseSensitive(j,"accepted"));cJSON_Delete(j);e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_p;CHECK(ss_lab_event(lab,&e));CHECK(lab->browser);CHECK(ss_lab_select(lab,0));CHECK(!lab->softening_beam_mode);ss_lab_destroy(lab);free(lab);printf("PASS controlled softening beam UI %u checks\n",checks);return 0;}
