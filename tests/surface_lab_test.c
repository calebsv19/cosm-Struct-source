#include "../src/scene_lab/lab.h"
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"scene line%d: %s\n",__LINE__,#x);exit(1);}}while(0)
static void wait_for(SSSceneLab *s){for(unsigned i=0;i<5000&&s->accepted_revision!=s->requested_revision;i++){ss_scene_lab_poll(s);SDL_Delay(1);}CHECK(s->accepted_revision==s->requested_revision);CHECK(!s->error[0]);}
int main(int argc,char **argv){CHECK(argc==3);SSSceneLab *s=ss_scene_lab_create();CHECK(s);CHECK(ss_scene_lab_open(s,argv[1]));wait_for(s);CHECK(s->accepted.max_stress>0);CHECK(s->accepted.surface && s->accepted_scene.model.panel_count==1);
 SDL_Event e={0};e.type=SDL_MOUSEBUTTONDOWN;e.button.button=SDL_BUTTON_LEFT;e.button.x=1400-345;e.button.y=345;CHECK(ss_scene_lab_event(s,&e,1400));CHECK(s->slider==2);unsigned old=s->published;
 for(unsigned i=0;i<150;i++){e.type=SDL_MOUSEMOTION;e.motion.x=1400-345+(int)(285*i/149);CHECK(ss_scene_lab_event(s,&e,1400));SDL_Delay(2);ss_scene_lab_poll(s);}CHECK(s->published>old+10);CHECK(s->slider==2);wait_for(s);CHECK(s->accepted.position==1);e.type=SDL_MOUSEBUTTONUP;CHECK(ss_scene_lab_event(s,&e,1400));CHECK(!s->slider);
 SSSceneResult *before=malloc(sizeof(*before));CHECK(before);*before=s->accepted;CHECK(!ss_scene_lab_open(s,"/missing/scene.json"));CHECK(!memcmp(before,&s->accepted,sizeof(*before)));CHECK(!ss_scene_lab_set(s,NAN,0));CHECK(!ss_scene_lab_set(s,1,2));CHECK(!memcmp(before,&s->accepted,sizeof(*before)));
 char saved[4096];snprintf(saved,sizeof(saved),"%s/saved.json",argv[2]);CHECK(ss_scene_lab_save(s,saved));CHECK(!ss_scene_lab_save(s,saved));CHECK(ss_scene_lab_open(s,saved));wait_for(s);CHECK(s->accepted.position==1&&s->accepted.force==200);CHECK(ss_scene_lab_open(s,s->path));wait_for(s);CHECK(s->path[0]);
 CHECK(ss_scene_lab_set_xy(s,400,.5,.7));wait_for(s);CHECK(s->accepted.max_displacement>0 && s->accepted.position_y==.7);cJSON *read=ss_scene_lab_readback(s);CHECK(read);cJSON_Delete(read);
 e.type=SDL_MOUSEBUTTONDOWN;e.button.x=1400-345;e.button.y=435;CHECK(ss_scene_lab_event(s,&e,1400));CHECK(s->slider==3);
 for(unsigned i=0;i<150;i++){e.type=SDL_MOUSEMOTION;e.motion.x=1400-345+(int)(285*i/149);CHECK(ss_scene_lab_event(s,&e,1400));SDL_Delay(2);ss_scene_lab_poll(s);}wait_for(s);CHECK(s->accepted.position_y==1);e.type=SDL_MOUSEBUTTONUP;CHECK(ss_scene_lab_event(s,&e,1400));
 e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_SPACE;CHECK(ss_scene_lab_event(s,&e,1400));for(unsigned i=0;i<41;i++){ss_scene_lab_poll(s);ss_scene_lab_advance(s,.1);SDL_Delay(1);}wait_for(s);CHECK(!s->sweeping&&s->accepted.position==1);
 free(before);ss_scene_lab_destroy(s);printf("Scene controller PASS %u checks: held live publication, exact endpoint, open/refusal preservation, bounded input, save conflict/reopen/reload and sweep\n",checks);return 0;}
