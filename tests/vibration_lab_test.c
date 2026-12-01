#include "../src/scene_lab/lab.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"line%d: %s error=%s\n",__LINE__,#x,s->error);exit(1);}}while(0)
static void wait_for(SSSceneLab *s){for(unsigned i=0;i<60000&&s->accepted_revision!=s->requested_revision;i++){ss_scene_lab_poll(s);SDL_Delay(1);}CHECK(s->accepted_revision==s->requested_revision);CHECK(!s->error[0]);CHECK(s->vibration_run);}
int main(int argc,char **argv){SSSceneLab *s=ss_scene_lab_create();CHECK(argc==3&&s);CHECK(ss_scene_lab_open(s,argv[1]));wait_for(s);CHECK(s->requested_scene.vibration);CHECK(s->vibration_run->count>100);CHECK(s->playback_time==0);
 SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_SPACE;CHECK(ss_scene_lab_event(s,&e,1400));CHECK(s->playing);for(unsigned i=0;i<50;i++)ss_scene_lab_advance(s,.01);CHECK(s->accepted.max_displacement>0);CHECK(s->playback_time>.49&&s->playback_time<.51);ss_scene_lab_event(s,&e,1400);CHECK(!s->playing);double paused=s->playback_time;ss_scene_lab_advance(s,.1);CHECK(s->playback_time==paused);
 e.type=SDL_MOUSEBUTTONDOWN;e.button.button=SDL_BUTTON_LEFT;e.button.x=1400-345;e.button.y=435;CHECK(ss_scene_lab_event(s,&e,1400));CHECK(s->slider==3);uint64_t revision=s->requested_revision;for(unsigned i=0;i<100;i++){e.type=SDL_MOUSEMOTION;e.motion.x=1400-345+(int)(285*i/99);CHECK(ss_scene_lab_event(s,&e,1400));}CHECK(s->position==1&&s->requested_revision==revision);e.type=SDL_MOUSEBUTTONUP;CHECK(ss_scene_lab_event(s,&e,1400));
 e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_r;CHECK(ss_scene_lab_event(s,&e,1400));CHECK(s->position==0&&s->playback_time==0);for(unsigned i=0;i<100;i++)CHECK(ss_scene_lab_set(s,5000+i*50,0));wait_for(s);CHECK(s->accepted_scene.force==9950);CHECK(s->accepted.force==9950);CHECK(!ss_scene_lab_set(s,NAN,0));uint64_t accepted=s->accepted_revision;CHECK(!ss_scene_lab_open(s,"/missing/scene.json"));CHECK(s->accepted_revision==accepted&&s->vibration_run);
 char saved[4096];snprintf(saved,4096,"%s/saved.json",argv[2]);s->position=.4;s->playback_time=.4*s->vibration_run->frames[s->vibration_run->count-1].time;ss_vibration_display(s);CHECK(ss_scene_lab_save(s,saved));CHECK(!ss_scene_lab_save(s,saved));CHECK(ss_scene_lab_open(s,saved));wait_for(s);CHECK(fabs(s->position-.4)<1e-12);CHECK(fabs(s->playback_time-1.6)<1e-12);
 ss_scene_lab_destroy(s);printf("Vibration controller PASS %u checks: run publication, physical playback/pause, held scrub without solve, rewind, coalesced parameter cancellation, exact endpoint, refused open and save/reopen\n",checks);return 0;}
