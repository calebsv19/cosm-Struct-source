#include "vibration_proof.h"
#include <math.h>
#include <stdio.h>
static void key(int k){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=k;SDL_PushEvent(&e);}
static void pointer(unsigned type,int x,int y){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=y;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=y;}SDL_PushEvent(&e);}
bool ss_vibration_proof(SSSceneLab *s,int width,double seconds,const char *root,FILE *trace,char capture[4096]){
 static double started=-1;static int previous=-1;static bool captured[3],saved;int phase=-1,start=width-345;
 if(started<0&&s->vibration_run&&s->accepted_revision==s->requested_revision){started=seconds;key(SDLK_SPACE);}double t=started<0?-1:seconds-started;
 if(t>=0){phase=t<5.3?0:t<6.3?1:t<6.8?2:t<7.3?3:!saved?4:5;
 if(phase!=previous){if(phase==1){if(s->playing)key(SDLK_SPACE);pointer(SDL_MOUSEBUTTONDOWN,start,435);}if(phase==2){pointer(SDL_MOUSEMOTION,start+200,435);pointer(SDL_MOUSEBUTTONUP,start+200,435);pointer(SDL_MOUSEBUTTONDOWN,start+68,225);pointer(SDL_MOUSEBUTTONUP,start+68,225);}if(phase==3){pointer(SDL_MOUSEBUTTONDOWN,start+57,345);pointer(SDL_MOUSEBUTTONUP,start+57,345);}previous=phase;}
 if(phase==1){int x=start+(int)(285*fmin(1,t-5.3));if(s->slider!=3)pointer(SDL_MOUSEBUTTONDOWN,x,435);pointer(SDL_MOUSEMOTION,x,435);}
 if(phase==4&&!saved&&s->accepted_revision==s->requested_revision&&s->vibration_run){s->position=.4;s->playback_time=.4*s->vibration_run->frames[s->vibration_run->count-1].time;ss_vibration_display(s);char path[4096];snprintf(path,4096,"%s/saved-vibration.json",root);if(ss_scene_lab_save(s,path))saved=ss_scene_lab_open(s,path);}
 for(unsigned i=0;i<3;i++)if(!captured[i]&&t>=(double[]){.3,.7,1.5}[i]){captured[i]=true;snprintf(capture,4096,"%s/vibration-%u.ppm",root,i);}
 }
 const SSVibrationFrame *f=s->vibration_run?&s->vibration_run->frames[s->playback_frame]:NULL;
 if(trace)fprintf(trace,"{\"seconds\":%.9g,\"phase\":%d,\"slider\":%u,\"accepted\":%llu,\"requested\":%llu,\"playing\":%s,\"time_s\":%.12g,\"force_n\":%.12g,\"position\":%.12g,\"uy_mid_m\":%.12g,\"kinetic_j\":%.12g,\"saved\":%s}\n",seconds,phase,s->slider,(unsigned long long)s->accepted_revision,(unsigned long long)s->requested_revision,s->playing?"true":"false",f?f->time:0,f?f->force:0,f?f->position:0,f?f->u[16][1]:0,f?f->kinetic:0,saved?"true":"false");
 return seconds<120&&!(saved&&s->accepted_revision==s->requested_revision&&t>10.5);
}
