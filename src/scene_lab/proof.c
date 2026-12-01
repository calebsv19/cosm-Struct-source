#include "proof.h"
#include <math.h>
#include <stdio.h>
static void pointer(unsigned type,int x){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=345;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=345;}SDL_PushEvent(&e);}
bool ss_scene_proof(SSSceneLab *s,int width,double seconds,const char *root,FILE *trace,char capture[4096]){
 static int previous=-1;static bool captures[3],saved;int phase=seconds<.3?0:seconds<2.3?1:seconds<3?2:seconds<5?3:seconds<5.7?4:seconds<10.2?5:6;int start=width-345;
 if(phase!=previous){if(phase==1)pointer(SDL_MOUSEBUTTONDOWN,start);if(phase==2){pointer(SDL_MOUSEMOTION,start+285);pointer(SDL_MOUSEBUTTONUP,start+285);}if(phase==3)pointer(SDL_MOUSEBUTTONDOWN,start+285);if(phase==4){pointer(SDL_MOUSEMOTION,start);pointer(SDL_MOUSEBUTTONUP,start);}if(phase==5){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_SPACE;SDL_PushEvent(&e);}previous=phase;}
 if(phase==1||phase==3){double t=fmin(1,(seconds-(phase==1?.3:3))/2);int x=start+(int)(285*(phase==1?t:1-t));if(s->slider!=2)pointer(SDL_MOUSEBUTTONDOWN,x);pointer(SDL_MOUSEMOTION,x);}
 if(phase==6&&!saved&&s->accepted_revision==s->requested_revision){char path[4096];snprintf(path,sizeof(path),"%s/saved-scene.json",root);if(ss_scene_lab_save(s,path)){saved=ss_scene_lab_open(s,path);}}
 if(trace)fprintf(trace,"{\"seconds\":%.9g,\"phase\":%d,\"slider\":%u,\"accepted\":%llu,\"requested\":%llu,\"position\":%.12g,\"stress_pa\":%.12g,\"deflection_m\":%.12g,\"published\":%u,\"saved\":%s}\n",seconds,phase,s->slider,(unsigned long long)s->accepted_revision,(unsigned long long)s->requested_revision,s->has_result?s->accepted.position:0,s->has_result?s->accepted.max_stress:0,s->has_result?s->accepted.max_displacement:0,s->published,saved?"true":"false");
 for(unsigned i=0;i<3;i++)if(!captures[i]&&seconds>=(double[]){.2,2.7,4.1}[i]){captures[i]=true;snprintf(capture,4096,"%s/scene-%u.ppm",root,i);}
 return seconds<11;
}
