#include "surface_proof.h"
#include <math.h>
#include <stdio.h>
static void pointer(unsigned type,int x,int y){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=y;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=y;}SDL_PushEvent(&e);}
bool ss_surface_proof(SSSceneLab *s,int width,double seconds,const char *root,FILE *trace,char capture[4096]){
 static int previous=-1;static bool captures[3],saved;int phase=seconds<.3?0:seconds<2.3?1:seconds<2.8?2:seconds<4.8?3:seconds<5.3?4:seconds<10?5:6,start=width-345;
 if(phase!=previous){if(phase==1)pointer(SDL_MOUSEBUTTONDOWN,start,345);if(phase==2){pointer(SDL_MOUSEMOTION,start+285,345);pointer(SDL_MOUSEBUTTONUP,start+285,345);}if(phase==3)pointer(SDL_MOUSEBUTTONDOWN,start,435);if(phase==4){pointer(SDL_MOUSEMOTION,start+285,435);pointer(SDL_MOUSEBUTTONUP,start+285,435);}if(phase==5){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_SPACE;SDL_PushEvent(&e);}previous=phase;}
 if(phase==1||phase==3){double t=fmin(1,(seconds-(phase==1?.3:2.8))/2);int x=start+(int)(285*t),y=phase==1?345:435;unsigned slider=phase==1?2:3;if(s->slider!=slider)pointer(SDL_MOUSEBUTTONDOWN,x,y);pointer(SDL_MOUSEMOTION,x,y);}
 if(phase==6&&!saved&&s->accepted_revision==s->requested_revision){char path[4096];snprintf(path,4096,"%s/saved-surface.json",root);if(ss_scene_lab_save(s,path))saved=ss_scene_lab_open(s,path);}
 if(trace)fprintf(trace,"{\"seconds\":%.9g,\"phase\":%d,\"slider\":%u,\"accepted\":%llu,\"requested\":%llu,\"x\":%.12g,\"y\":%.12g,\"stress_pa\":%.12g,\"deflection_m\":%.12g,\"saved\":%s}\n",seconds,phase,s->slider,(unsigned long long)s->accepted_revision,(unsigned long long)s->requested_revision,s->has_result?s->accepted.position:0,s->has_result?s->accepted.position_y:0,s->has_result?s->accepted.max_stress:0,s->has_result?s->accepted.max_displacement:0,saved?"true":"false");
 for(unsigned i=0;i<3;i++)if(!captures[i]&&seconds>=(double[]){.2,2.6,5.1}[i]){captures[i]=true;snprintf(capture,4096,"%s/surface-%u.ppm",root,i);}return seconds<11;
}
