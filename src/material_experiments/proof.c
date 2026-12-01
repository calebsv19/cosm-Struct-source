#include "proof.h"
#include "../plastic_frame/lab.h"
#include "../scene_lab/lab.h"
#include <math.h>
static void pointer(unsigned type,int x,int y){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=y;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=y;}SDL_PushEvent(&e);}
static void key(SDL_Keycode k){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=k;SDL_PushEvent(&e);}
bool ss_material_proof(SSLab *lab,double seconds,const char *root,FILE *trace,char capture[4096]){
 static int previous=-1;static bool captured[3];int phase=seconds<.4?0:seconds<2.4?1:seconds<3?2:seconds<5?3:seconds<5.8?4:5;int start=lab->view.width-345;bool panel=lab->scene_mode;int y=panel?620:225;
 if(phase!=previous){if(phase==1)pointer(SDL_MOUSEBUTTONDOWN,start,y);if(phase==2){pointer(SDL_MOUSEMOTION,start+285,y);pointer(SDL_MOUSEBUTTONUP,start+285,y);}if(phase==3){if(panel)pointer(SDL_MOUSEBUTTONDOWN,start+285,y);else key(SDLK_r);}if(phase==4){if(panel){pointer(SDL_MOUSEMOTION,start+71,y);pointer(SDL_MOUSEBUTTONUP,start+71,y);}else key(SDLK_RIGHTBRACKET);}previous=phase;}
 if(phase==1||(panel&&phase==3)){double t=fmin(1,(seconds-(phase==1?.4:3))/2),fraction=phase==1?t:1-.75*t;int x=start+(int)(285*fraction);bool held=panel?lab->scene->slider==4:lab->plastic_frame->slider;if(!held)pointer(SDL_MOUSEBUTTONDOWN,x,y);pointer(SDL_MOUSEMOTION,x,y);}
 bool held=panel?lab->scene->slider==4:lab->plastic_frame->slider;uint64_t revision=panel?lab->scene->accepted_revision:lab->plastic_frame->accepted_revision;double value=panel?lab->scene->accepted.model.panels[0].thickness_m:lab->plastic_frame->accepted_factor,q=panel?0:lab->plastic_frame->onset.accumulated_plastic_strain;bool stopped=!panel&&lab->plastic_frame->onset.reached;
 if(trace)fprintf(trace,"{\"seconds\":%.9g,\"phase\":%d,\"held\":%s,\"accepted\":%llu,\"value\":%.12g,\"q\":%.12g,\"stopped\":%s}\n",seconds,phase,held?"true":"false",(unsigned long long)revision,value,q,stopped?"true":"false");
 for(unsigned i=0;i<3;i++)if(!captured[i]&&seconds>=(double[]){2.8,5.5,6.2}[i]){captured[i]=true;snprintf(capture,4096,"%s/material-%u.ppm",root,i);}return seconds<6.7;
}
