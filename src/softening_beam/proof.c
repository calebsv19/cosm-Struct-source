#include "lab.h"
#include "../beam_lab/lab.h"
#include <math.h>
static void pointer(unsigned type,int x,int y){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=y;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=y;}SDL_PushEvent(&e);}
bool ss_sb_proof(SSLab *lab,double seconds,const char *root,FILE *trace,char capture[4096]){
 static int previous=-1;static bool captured[3];SSSofteningBeamLab *s=lab->softening_beam;int phase=seconds<.4?0:seconds<2.4?1:seconds<3?2:seconds<4?3:4;int start=lab->view.width-345;
 if(phase!=previous){if(phase==1)pointer(SDL_MOUSEBUTTONDOWN,start,225);if(phase==2){pointer(SDL_MOUSEMOTION,start+285,225);pointer(SDL_MOUSEBUTTONUP,start+285,225);}if(phase==3){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_u;SDL_PushEvent(&e);}previous=phase;}
 if(phase==1)pointer(SDL_MOUSEMOTION,start+(int)(285*fmin(1,(seconds-.4)/2)),225);
 if(trace)fprintf(trace,"{\"seconds\":%.9g,\"held\":%s,\"accepted\":%u,\"sag_m\":%.12g,\"moment_nm\":%.12g,\"peak_moment_nm\":%.12g,\"damage\":%.12g,\"phase\":%d,\"separated\":%s}\n",seconds,s->slider?"true":"false",s->published,s->accepted.sag_m,s->accepted.moment_nm,s->accepted.peak_moment_nm,s->accepted.peak_damage,phase,s->accepted.separated?"true":"false");
 for(unsigned i=0;i<3;i++)if(!captured[i]&&seconds>=(double[]){1.7,2.8,3.8}[i]){captured[i]=true;snprintf(capture,4096,"%s/softening-%u.ppm",root,i);}return seconds<4.4;
}
