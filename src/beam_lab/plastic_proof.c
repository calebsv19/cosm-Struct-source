#include "plastic_proof.h"
#include <math.h>
#include <stdio.h>
static void pointer(unsigned type,int x){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=225;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=225;}SDL_PushEvent(&e);}
static void key(SDL_Keycode k){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=k;SDL_PushEvent(&e);}
bool ss_lab_plastic_proof(SSLab *lab,double seconds,const char *root,FILE *trace,char capture[4096]){
 static int previous=-1;static bool captures[3];int phase=seconds<.3?0:seconds<1.8?1:seconds<2.3?2:seconds<3.8?3:seconds<4.5?4:seconds<5?5:6;int start=lab->view.width-345;
 if(phase!=previous){
  if(phase==1)pointer(SDL_MOUSEBUTTONDOWN,start);
  if(phase==2){pointer(SDL_MOUSEMOTION,start+285);pointer(SDL_MOUSEBUTTONUP,start+285);}
  if(phase==3)pointer(SDL_MOUSEBUTTONDOWN,start+285);
  if(phase==4){pointer(SDL_MOUSEMOTION,start);pointer(SDL_MOUSEBUTTONUP,start);}
  if(phase==5)key(SDLK_r);if(phase==6)key(SDLK_SPACE);previous=phase;
 }
 if(phase==1||phase==3){double t=fmin(1,(seconds-(phase==1?.3:2.3))/1.5);int x=start+(int)(285*(phase==1?t:1-t));
  /* A real focus loss cancels capture in production. Reacquire the scripted
   * gesture explicitly rather than assuming a cancelled hold remains active. */
  if(lab->slider!=1)pointer(SDL_MOUSEBUTTONDOWN,x);pointer(SDL_MOUSEMOTION,x);
 }
 if(phase==2&&lab->requested.load_n!=32000){pointer(SDL_MOUSEBUTTONDOWN,start+285);pointer(SDL_MOUSEBUTTONUP,start+285);}
 double q=0,v=0;uint64_t step=0;if(lab->view.history&&lab->view.history->count){const CoreStructuralFiberBeamResult *r=&lab->view.history->result[0];v=r->displacement[4];step=r->step;for(unsigned p=0;p<64;p++)q=fmax(q,r->material[p].accumulated_plastic_strain);}
 if(trace)fprintf(trace,"{\"seconds\":%.9g,\"phase\":%d,\"slider\":%u,\"accepted\":%llu,\"requested\":%llu,\"epoch\":%llu,\"step\":%llu,\"load_n\":%.12g,\"uy_m\":%.12g,\"plastic_strain\":%.12g,\"ramping\":%s}\n",seconds,phase,lab->slider,(unsigned long long)lab->accepted_revision,(unsigned long long)lab->requested_revision,(unsigned long long)lab->accepted.epoch,(unsigned long long)step,lab->accepted.load_n,v,q,lab->ramping?"true":"false");
 for(unsigned i=0;i<3;i++)if(!captures[i]&&seconds>=(double[]){2.15,4.2,4.9}[i]){captures[i]=true;snprintf(capture,4096,"%s/plastic-%u.ppm",root,i);}
 return seconds<13.8;
}
