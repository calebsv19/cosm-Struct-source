#include "thermoplastic_proof.h"
#include <math.h>
#include <stdio.h>
static void pointer(unsigned type,int x){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=350;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=350;}SDL_PushEvent(&e);}
static void key(SDL_Keycode k){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=k;SDL_PushEvent(&e);}
bool ss_lab_thermoplastic_proof(SSLab *lab,double seconds,const char *root,FILE *trace,char capture[4096]){
 static int previous=-1;static bool captures[3];int phase=seconds<.6?0:seconds<2.1?1:seconds<2.8?2:seconds<4.3?3:seconds<4.8?4:5;int start=lab->view.width-345;
 if(previous<0)ss_lab_set(lab,12000,.5);
 if(phase!=previous){
  if(phase==1)pointer(SDL_MOUSEBUTTONDOWN,start+114);
  if(phase==2){pointer(SDL_MOUSEMOTION,start+285);pointer(SDL_MOUSEBUTTONUP,start+285);}
  if(phase==3)pointer(SDL_MOUSEBUTTONDOWN,start+285);
  if(phase==4){pointer(SDL_MOUSEMOTION,start+114);pointer(SDL_MOUSEBUTTONUP,start+114);}
  if(phase==5)key(SDLK_u);previous=phase;
 }
 if(phase==1||phase==3){double t=fmin(1,(seconds-(phase==1?.6:2.8))/1.5);int x=start+114+(int)(171*(phase==1?t:1-t));if(lab->slider!=3)pointer(SDL_MOUSEBUTTONDOWN,x);pointer(SDL_MOUSEMOTION,x);}
 double q=0,v=0;uint64_t step=0;if(lab->view.history&&lab->view.history->count){const CoreStructuralFiberBeamResult *r=&lab->view.history->result[0];v=r->displacement[4];step=r->step;for(unsigned p=0;p<64;p++)q=fmax(q,r->material[p].accumulated_plastic_strain);}
 if(trace)fprintf(trace,"{\"seconds\":%.9g,\"phase\":%d,\"slider\":%u,\"accepted\":%llu,\"requested\":%llu,\"step\":%llu,\"load_n\":%.12g,\"temperature_c\":%.12g,\"uy_m\":%.12g,\"plastic_strain\":%.12g,\"ramping\":%s}\n",seconds,phase,lab->slider,(unsigned long long)lab->accepted_revision,(unsigned long long)lab->requested_revision,(unsigned long long)step,lab->accepted.load_n,lab->accepted.temperature_c,v,q,lab->ramping?"true":"false");
 for(unsigned i=0;i<3;i++)if(!captures[i]&&seconds>=(double[]){.5,2.6,9.2}[i]){captures[i]=true;snprintf(capture,4096,"%s/thermoplastic-%u.ppm",root,i);}
 return seconds<9.7;
}
