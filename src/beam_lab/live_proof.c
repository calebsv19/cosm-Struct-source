#include <stdio.h>
#include <math.h>
#include <string.h>
#include "live_proof.h"
static void pointer(unsigned type,int x,int y){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=y;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=y;}SDL_PushEvent(&e);}
bool ss_lab_live_proof(SSLab *lab,double seconds,const char *root,FILE *trace,char capture[4096]){
 /* Frame-observed phase state is local to the opt-in single-window proof. */
 static int previous=-1;static bool captures[3];int phase=seconds<.35?0:seconds<4.9?1:seconds<6.4?2:seconds<7.9?3:seconds<9.4?4:seconds<10.9?5:6;
 int start=lab->view.width-345;
 if(phase!=previous){
  if(previous>=2&&previous<=5)pointer(SDL_MOUSEBUTTONUP,start,225);
  if(phase==0){ss_lab_set(lab,4000,.5);ss_lab_temperature(lab,40,30);}
  if(phase==1){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_SPACE;SDL_PushEvent(&e);}
  if(phase>=2&&phase<=5)pointer(SDL_MOUSEBUTTONDOWN,start+35,phase==2?225:phase==3?345:phase==4?445:545);
  if(phase==6){ss_lab_set(lab,3000,.77);ss_lab_temperature(lab,40,30);}
  previous=phase;
 }
 if(phase>=2&&phase<=5){double t=fmin(1,(seconds-(4.9+(phase-2)*1.5))/1.5);pointer(SDL_MOUSEMOTION,start+28+(int)(228*t),phase==2?225:phase==3?345:phase==4?445:545);}
 if(trace){double y=lab->view.history&&lab->view.history->count?lab->view.history->result[0].displacement[4]:0;fprintf(trace,"{\"seconds\":%.9g,\"phase\":%d,\"slider\":%u,\"requested\":%llu,\"accepted\":%llu,\"published\":%u,\"load_n\":%.12g,\"temperature_c\":%.12g,\"gradient_k\":%.12g,\"position\":%.12g,\"uy_m\":%.12g}\n",seconds,phase,lab->slider,(unsigned long long)lab->requested_revision,(unsigned long long)lab->accepted_revision,lab->published,lab->accepted.load_n,lab->accepted.temperature_c,lab->accepted.gradient_k,lab->accepted.position,y);}
 for(unsigned i=0;i<3;i++)if(!captures[i]&&seconds>=(double[]){.25,2.4,4.7}[i]){captures[i]=true;snprintf(capture,4096,"%s/visual-%u.ppm",root,i);}
 return seconds<11.4;
}
