/* Opt-in native acceptance driver. Input travels through ordinary SDL events. */
#include "proof.h"
#include <math.h>
#include <stdio.h>
static void pointer(unsigned type,int x){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=225;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=225;}SDL_PushEvent(&e);}
static void key(SDL_Keycode code){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=code;SDL_PushEvent(&e);}
bool ss_pf_cyclic_proof(SSPlasticFrameLab *s,int width,double seconds,const char *root,FILE *trace,char capture[4096]){
 if(!s)return false;static int previous=-1;static bool captures[5];int start=width-345;
 int phase=seconds<.4?0:seconds<2.4?1:seconds<3?2:seconds<7.6?3:seconds<9.6?4:seconds<10.3?5:seconds<15?6:7;
 if(phase!=previous){
  if(phase==1||phase==4)pointer(SDL_MOUSEBUTTONDOWN,start+143);
  if(phase==2){pointer(SDL_MOUSEMOTION,start+285);pointer(SDL_MOUSEBUTTONUP,start+285);}
  if(phase==3||phase==6)key(SDLK_u);
  if(phase==5){pointer(SDL_MOUSEMOTION,start);pointer(SDL_MOUSEBUTTONUP,start);}
  if(phase==7)key(SDLK_r);previous=phase;
 }
 if(phase==1||phase==4){double t=fmin(1,(seconds-(phase==1?.4:7.6))/2);int x=start+(int)(phase==1?143+142*t:143*(1-t));if(!s->slider)pointer(SDL_MOUSEBUTTONDOWN,x);pointer(SDL_MOUSEMOTION,x);}
 double q=0;for(size_t p=0;p<2*s->doc.model.members*s->doc.model.fibers;p++)q=fmax(q,s->accepted.state.material[p].accumulated_plastic_strain);
 double tip=s->accepted.state.displacement[3*(s->doc.model.nodes-1)+1];
 if(trace)fprintf(trace,"{\"seconds\":%.9g,\"phase\":%d,\"slider\":%s,\"accepted\":%llu,\"requested\":%llu,\"factor\":%.12g,\"tip_m\":%.12g,\"q\":%.12g,\"dissipation_j\":%.12g,\"refused\":%u}\n",seconds,phase,s->slider?"true":"false",(unsigned long long)s->accepted_revision,(unsigned long long)s->requested_revision,s->accepted_factor,tip,q,s->accepted.state.dissipation_j,s->refused);
 for(unsigned i=0;i<5;i++)if(!captures[i]&&seconds>=(double[]){2.8,7.4,10.1,14.8,15.7}[i]){captures[i]=true;snprintf(capture,4096,"%s/cyclic-%u.ppm",root,i);}return seconds<16;
}
