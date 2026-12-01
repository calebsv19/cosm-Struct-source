#include "proof.h"
#include <math.h>
#include <stdio.h>
static void pointer(unsigned type,int x){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=225;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=225;}SDL_PushEvent(&e);}
bool ss_pf_jfailure_proof(SSPlasticFrameLab *s,int width,double seconds,const char *root,FILE *trace,char capture[4096]){
 if(!s)return false;static int previous=-1;static bool captures[3];int phase=seconds<.4?0:seconds<2.4?1:seconds<3?2:seconds<5?3:seconds<5.8?4:5,start=width-345;
 if(phase!=previous){if(phase==1)pointer(SDL_MOUSEBUTTONDOWN,start);if(phase==2){pointer(SDL_MOUSEMOTION,start+285);pointer(SDL_MOUSEBUTTONUP,start+285);}if(phase==3)pointer(SDL_MOUSEBUTTONDOWN,start+285);if(phase==4){pointer(SDL_MOUSEMOTION,start);pointer(SDL_MOUSEBUTTONUP,start);}if(phase==5){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_r;SDL_PushEvent(&e);}previous=phase;}
 if(phase==1||phase==3){double t=fmin(1,(seconds-(phase==1?.4:3))/2);int x=start+(int)(285*(phase==1?t:1-t));if(!s->slider)pointer(SDL_MOUSEBUTTONDOWN,x);pointer(SDL_MOUSEMOTION,x);}
 const CoreStructuralPlasticFrameResult *r=&s->accepted;size_t j=s->doc.joint_failure_end;if(trace)fprintf(trace,"{\"seconds\":%.9g,\"phase\":%d,\"slider\":%s,\"accepted\":%llu,\"factor\":%.12g,\"failed\":%s,\"q\":%.12g,\"moment\":%.12g,\"survivor_moment\":%.12g,\"event_factor\":%.12g,\"refused\":%u}\n",seconds,phase,s->slider?"true":"false",(unsigned long long)s->accepted_revision,s->accepted_factor,r->failure_reached?"true":"false",r->joint_accumulated_rotation_rad[j],r->joint_moment_nm[j],r->joint_moment_nm[1-j],r->failure_factor,s->refused);
 for(unsigned i=0;i<3;i++)if(!captures[i]&&seconds>=(double[]){2.8,5.5,6.2}[i]){captures[i]=true;snprintf(capture,4096,"%s/joint-failure-%u.ppm",root,i);}static bool before=false;if(!before&&seconds>=1.95){before=true;snprintf(capture,4096,"%s/joint-before.ppm",root);}return seconds<6.7;
}
