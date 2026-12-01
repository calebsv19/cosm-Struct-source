#include "proof.h"
#include <math.h>
#include <stdio.h>
static void pointer(unsigned type,int x){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=225;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=225;}SDL_PushEvent(&e);}
static void key(SDL_Keycode k){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=k;SDL_PushEvent(&e);}
bool ss_pf_joint_proof(SSPlasticFrameLab *s,int width,double seconds,const char *root,FILE *trace,char capture[4096]){
 static int previous=-1;static bool captures[4],switched=false;int phase=seconds<.4?0:seconds<2.4?1:seconds<3.6?2:seconds<5.6?3:seconds<6.2?4:5,start=width-345;
 if(phase!=previous){if(phase==1)pointer(SDL_MOUSEBUTTONDOWN,start);if(phase==2){pointer(SDL_MOUSEMOTION,start+285);pointer(SDL_MOUSEBUTTONUP,start+285);key(SDLK_1);}if(phase==3)pointer(SDL_MOUSEBUTTONDOWN,start+285);if(phase==4){pointer(SDL_MOUSEMOTION,start);pointer(SDL_MOUSEBUTTONUP,start);}if(phase==5)key(SDLK_r);previous=phase;}if(!switched&&seconds>3.0){key(SDLK_3);switched=true;}
 if(phase==1||phase==3){double t=fmin(1,(seconds-(phase==1?.4:3.6))/2);int x=start+(int)(285*(phase==1?t:1-t));if(!s->slider)pointer(SDL_MOUSEBUTTONDOWN,x);pointer(SDL_MOUSEMOTION,x);}
 if(trace){fprintf(trace,"{\"plastic\":[%.12g,%.12g],\"joint_dissipation\":[%.12g,%.12g],",s->joint_results[1].joint_plastic_rotation_rad[0],s->joint_results[2].joint_plastic_rotation_rad[0],s->joint_results[1].joint_dissipation_j,s->joint_results[2].joint_dissipation_j);fprintf(trace,"\"seconds\":%.9g,\"phase\":%d,\"slider\":%s,\"accepted\":%llu,\"factor\":%.12g,\"view\":%u,\"refused\":%u,\"sway\":[",seconds,phase,s->slider?"true":"false",(unsigned long long)s->accepted_revision,s->accepted_factor,s->joint_view,s->refused);for(unsigned i=0;i<3;i++)fprintf(trace,"%s%.12g",i?",":"",s->joint_results[i].state.displacement[9]);fprintf(trace,"],\"rotation\":[%.12g,%.12g],\"moment\":[%.12g,%.12g]}\n",s->joint_results[1].joint_rotation_rad[0],s->joint_results[2].joint_rotation_rad[0],s->joint_results[1].joint_moment_nm[0],s->joint_results[2].joint_moment_nm[0]);}
 for(unsigned i=0;i<4;i++)if(!captures[i]&&seconds>=(double[]){2.8,3.4,5.9,6.5}[i]){captures[i]=true;snprintf(capture,4096,"%s/joint-%u.ppm",root,i);}return seconds<6.9;
}
