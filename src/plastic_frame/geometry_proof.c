#include "proof.h"
#include <math.h>
#include <stdio.h>
static void pointer(unsigned type,int x){SDL_Event e={0};e.type=type;if(type==SDL_MOUSEMOTION){e.motion.x=x;e.motion.y=225;}else{e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=225;}SDL_PushEvent(&e);}
bool ss_pf_geometry_proof(SSPlasticFrameLab *s,int width,double seconds,const char *root,FILE *trace,char capture[4096]){
 static int previous=-1;static bool captures[4];int phase=seconds<.4?0:seconds<4.4?1:seconds<5?2:seconds<9?3:seconds<9.7?4:5,start=width-345;
 if(s->doc.progressive){if(!s->error[0]&&seconds>.4&&seconds<4.4){int x=start+(int)(285*fmin(1,(seconds-.4)/4));if(previous==-1){pointer(SDL_MOUSEBUTTONDOWN,x);previous=1;}pointer(SDL_MOUSEMOTION,x);}}
 else{if(phase!=previous){if(phase==1)pointer(SDL_MOUSEBUTTONDOWN,start);if(phase==2){pointer(SDL_MOUSEMOTION,start+285);pointer(SDL_MOUSEBUTTONUP,start+285);}if(phase==3)pointer(SDL_MOUSEBUTTONDOWN,start+285);if(phase==4){pointer(SDL_MOUSEMOTION,start);pointer(SDL_MOUSEBUTTONUP,start);}if(phase==5){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_r;SDL_PushEvent(&e);}previous=phase;}if(phase==1||phase==3){double t=fmin(1,(seconds-(phase==1?.4:5))/4);int x=start+(int)(285*(phase==1?t:1-t));pointer(SDL_MOUSEMOTION,x);}}
 size_t tip=s->doc.model.nodes-1;if(trace)fprintf(trace,"{\"seconds\":%.9g,\"phase\":%d,\"slider\":%s,\"published\":%u,\"factor\":%.12g,\"ux_m\":%.12g,\"uy_m\":%.12g,\"rotation_rad\":%.12g,\"lambda\":%.12g,\"events\":%zu,\"tick\":%llu,\"refused\":%u,\"stopped\":%s}\n",seconds,phase,s->slider?"true":"false",s->published,s->accepted_factor,s->accepted.state.displacement[3*tip],s->accepted.state.displacement[3*tip+1],s->accepted.state.displacement[3*tip+2],s->accepted.stability.minimum_scaled_eigenvalue,s->progressive.events,(unsigned long long)s->motion.tick,s->refused,s->error[0]?"true":"false");
 for(unsigned i=0;i<4;i++)if(!captures[i]&&seconds>=(double[]){.25,4.7,9.4,10.0}[i]){captures[i]=true;snprintf(capture,4096,"%s/geometry-%u.ppm",root,i);}return seconds<10.5;
}
