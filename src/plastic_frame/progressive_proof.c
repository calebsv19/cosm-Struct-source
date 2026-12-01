#include "proof.h"
#include <stdio.h>
bool ss_pf_progressive_proof(SSPlasticFrameLab *s,int width,double seconds,const char *root,FILE *trace,char capture[4096]){
 static bool loaded=false,paused=false,resumed=false;static bool captured[4];if(!loaded&&seconds>.4){SDL_Event e={0};e.type=SDL_MOUSEBUTTONDOWN;e.button.button=SDL_BUTTON_LEFT;e.button.x=width-60;e.button.y=225;SDL_PushEvent(&e);e.type=SDL_MOUSEBUTTONUP;SDL_PushEvent(&e);loaded=true;}
 if(!paused&&seconds>2){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_SPACE;SDL_PushEvent(&e);paused=true;}if(!resumed&&seconds>2.5){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_SPACE;SDL_PushEvent(&e);resumed=true;}
 if(trace)fprintf(trace,"{\"seconds\":%.9g,\"tick\":%llu,\"time_s\":%.9g,\"sway_m\":%.12g,\"velocity\":%.12g,\"kinetic_j\":%.12g,\"balance_j\":%.12g,\"playing\":%s,\"events\":%zu,\"moment_b_nm\":%.12g,\"refused\":%u,\"published\":%u}\n",seconds,(unsigned long long)s->motion.tick,s->motion.time_s,s->accepted.state.displacement[9],s->motion.velocity[9],s->motion.kinetic_j,s->motion.energy_balance_j,s->motion_playing?"true":"false",s->progressive.events,s->accepted.joint_moment_nm[1],s->refused,s->published);
 for(unsigned i=0;i<4;i++)if(!captured[i]&&seconds>=(double[]){.3,.65,1.0,14.0}[i]){captured[i]=true;snprintf(capture,4096,"%s/progressive-%u.ppm",root,i);}return seconds<14.5;
}
