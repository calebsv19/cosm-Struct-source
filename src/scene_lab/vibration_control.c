#include "lab.h"
#include <math.h>
void ss_vibration_display(SSSceneLab *s){if(!s->vibration_run)return;size_t frame=0;while(frame+1<s->vibration_run->count&&s->vibration_run->frames[frame+1].time<=s->playback_time)frame++;s->playback_frame=frame;ss_vibration_present(&s->accepted_scene,&s->vibration_run->frames[frame],&s->accepted);}
void ss_vibration_advance(SSSceneLab *s,double dt){if(!s->playing||!s->vibration_run||!isfinite(dt)||dt<0)return;double end=s->vibration_run->frames[s->vibration_run->count-1].time;s->playback_time=fmin(end,s->playback_time+fmin(dt,.1));s->position=end?s->playback_time/end:0;ss_vibration_display(s);if(s->playback_time>=end)s->playing=false;}
static void slider(SSSceneLab *s,int x,int width){double t=fmin(1,fmax(0,(x-(width-345))/285.));s->playing=false;
 if(s->slider==3){if(s->vibration_run){s->position=t;s->playback_time=t*s->vibration_run->frames[s->vibration_run->count-1].time;ss_vibration_display(s);}return;}
 if(s->slider==2)s->requested_scene.crossing=.5+(ss_vibration_crossing_max(&s->requested_scene)-.5)*t;ss_scene_lab_set(s,s->slider==1?t*s->requested_scene.maximum:s->force,0);
}
bool ss_vibration_event(SSSceneLab *s,const SDL_Event *e,int width){
 if(e->type==SDL_KEYDOWN&&!e->key.repeat){if(e->key.keysym.sym==SDLK_SPACE){if(s->accepted_revision==s->requested_revision&&s->vibration_run){if(s->playback_time>=s->vibration_run->frames[s->vibration_run->count-1].time)s->playback_time=0;s->playing=!s->playing;}return true;}if(e->key.keysym.sym==SDLK_r){s->playing=false;s->position=s->playback_time=0;ss_vibration_display(s);return true;}if(e->key.keysym.sym==SDLK_MINUS)s->magnification=fmax(.01,s->magnification/1.25);else if(e->key.keysym.sym==SDLK_EQUALS)s->magnification=fmin(10000,s->magnification*1.25);else return false;return true;}
 if(e->type==SDL_MOUSEBUTTONDOWN&&e->button.button==SDL_BUTTON_LEFT&&e->button.x>=width-360&&e->button.x<=width-40){int y=e->button.y;if(y>=200&&y<=250)s->slider=1;else if(y>=320&&y<=370)s->slider=2;else if(y>=415&&y<=455)s->slider=3;if(s->slider){slider(s,e->button.x,width);return true;}}
 if(e->type==SDL_MOUSEMOTION&&s->slider){slider(s,e->motion.x,width);return true;}if(e->type==SDL_MOUSEBUTTONUP){s->slider=0;return true;}return false;
}
