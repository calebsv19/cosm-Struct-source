#include "view.h"
#include "ui_layout.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static void seek_timeline(S3View *v, KitRenderRect rail, int x) {
 int count=cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v->root,"frames"));
 double t=fmax(0,fmin(1,(x-rail.x)/rail.width));
 s3_step(v,(int)round((count-1)*t));
}
static void seek_step(S3View *v,int index) {
 v->playing=false;
 s3_step(v,index);
}
bool s3_event(S3View *v,const SDL_Event *e){CoreViewport3DCommand c={0};bool apply=false;
 KitRenderRect viewport={v->x,v->y,v->w,v->h},timeline=s3_ui_timeline(v);
 if(e->type==SDL_MOUSEBUTTONDOWN){
  int x=e->button.x,y=e->button.y;
  Uint8 button=e->button.button;
  if(button==SDL_BUTTON_LEFT){
   if(s3_ui_contains(timeline,x,y)){
    v->drag=false;
    v->scrubbing=true;
    v->playing=false;
    seek_timeline(v,timeline,x);
    return true;
   }
   if(s3_ui_contains(viewport,x,y))s3_pick(v,(float)x,(float)y,(SDL_GetModState()&KMOD_ALT)!=0);
  }else if((button==SDL_BUTTON_RIGHT||button==SDL_BUTTON_MIDDLE)&&s3_ui_contains(viewport,x,y)){
   v->scrubbing=false;
   v->drag=true;
   v->drag_button=button;
  }
 }
 if(e->type==SDL_MOUSEBUTTONUP){
  if(v->scrubbing&&e->button.button==SDL_BUTTON_LEFT){
   seek_timeline(v,timeline,e->button.x);
   v->scrubbing=false;
   return true;
  }
  if(v->drag&&e->button.button==v->drag_button)v->drag=false;
 }
 if(e->type==SDL_MOUSEMOTION&&v->scrubbing){seek_timeline(v,timeline,e->motion.x);return true;}
 if(e->type==SDL_MOUSEMOTION&&v->drag){if(v->drag_button==SDL_BUTTON_RIGHT){c.kind=CORE_VIEWPORT3D_COMMAND_ORBIT;c.value.orbit.azimuth_delta_rad=e->motion.xrel*.008;c.value.orbit.elevation_delta_rad=e->motion.yrel*.008;v->orbit_events++;}else{c.kind=CORE_VIEWPORT3D_COMMAND_PAN;c.value.pan.screen_dx=e->motion.xrel;c.value.pan.screen_dy=-e->motion.yrel;v->pan_events++;}apply=true;}
 if(e->type==SDL_MOUSEWHEEL){int x,y;SDL_GetMouseState(&x,&y);if(x>v->x+v->w){v->scroll=(int)fmax(0,v->scroll-e->wheel.y*3);return true;}if(x>=v->x&&y>=v->y&&x<=v->x+v->w&&y<=v->y+v->h){c.kind=CORE_VIEWPORT3D_COMMAND_ZOOM;c.value.zoom.factor=pow(1.2,e->wheel.y);c.value.zoom.anchor_offset_x=x-v->x-v->w/2;c.value.zoom.anchor_offset_y=-(y-v->y-v->h/2);v->zoom_events++;apply=true;}}
 if(e->type==SDL_KEYDOWN&&!e->key.repeat&&!(e->key.keysym.mod&KMOD_GUI)){SDL_Keycode k=e->key.keysym.sym;if(s3_thermal(v->root)&&s3_thermal_key(v,k))return true;unsigned nq=(unsigned)cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v->root,"quantities"));if(k==SDLK_c&&s3_thermal(v->root)){cJSON *cmd=cJSON_CreateObject();cJSON_AddStringToObject(cmd,"operation","comparison");cJSON_AddBoolToObject(cmd,"value",!v->comparison);s3_control(v,cmd);cJSON_Delete(cmd);}else if(k==SDLK_f)s3_fit(v);else if(k==SDLK_d)v->deformed=!v->deformed;else if(k==SDLK_a)v->axes=!v->axes;else if(k==SDLK_l)v->labels=!v->labels;else if(k==SDLK_s)v->shared=!v->shared;else if(k==SDLK_b)v->region=!v->region;else if(k==SDLK_EQUALS||k==SDLK_PLUS)v->magnification=fmin(1e6,v->magnification*2);else if(k==SDLK_MINUS)v->magnification=fmax(.001,v->magnification/2);else if(k==SDLK_RIGHTBRACKET)v->quantity=(v->quantity+1)%nq;else if(k==SDLK_LEFTBRACKET)v->quantity=(v->quantity+nq-1)%nq;else if(k==SDLK_RIGHT||k==SDLK_PAGEDOWN)seek_step(v,(int)v->frame+1);else if(k==SDLK_LEFT||k==SDLK_PAGEUP)seek_step(v,(int)v->frame-1);else if(k==SDLK_HOME)seek_step(v,0);else if(k==SDLK_END)seek_step(v,cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v->root,"frames"))-1);else if(k==SDLK_SPACE){const cJSON *time=cJSON_GetObjectItemCaseSensitive(s3_frame(v),"time_s");if(cJSON_IsNumber(time)){if(!v->playing&&(int)v->frame==cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v->root,"frames"))-1)s3_step(v,0);v->playing=!v->playing;}}else if(k==SDLK_g){double max=-1;unsigned fi=0,chosen_frame=0;const cJSON *q=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(v->root,"quantities"),(int)v->quantity);const char *key=ss_string(q,"key");const cJSON *f,*p,*chosen=NULL;cJSON_ArrayForEach(f,cJSON_GetObjectItemCaseSensitive(v->comparison?cJSON_GetObjectItemCaseSensitive(v->root,"comparison"):v->root,"frames")){cJSON_ArrayForEach(p,cJSON_GetObjectItemCaseSensitive(f,"points")){const cJSON *x=cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(p,"fields"),key);if((!v->region||(!strcmp(v->selected_id,ss_string(p,"id"))&&!strcmp(v->selected_kind,ss_string(p,"kind"))))&&cJSON_IsNumber(x)&&fabs(x->valuedouble)>max){max=fabs(x->valuedouble);chosen=p;chosen_frame=fi;}}fi++;}if(chosen){seek_step(v,(int)chosen_frame);snprintf(v->selected_id,sizeof(v->selected_id),"%s",ss_string(chosen,"id"));snprintf(v->selected_kind,sizeof(v->selected_kind),"%s",ss_string(chosen,"kind"));v->selected_index=(unsigned)cJSON_GetObjectItemCaseSensitive(chosen,"index")->valuedouble;}}}
 if(apply)return core_viewport3d_apply(&v->camera,&c,&v->camera).code==CORE_OK;return true;
}
void s3_advance(S3View *v,double elapsed){if(!v->playing||!isfinite(elapsed)||elapsed<0)return;double cursor=v->cursor+elapsed;const cJSON *frames=cJSON_GetObjectItemCaseSensitive(v->root,"frames");int n=cJSON_GetArraySize(frames);while((int)v->frame+1<n){const cJSON *t=cJSON_GetObjectItemCaseSensitive(cJSON_GetArrayItem(frames,(int)v->frame+1),"time_s");if(!cJSON_IsNumber(t)||t->valuedouble>cursor)break;s3_step(v,(int)v->frame+1);}v->cursor=cursor;if((int)v->frame==n-1)v->playing=false;}
