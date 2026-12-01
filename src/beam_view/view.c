#include "view.h"
#include "layout.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
static const char *names[SS_BEAM_QUANTITIES]={"Fiber stress","Plastic strain","Accumulated plastic strain","Temperature","Mechanical strain","Thermal strain","Total strain","Section curvature","Section axial force","Section moment"};
static const char *units[SS_BEAM_QUANTITIES]={"Pa","1","1","K","1","1","1","1/m","N","N m"};
const char *ss_beam_quantity(unsigned q){return names[q%SS_BEAM_QUANTITIES];}
const char *ss_beam_units(unsigned q){return units[q%SS_BEAM_QUANTITIES];}
void ss_beam_view_init(SSBeamView *v){memset(v,0,sizeof(*v));v->deformed=v->shared=true;v->magnification=10;v->zoom=1;v->width=1320;v->height=900;}
void ss_beam_view_destroy(SSBeamView *v){free(v->history);v->history=NULL;}
bool ss_beam_view_open(SSBeamView *v,const char *path){
 if(!ss_beam_open(&v->history,path,v->notice))return false;
 v->scrubbing=v->dragging=v->open_presets=false;v->frame=v->section=v->fiber=0;v->playing=false;v->cursor=0;v->reload_events++;v->zoom=1;v->pan_x=v->pan_y=0;
 snprintf(v->notice,sizeof(v->notice),"Accepted %zu ordered increments | playback reads accepted states",v->history->count);return true;
}
double ss_beam_value(const SSBeamView *v,size_t frame,size_t section,size_t fiber,bool *available){
 *available=false;if(!v->history||frame>=v->history->count||section>=2*v->history->model.elements||fiber>=v->history->model.fibers)return 0;
 const CoreStructuralFiberBeamResult *r=&v->history->result[frame];size_t p=section*v->history->model.fibers+fiber;const CoreStructuralUniaxialState *s=&r->material[p];*available=true;
 switch(v->quantity){case 0:return s->stress_pa;case 1:return s->plastic_strain;case 2:return s->accumulated_plastic_strain;case 3:*available=v->history->thermal;return r->temperature_k[p];case 4:return s->strain;case 5:*available=v->history->thermal;return r->thermal_strain[p];case 6:return s->strain+r->thermal_strain[p];case 7:return r->curvature_per_m[section];case 8:return r->axial_force_n[section];case 9:return r->moment_nm[section];default:*available=false;return 0;}
}
void ss_beam_range(const SSBeamView *v,double *low,double *high){
 *low=INFINITY;*high=-INFINITY;if(!v->history){*low=*high=0;return;}
 size_t first=v->shared?0:v->frame,last=v->shared?v->history->count:v->frame+1;
 for(size_t frame=first;frame<last;frame++)for(size_t section=0;section<2*v->history->model.elements;section++)for(size_t fiber=0;fiber<v->history->model.fibers;fiber++){
  bool available;double value=ss_beam_value(v,frame,section,fiber,&available);if(available){*low=fmin(*low,value);*high=fmax(*high,value);}
 }
 if(!isfinite(*low)){*low=*high=0;return;}
 if(v->quantity!=2&&v->quantity!=3){double bound=fmax(fabs(*low),fabs(*high));*low=-bound;*high=bound;}
}
static void select_frame(SSBeamView *v,size_t frame){if(frame>=v->history->count)frame=v->history->count-1;if(v->frame!=frame)v->frame_events++;v->frame=frame;v->cursor=(double)frame;}
static void seek_timeline(SSBeamView *v, KitRenderRect rail, int x) {
 double t=fmin(1,fmax(0,(x-rail.x)/rail.width));
 select_frame(v,(size_t)llround(t*(v->history->count-1)));
}
bool ss_beam_event(SSBeamView *v,const SDL_Event *e){
 if(!v->history)return false;
 if(e->type==SDL_KEYDOWN&&!e->key.repeat&&!(e->key.keysym.mod&KMOD_GUI)){SDL_Keycode key=e->key.keysym.sym;
  if(key==SDLK_LEFT||key==SDLK_RIGHT){v->playing=false;select_frame(v,key==SDLK_RIGHT?v->frame+1:v->frame?v->frame-1:0);}
  else if(key==SDLK_HOME||key==SDLK_END){v->playing=false;select_frame(v,key==SDLK_HOME?0:v->history->count-1);}
  else if(key==SDLK_SPACE){v->playing=!v->playing;if(v->playing&&v->frame+1==v->history->count)select_frame(v,0);}
  else if(key==SDLK_LEFTBRACKET||key==SDLK_RIGHTBRACKET){v->quantity=(v->quantity+(key==SDLK_RIGHTBRACKET?1:SS_BEAM_QUANTITIES-1))%SS_BEAM_QUANTITIES;v->field_events++;}
  else if(key==SDLK_UP||key==SDLK_DOWN){size_t n=v->history->model.fibers;v->fiber=(v->fiber+(key==SDLK_DOWN?1:n-1))%n;v->pick_events++;}
  else if(key==SDLK_PAGEUP||key==SDLK_PAGEDOWN){size_t n=2*v->history->model.elements;v->section=(v->section+(key==SDLK_PAGEDOWN?1:n-1))%n;v->pick_events++;}
  else if(key==SDLK_d)v->deformed=!v->deformed;
  else if(key==SDLK_s)v->shared=!v->shared;
  else if(key==SDLK_EQUALS||key==SDLK_PLUS||key==SDLK_MINUS)v->magnification=fmin(10000,fmax(.001,v->magnification*(key==SDLK_MINUS?.5:2)));
  else if(key==SDLK_f){v->zoom=1;v->pan_x=v->pan_y=0;}
  else return false;return true;
 }
 SSBeamLayout l=ss_beam_layout(v->width,v->height,v->history->model.fibers);
 if(e->type==SDL_MOUSEWHEEL){v->zoom=fmin(100,fmax(.1,v->zoom*pow(1.15,e->wheel.y)));return true;}
 if(e->type==SDL_MOUSEBUTTONDOWN){int x=e->button.x,y=e->button.y;
  if((e->button.button==SDL_BUTTON_RIGHT||e->button.button==SDL_BUTTON_MIDDLE)){v->scrubbing=false;v->dragging=true;v->drag_button=e->button.button;return true;}
  if(e->button.button==SDL_BUTTON_LEFT){
   if(ss_beam_contains(l.timeline,x,y)){v->dragging=false;v->scrubbing=true;v->playing=false;seek_timeline(v,l.timeline,x);return true;}
   if(ss_beam_contains(l.map,x,y)){v->section=(size_t)((x-l.map.x)/l.map.width*(2*v->history->model.elements));v->fiber=(size_t)((y-l.map.y)/l.cell_height);v->pick_events++;return true;}
  }
 }
 if(e->type==SDL_MOUSEMOTION&&v->scrubbing){seek_timeline(v,l.timeline,e->motion.x);return true;}
 if(e->type==SDL_MOUSEBUTTONUP){
  if(v->scrubbing&&e->button.button==SDL_BUTTON_LEFT){
   seek_timeline(v,l.timeline,e->button.x);
   v->scrubbing=false;
   return true;
  }
  if(v->dragging&&e->button.button==v->drag_button){v->dragging=false;return true;}
 }
 if(e->type==SDL_MOUSEMOTION&&v->dragging){v->pan_x+=e->motion.xrel;v->pan_y+=e->motion.yrel;return true;}

 return false;
}
void ss_beam_advance(SSBeamView *v,double seconds){
 if(!v->history||!v->playing||!isfinite(seconds)||seconds<0)return;
 v->cursor=fmin(v->history->count-1,v->cursor+fmin(seconds,.25)*4);size_t frame=(size_t)v->cursor;
 if(frame!=v->frame)v->frame_events++;v->frame=frame;if(frame+1==v->history->count)v->playing=false;
}
cJSON *ss_beam_readback(const SSBeamView *v){
 if(!v->history)return NULL;cJSON *o=ss_beam_result_json(v->history,v->frame);if(!o)return NULL;
 cJSON_AddStringToObject(o,"inspection_kind","sequential_plastic_beam");cJSON_AddNumberToObject(o,"section",(double)v->section);cJSON_AddNumberToObject(o,"fiber",(double)v->fiber);
 cJSON_AddStringToObject(o,"quantity",ss_beam_quantity(v->quantity));cJSON_AddStringToObject(o,"units",ss_beam_units(v->quantity));bool available;double value=ss_beam_value(v,v->frame,v->section,v->fiber,&available);
 if(available)cJSON_AddNumberToObject(o,"value",value);else cJSON_AddNullToObject(o,"value");
 double low,high;ss_beam_range(v,&low,&high);cJSON_AddNumberToObject(o,"range_min",low);cJSON_AddNumberToObject(o,"range_max",high);cJSON_AddBoolToObject(o,"shared_scale",v->shared);cJSON_AddBoolToObject(o,"playing",v->playing);cJSON_AddBoolToObject(o,"deformed",v->deformed);cJSON_AddNumberToObject(o,"magnification",v->magnification);
 cJSON_AddNumberToObject(o,"frame_events",v->frame_events);cJSON_AddNumberToObject(o,"pick_events",v->pick_events);cJSON_AddNumberToObject(o,"field_events",v->field_events);cJSON_AddNumberToObject(o,"reload_events",v->reload_events);return o;
}
