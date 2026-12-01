#include "layout.h"
#include "kit_ui_window_sdl.h"
void ss_beam_ui_sync(SSBeamView *v,int w,int h){
 SSOrdinaryUi *u=&v->ordinary;
 if(u->width&&(u->width!=w||u->height!=h)){v->dragging=v->scrubbing=false;}
 ss_ui_begin(u,((uint64_t)v->reload_events<<1)|v->show_presets,w,h,0);v->width=w;v->height=h;
 if(v->show_presets)ss_ui_add(u,SS_UI_PRESETS,(KitRenderRect){w-174,12,144,36},true);
 ss_ui_add(u,SS_BEAM_PREV,(KitRenderRect){30,76,54,36},v->frame>0);
 ss_ui_add(u,SS_BEAM_PLAY,(KitRenderRect){90,76,108,36},v->history&&v->history->count>1);
 ss_ui_add(u,SS_BEAM_NEXT,(KitRenderRect){204,76,54,36},v->history&&v->frame+1<v->history->count);
 ss_ui_add(u,SS_BEAM_FIELD,(KitRenderRect){276,76,218,36},true);
 ss_ui_add(u,SS_BEAM_SCALE,(KitRenderRect){506,76,150,36},true);
 ss_ui_add(u,SS_BEAM_SHAPE,(KitRenderRect){668,76,144,36},true);
 ss_ui_add(u,SS_BEAM_FIT,(KitRenderRect){824,76,76,36},true);ss_ui_finish(u);
}
bool ss_beam_ui_event(SSBeamView *v,const SDL_Event *e){
 ss_beam_ui_sync(v,v->width,v->height);
 if(kit_ui_window_event_invalidates_sdl(e)){ss_ui_cancel(&v->ordinary);v->dragging=v->scrubbing=false;return false;}
 if(e->type==SDL_KEYDOWN&&(e->key.keysym.mod&KMOD_GUI))return false;
 if(e->type==SDL_KEYDOWN||e->type==SDL_MOUSEWHEEL||(e->type==SDL_MOUSEBUTTONDOWN&&e->button.button!=SDL_BUTTON_LEFT))v->scrubbing=false;
 unsigned action=0;bool used=ss_ui_event(&v->ordinary,e,&action);
 if(action==SS_UI_PRESETS){v->open_presets=true;v->playing=v->scrubbing=v->dragging=false;return true;}
 if(action){SDL_Event key={0};key.type=SDL_KEYDOWN;
  key.key.keysym.sym=action==SS_BEAM_PREV?SDLK_LEFT:action==SS_BEAM_PLAY?SDLK_SPACE:action==SS_BEAM_NEXT?SDLK_RIGHT:action==SS_BEAM_FIELD?SDLK_RIGHTBRACKET:action==SS_BEAM_SCALE?SDLK_s:action==SS_BEAM_SHAPE?SDLK_d:SDLK_f;
  return ss_beam_event(v,&key);
 }
 if(used)return true;
 if(e->type==SDL_MOUSEWHEEL||(e->type==SDL_MOUSEBUTTONDOWN&&(e->button.button==SDL_BUTTON_RIGHT||e->button.button==SDL_BUTTON_MIDDLE))){int x,y;
  if(e->type==SDL_MOUSEWHEEL)SDL_GetMouseState(&x,&y);else{x=e->button.x;y=e->button.y;}
  if(!ss_beam_contains(ss_beam_layout(v->width,v->height,v->history?v->history->model.fibers:1).beam,x,y))return false;
 }
 return ss_beam_event(v,e);
}
