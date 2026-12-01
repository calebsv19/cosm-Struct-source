#include "history_controls.h"
#include "../ui/controls.h"
#include <math.h>
#include "../render/history.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
bool ss_history_event(SSWorkbenchView *v,SSInspection *s,const SDL_Event *e){SSHistory *h=&v->history;if(!h->root)return false;const cJSON *frames=cJSON_GetObjectItemCaseSensitive(h->root,"frames");unsigned count=(unsigned)cJSON_GetArraySize(frames),index=h->selected;bool seek=false;
 KitRenderRect rail=ss_workbench_timeline(v);
 if(e->type==SDL_MOUSEBUTTONDOWN&&e->button.button==SDL_BUTTON_LEFT){if(e->button.x>=rail.x&&e->button.x<rail.x+rail.width&&e->button.y>=rail.y&&e->button.y<rail.y+rail.height){
     v->dragging=false;
     v->ui_scrubbing=true;double t=fmax(0,fmin(1,(e->button.x-rail.x)/rail.width));index=(unsigned)llround(t*(count-1));seek=true;}else if(ss_view_contains(&v->view,(float)e->button.x,(float)e->button.y)&&ss_history_pick(&v->view,s,v->physical.quantity,(float)e->button.x,(float)e->button.y,&v->selection)){v->selection_events++;return true;}}
 if(e->type==SDL_MOUSEMOTION&&v->ui_scrubbing){double t=fmax(0,fmin(1,(e->motion.x-rail.x)/rail.width));index=(unsigned)llround(t*(count-1));seek=true;}
 if(e->type==SDL_MOUSEBUTTONUP&&e->button.button==SDL_BUTTON_LEFT&&v->ui_scrubbing){
  v->ui_scrubbing=false;
  double t=fmax(0,fmin(1,(e->button.x-rail.x)/rail.width));
  index=(unsigned)llround(t*(count-1));seek=true;
 }
 if(e->type==SDL_KEYDOWN&&!e->key.repeat){SDL_Keycode key=e->key.keysym.sym;if(key==SDLK_SPACE){h->playing=!h->playing;return true;}if(key==SDLK_LEFT){index=index?index-1:0;seek=true;}if(key==SDLK_RIGHT){index=index+1<count?index+1:index;seek=true;}if(key==SDLK_END){index=count-1;seek=true;}if(key==SDLK_s){h->shared=!h->shared;return true;}if(key==SDLK_g){const cJSON *entry=cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(h->root,"governing"),ss_history_quantity(v->physical.quantity)),*maximum=cJSON_GetObjectItemCaseSensitive(entry,"maximum"),*t=cJSON_GetObjectItemCaseSensitive(maximum,"tick");if(cJSON_IsNumber(t)){double best=1e100;for(unsigned i=0;i<count;i++){const cJSON *state=cJSON_GetObjectItemCaseSensitive(cJSON_GetArrayItem(frames,(int)i),"state");double delta=cJSON_GetObjectItemCaseSensitive(state,"tick")->valuedouble-t->valuedouble;if(delta<0)delta=-delta;if(delta<best){best=delta;index=i;}}snprintf(v->notice,sizeof(v->notice),"Governing tick %.0f; showing nearest retained tick",t->valuedouble);seek=true;}}if(key==SDLK_RIGHTBRACKET){v->physical.quantity=(v->physical.quantity+1)%24;return true;}if(key==SDLK_LEFTBRACKET){v->physical.quantity=(v->physical.quantity+23)%24;return true;}if(key==SDLK_F5)return true;}
 if(seek){h->playing=false;if(ss_history_show(h,s,index)){const cJSON *state=cJSON_GetObjectItemCaseSensitive(ss_history_frame(h),"state");h->cursor=cJSON_GetObjectItemCaseSensitive(state,"time_s")->valuedouble;}return true;}return false;
}
void ss_history_proof(const char *path,const SSWorkbenchView *v,const SSInspection *s){if(!path)return;cJSON *r=ss_history_inspector(s,&v->selection,v->physical.quantity);cJSON_AddNumberToObject(r,"selected_index",v->history.selected);cJSON_AddNumberToObject(r,"changes",v->history.changes);cJSON_AddBoolToObject(r,"playing",v->history.playing);cJSON_AddBoolToObject(r,"shared",v->history.shared);cJSON_AddNumberToObject(r,"zoom",v->view.camera.zoom);cJSON_AddNumberToObject(r,"pan_x",v->view.camera.pan_x);cJSON_AddNumberToObject(r,"pan_y",v->view.camera.pan_y);cJSON_AddBoolToObject(r,"physical_time_advance",false);char *bytes=ss_history_print(r);FILE *f=fopen(path,"wb");if(f){fputs(bytes,f);fclose(f);}free(bytes);cJSON_Delete(r);}
