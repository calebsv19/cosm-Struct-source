#include "controls.h"
#include "../desktop/study_controller.h"
#include "../desktop/history_controls.h"
#include "../input/navigation.h"
#include "kit_ui_window_sdl.h"
#include <stdio.h>
void ss_workbench_ui_cancel(SSWorkbenchView *v){ss_ui_cancel(&v->ordinary);v->dragging=v->ui_scrubbing=false;}
void ss_workbench_ui_controller(SSWorkbenchView *v,const SSStudyController *c){
 v->ui_epoch=c->epoch;v->ui_study=!v->history.root&&(c->study_path[0]||v->study.root);
 /* Presentation mirrors admission; the controller remains authoritative. */
 v->ui_can_validate=!c->closing&&c->study_path[0]&&c->reader.pid<=0&&c->reader.out_fd<=2;
 v->ui_can_run=!c->closing&&c->validated_sha[0]&&c->study_path[0]&&!c->pending&&c->worker.pid<=0&&c->worker.out_fd<=2&&c->worker.err_fd<=2&&c->reader.pid<=0;
 v->ui_can_cancel=!c->closing&&c->worker.pid>0;
}
void ss_workbench_ui_sync(SSWorkbenchView *v,const SSInspection *s,int w,int h){
 SSOrdinaryUi *u=&v->ordinary;uint64_t identity=v->history.root?(uint64_t)(uintptr_t)v->history.root:((uint64_t)v->ui_epoch<<32)|s->generation;
 if(u->identity!=identity||(u->width&&(u->width!=w||u->height!=h)))ss_workbench_ui_cancel(v);
 ss_ui_begin(u,identity,w,h,v->show_cases?v->case_scroll:0);
 ss_ui_add(u,SS_WB_RESULTS,(KitRenderRect){24,43,82,30},s->root!=NULL);
 ss_ui_add(u,SS_WB_FIELD,(KitRenderRect){112,43,190,30},s->root!=NULL);
 ss_ui_add(u,SS_WB_SHAPE,(KitRenderRect){308,43,100,30},s->root!=NULL);
 ss_ui_add(u,SS_WB_FIT,(KitRenderRect){414,43,52,30},s->root!=NULL);
 ss_ui_add(u,SS_WB_LABELS,(KitRenderRect){472,43,70,30},s->root!=NULL);
 int n=v->history.root?cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v->history.root,"frames")):cJSON_GetArraySize(ss_study_cases(&v->study));
 ss_ui_add(u,SS_WB_PREV,(KitRenderRect){550,43,40,30},v->history.root?v->history.selected>0:n>0);
 if(v->history.root)ss_ui_add(u,SS_WB_PLAY,(KitRenderRect){596,43,84,30},n>1);
 else ss_ui_add(u,SS_WB_BASELINE,(KitRenderRect){596,43,84,30},n>0);
 ss_ui_add(u,SS_WB_NEXT,(KitRenderRect){686,43,40,30},v->history.root?(int)v->history.selected+1<n:n>0);
 ss_ui_add(u,SS_WB_SCALE,(KitRenderRect){732,43,140,30},v->history.root||v->study.root);
 float x=w-308;
 if(ss_workbench_has_study(v)){
  ss_ui_add(u,SS_WB_TABLE,(KitRenderRect){x,84,80,30},v->study.root!=NULL);ss_ui_add(u,SS_WB_COMPARE,(KitRenderRect){x+86,84,90,30},v->study.root!=NULL);ss_ui_add(u,SS_WB_DIAGNOSTICS,(KitRenderRect){x+182,84,98,30},true);
  ss_ui_add(u,SS_WB_VALIDATE,(KitRenderRect){x,122,86,30},v->ui_can_validate);ss_ui_add(u,SS_WB_RUN,(KitRenderRect){x+92,122,80,30},v->ui_can_run);ss_ui_add(u,SS_WB_CANCEL,(KitRenderRect){x+178,122,102,30},v->ui_can_cancel);
  ss_ui_add(u,SS_WB_GOVERNING,(KitRenderRect){x,160,280,30},s->root!=NULL);
  if(v->show_cases)for(int i=v->case_scroll;i<cJSON_GetArraySize(ss_study_cases(&v->study));i++){float y=294+(i-v->case_scroll)*44;if(y+42>h-134)break;ss_ui_add(u,SS_WB_CASE+(unsigned)i,(KitRenderRect){x,y,280,42},ss_study_bundle(&v->study,(unsigned)i)!=NULL);}
 }else if(v->history.root)ss_ui_add(u,SS_WB_GOVERNING,(KitRenderRect){x,h-80,280,30},true);
 ss_ui_finish(u);
}
bool ss_workbench_event(SSWorkbenchView *v,SSInspection *s,const SDL_Event *e){
 if(e->type==SDL_MOUSEMOTION){v->mouse_x=e->motion.x;v->mouse_y=e->motion.y;}else if(e->type==SDL_MOUSEBUTTONDOWN||e->type==SDL_MOUSEBUTTONUP){v->mouse_x=e->button.x;v->mouse_y=e->button.y;}
 ss_workbench_ui_sync(v,s,(int)(v->view.width+SS_VIEW_RIGHT),(int)(v->view.height+SS_VIEW_BOTTOM));
 if(e->type==SDL_QUIT||kit_ui_window_event_invalidates_sdl(e)){ss_workbench_ui_cancel(v);return false;}
 if(e->type==SDL_KEYDOWN||e->type==SDL_MOUSEWHEEL||(e->type==SDL_MOUSEBUTTONDOWN&&e->button.button!=SDL_BUTTON_LEFT))v->ui_scrubbing=false;
 if(e->type==SDL_KEYDOWN&&(e->key.keysym.mod&KMOD_GUI))return false;
 unsigned action=0;bool used=ss_ui_event(&v->ordinary,e,&action);
 if(action>=SS_WB_CASE&&action<SS_WB_CASE+64){v->study_action=100+(int)(action-SS_WB_CASE);return true;}
 SDL_Event key={0};if(action){key.type=SDL_KEYDOWN;
  key.key.keysym.sym=action==SS_WB_RESULTS?SDLK_r:action==SS_WB_FIELD?SDLK_RIGHTBRACKET:action==SS_WB_SHAPE?SDLK_d:action==SS_WB_FIT?SDLK_f:action==SS_WB_LABELS?SDLK_l:action==SS_WB_PREV?(v->history.root?SDLK_LEFT:SDLK_PAGEUP):action==SS_WB_NEXT?(v->history.root?SDLK_RIGHT:SDLK_PAGEDOWN):action==SS_WB_SCALE?SDLK_s:action==SS_WB_PLAY?SDLK_SPACE:action==SS_WB_BASELINE?SDLK_b:action==SS_WB_TABLE?SDLK_t:action==SS_WB_COMPARE?SDLK_c:action==SS_WB_DIAGNOSTICS?SDLK_i:action==SS_WB_VALIDATE?SDLK_v:action==SS_WB_RUN?SDLK_RETURN:action==SS_WB_CANCEL?SDLK_x:SDLK_g;e=&key;
 }else if(used)return true;
 bool history=ss_history_event(v,s,e);if(!history)ss_navigation_event(v,s,e);return history||action!=0;
}
bool ss_workbench_ui_text(KitRenderContext *ctx,KitRenderFrame *f,SSGeometryFrame *store,const SSWorkbenchView *v,int w,int h,float x,float y,const char *text){
 float width=w-x-24;if(x>=w-320){y+=ss_workbench_panel_shift(v);width=w-x-24;}else if(y>76)width=v->view.x+v->view.width-x-8;
 if(width<1||y+22>h)return true;return ss_ui_label(ctx,f,store,(KitRenderRect){x,y,width,22},text,false);
}
bool ss_workbench_ui_draw(KitRenderContext *ctx,KitRenderFrame *f,SSGeometryFrame *store,const SSWorkbenchView *v,const SSInspection *s){
 bool ok=true;char field[160];
 const SSQuantity *q=ss_quantity(ss_string(s->root,"profile"),v->physical.quantity);const char *name=v->history.root?ss_history_quantity(v->physical.quantity):q?q->name:"Unavailable";
 snprintf(field,sizeof(field),"Field: %s",name);
 unsigned ids[]={SS_WB_RESULTS,SS_WB_FIELD,SS_WB_SHAPE,SS_WB_FIT,SS_WB_LABELS,SS_WB_PREV,SS_WB_NEXT,SS_WB_SCALE,SS_WB_PLAY,SS_WB_BASELINE,SS_WB_TABLE,SS_WB_COMPARE,SS_WB_DIAGNOSTICS,SS_WB_VALIDATE,SS_WB_RUN,SS_WB_CANCEL,SS_WB_GOVERNING};
 const char *labels[]={"Results",field,v->physical.deformation?"Deformed":"Reference","Fit","Labels","<",">",v->history.root?(v->history.shared?"Shared scale":"Sample scale"):(v->study.shared?"Shared scale":"Case scale"),v->history.playing?"Pause":"Play","Baseline","Cases","Compare","Diagnostics","Validate","Run","Cancel","Governing"};
 bool selected[]={v->physical.results,false,v->physical.deformation,false,v->labels,false,false,v->history.root?v->history.shared:v->study.shared,v->history.playing,v->study.baseline_mode,v->show_cases,v->show_comparison,v->diagnostics,false,false,false,false};
 for(unsigned i=0;i<17;i++)ok=ss_ui_button(ctx,f,store,&v->ordinary,ids[i],labels[i],selected[i])&&ok;
 if(v->history.root){KitRenderRect rail=ss_workbench_timeline(v);float y=rail.y+rail.height/2;KitRenderLineCommand line={{rail.x,y},{rail.x+rail.width,y},4,{105,123,145,255},kit_render_identity_transform()};ok=kit_render_push_line(f,&line).code==CORE_OK&&ok;int n=cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v->history.root,"frames")),ticks=n<64?n:64;
  for(int i=0;i<ticks;i++){float x=rail.x+(ticks>1?(float)i/(ticks-1):0)*rail.width;KitRenderRectCommand mark={{x-1,y-4,2,8},0,{220,228,240,255},kit_render_identity_transform()};ok=kit_render_push_rect(f,&mark).code==CORE_OK&&ok;}
  float x=rail.x+(n>1?(float)v->history.selected/(n-1):0)*rail.width;KitRenderRectCommand cursor={{x-4,y-8,8,16},0,{255,216,90,255},kit_render_identity_transform()};ok=kit_render_push_rect(f,&cursor).code==CORE_OK&&ok;
 }
 return ok;
}
