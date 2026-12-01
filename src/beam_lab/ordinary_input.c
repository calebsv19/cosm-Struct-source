#include "ordinary_ui.h"
#include "lab.h"
#include "../scene_lab/lab.h"
#include <string.h>
void ss_ui_begin(SSOrdinaryUi *u,uint64_t identity,int width,int height,double scroll){
 if(u->identity!=identity){ss_ui_cancel(u);u->interaction.focused_id=0;}
 else if(u->width!=width||u->height!=height||u->scroll!=scroll){unsigned focus=u->interaction.focused_id;ss_ui_cancel(u);u->interaction.focused_id=focus;}
 u->identity=identity;u->width=width;u->height=height;u->scroll=scroll;u->count=0;
}
void ss_ui_add(SSOrdinaryUi *u,unsigned id,KitRenderRect rect,bool enabled){
 if(rect.width>0&&rect.height>0&&u->count<SS_UI_CONTROL_CAP)u->controls[u->count++]=(KitUiInteractionControl){id,rect,enabled};
}
void ss_ui_finish(SSOrdinaryUi *u){KitUiInteractionEvent e={.type=KIT_UI_INTERACTION_SYNC};KitUiInteractionResult r;(void)kit_ui_interaction_route(&u->interaction,u->controls,u->count,&e,&r);}
void ss_ui_cancel(SSOrdinaryUi *u){KitUiInteractionEvent e={.type=KIT_UI_INTERACTION_CANCEL};KitUiInteractionResult r;(void)kit_ui_interaction_route(&u->interaction,u->controls,u->count,&e,&r);}
void ss_lab_ui_sync(SSLab *lab,int w,int h){
 SSOrdinaryUi *u=&lab->ordinary;
 if(u->width&&(u->width!=w||u->height!=h)){lab->slider=0;lab->preset_drag=false;lab->view.dragging=false;}
 uint64_t identity=1u+(uint64_t)lab->selected_preset*4u+lab->browser+2u*lab->history_mode+((uint64_t)lab->requested.epoch<<8);
 ss_ui_begin(u,identity,w,h,lab->browser?lab->preset_scroll:0);
 if(lab->browser){SSLabPresetList l=ss_lab_preset_list(h,SS_LAB_PRESETS,lab->preset_scroll);for(unsigned i=0;i<SS_LAB_PRESETS;i++){
  double top=l.top+i*l.row-l.scroll,bottom=top+l.row-2;if(top<l.top)top=l.top;if(bottom>l.top+l.height)bottom=l.top+l.height;
  ss_ui_add(u,i+1,(KitRenderRect){30,(float)top,(float)w-90,(float)(bottom-top)},true);
 }}else if(!lab->scene_mode&&!lab->history_mode){
  ss_ui_add(u,SS_UI_PRESETS,(KitRenderRect){w-174,12,144,36},true);
  if(!lab->history_mode){if(lab->requested.plastic){ss_ui_add(u,SS_UI_UNLOAD,(KitRenderRect){w-345,500,285,45},true);ss_ui_add(u,SS_UI_COOL,(KitRenderRect){w-345,550,285,40},true);}
   ss_ui_add(u,SS_UI_RUN,(KitRenderRect){w-345,600,285,45},true);ss_ui_add(u,SS_UI_RESET,(KitRenderRect){w-345,655,285,45},true);
  }
 }
 ss_ui_finish(u);
}
void ss_scene_ui_sync(SSSceneLab *s,int w,int h){
 SSOrdinaryUi *u=&s->ordinary;if(u->width&&(u->width!=w||u->height!=h))s->slider=0;ss_ui_begin(u,s->minimum_revision,w,h,0);
 ss_ui_add(u,SS_UI_PRESETS,(KitRenderRect){w-174,12,144,36},true);
 bool ready=!s->requested_scene.vibration||(s->vibration_run&&s->accepted_revision==s->requested_revision);
 ss_ui_add(u,SS_UI_RUN,(KitRenderRect){w-345,s->requested_scene.surface||s->requested_scene.vibration?500:430,285,50},ready);ss_ui_finish(u);
}
bool ss_ui_event(SSOrdinaryUi *u,const SDL_Event *native,unsigned *action){
 *action=0;
 if(native->type==SDL_KEYDOWN&&native->key.keysym.sym!=SDLK_TAB&&native->key.keysym.sym!=SDLK_RETURN&&native->key.keysym.sym!=SDLK_KP_ENTER&&native->key.keysym.sym!=SDLK_SPACE)ss_ui_cancel(u);
 if(native->type==SDL_MOUSEWHEEL||(native->type==SDL_MOUSEBUTTONDOWN&&native->button.button!=SDL_BUTTON_LEFT)){ss_ui_cancel(u);return false;}
 KitUiInteractionEvent e;KitUiInteractionResult r;if(!kit_ui_interaction_event_from_sdl(native,&e))return false;
 if(kit_ui_interaction_route(&u->interaction,u->controls,u->count,&e,&r).code!=CORE_OK)return false;
 *action=r.activated_id;return r.consumed!=0;
}
