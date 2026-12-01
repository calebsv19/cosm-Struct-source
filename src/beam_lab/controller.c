#include "lab.h"
#include "../softening_beam/lab.h"
#include "plastic.h"
#include "../plastic_frame/lab.h"
#include "../scene_lab/lab.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#ifndef SS_GUI_SOURCE_ROOT
#define SS_GUI_SOURCE_ROOT "."
#endif
bool ss_lab_init(SSLab *lab){memset(lab,0,sizeof(*lab));ss_beam_view_init(&lab->view);lab->view.show_presets=true;lab->browser=true;return ss_lab_worker_start(&lab->worker);}
void ss_lab_destroy(SSLab *lab){ss_sb_destroy(lab->softening_beam);ss_pf_destroy(lab->plastic_frame);cJSON_Delete(lab->material_document);ss_scene_lab_destroy(lab->scene);ss_lab_worker_stop(&lab->worker);ss_beam_view_destroy(&lab->view);}
static bool submit(SSLab *lab,SSLabParameters p){
 uint64_t revision=ss_lab_worker_request(&lab->worker,p);
 if(!revision){snprintf(lab->error,sizeof(lab->error),"History input queue full; target refused, slow down and retry");return false;}
 lab->requested=p;lab->requested_revision=revision;lab->requests++;return true;
}
bool ss_lab_set(SSLab *lab,double load,double position){
 if(lab->history_mode||lab->browser||!isfinite(load)||load<0||load>(lab->requested.plastic?SS_LAB_PLASTIC_MAX_LOAD:5000)||!isfinite(position)||position<.05||position>.95||(lab->requested.plastic&&position!=.5))return false;
 SSLabParameters p=lab->requested;p.load_n=load;p.position=position;return submit(lab,p);
}
bool ss_lab_temperature(SSLab *lab,double temperature,double gradient){
 if(lab->history_mode||lab->browser||!isfinite(temperature)||temperature<(lab->requested.plastic?-100:-10)||temperature>(lab->requested.plastic?200:50)||!isfinite(gradient)||fabs(gradient)>(lab->requested.plastic&&lab->requested.support==2?160:40))return false;
 SSLabParameters p=lab->requested;p.temperature_c=temperature;p.gradient_k=gradient;return submit(lab,p);
}
void ss_lab_reset(SSLab *lab){
 lab->ramping=false;lab->slider=lab->plastic_ramp=0;lab->peak_load=0;lab->refused=0;lab->refusal[0]=0;
 SSLabParameters p=lab->requested;p.epoch++;p.temperature_c=20;p.gradient_k=0;p.load_n=p.plastic?0:1000;p.position=.5;
 if(submit(lab,p))lab->minimum_revision=lab->requested_revision;
}
void ss_lab_unload(SSLab *lab){
 if(!lab->requested.plastic||lab->browser||lab->history_mode)return;
 /* Do not bypass queued peaks. Start the unload leg after all admitted input
  * reaches its exact final revision, then ramp from that committed force. */
 lab->plastic_ramp=2;lab->ramping=true;lab->ramp_seconds=-1;lab->slider=0;
}
bool ss_lab_scene_open(SSLab *lab,const char *path){CoreStructuralDiagnostic d={0};cJSON *root=ss_experiment_read_json(path,&d);const cJSON *schema=cJSON_GetObjectItemCaseSensitive(root,"schema");bool softening=cJSON_IsString(schema)&&!strcmp(schema->valuestring,"structural_sim_softening_beam_experiment_v1");bool plastic=cJSON_IsString(schema)&&!strcmp(schema->valuestring,"structural_sim_plastic_experiment_v1");bool frame=cJSON_IsString(schema)&&!strcmp(schema->valuestring,"structural_sim_plastic_frame_experiment_v1");bool comparison=cJSON_IsString(schema)&&!strcmp(schema->valuestring,"structural_sim_material_beam_experiment_v1");cJSON_Delete(root);if(softening)return ss_sb_open(lab,path);if(frame||comparison){bool ok=ss_pf_open(lab,path);if(ok)lab->softening_beam_mode=false;return ok;}if(plastic){bool ok=ss_lab_material_open(lab,path);if(ok)lab->softening_beam_mode=false;return ok;}if(!lab->scene)lab->scene=ss_scene_lab_create();if(!lab->scene||!ss_scene_lab_open(lab->scene,path))return false;lab->softening_beam_mode=false;lab->plastic_frame_mode=false;lab->scene_mode=true;lab->browser=lab->history_mode=false;lab->selected_preset=lab->scene->requested_scene.vibration?10:lab->scene->requested_scene.surface?9:8;lab->ramping=false;return true;}
bool ss_lab_select(SSLab *lab,unsigned preset){
 if(preset>=SS_LAB_PRESETS)return false;
 if(preset==28){bool ok=ss_pf_open(lab,SS_GUI_SOURCE_ROOT "/examples/cyclic_plastic_beam.json");if(ok)lab->softening_beam_mode=false;return ok;}
 if(preset==26||preset==27){bool ok=ss_pf_open(lab,preset==26?SS_GUI_SOURCE_ROOT "/examples/large_rotation_frame.json":SS_GUI_SOURCE_ROOT "/examples/mechanism_frame.json");if(ok)lab->softening_beam_mode=false;return ok;}
 if(preset==25){bool ok=ss_pf_open(lab,SS_GUI_SOURCE_ROOT "/examples/progressive_frame.json");if(ok)lab->softening_beam_mode=false;return ok;}
 if(preset==24){bool ok=ss_pf_open(lab,SS_GUI_SOURCE_ROOT "/examples/joint_failure_frame.json");if(ok)lab->softening_beam_mode=false;return ok;}
 if(preset==23){bool ok=ss_pf_open(lab,SS_GUI_SOURCE_ROOT "/examples/yielding_joint_comparison.json");if(ok)lab->softening_beam_mode=false;return ok;}
 if(preset==22){bool ok=ss_pf_open(lab,SS_GUI_SOURCE_ROOT "/examples/semi_rigid_joint_comparison.json");if(ok)lab->softening_beam_mode=false;return ok;}
 if(preset==21){bool ok=ss_pf_open(lab,SS_GUI_SOURCE_ROOT "/examples/frame_break_motion.json");if(ok)lab->softening_beam_mode=false;return ok;}
 if(preset==20){bool ok=ss_pf_open(lab,SS_GUI_SOURCE_ROOT "/examples/redundant_frame_failure.json");if(ok)lab->softening_beam_mode=false;return ok;}
 if(preset==19)return ss_sb_open(lab,SS_GUI_SOURCE_ROOT "/examples/beam_separation.json");
 if(preset==18)return ss_sb_open(lab,SS_GUI_SOURCE_ROOT "/examples/softening_beam.json");
 lab->softening_beam_mode=false;
 if(preset>=12){const char *files[]={"material_beam_thin","material_beam_deep","material_beam_onset","material_panel_12","material_panel_18","material_panel_24"};char path[4096];snprintf(path,sizeof(path),"%s/examples/%s.json",SS_GUI_SOURCE_ROOT,files[preset-12]);bool ok=ss_lab_scene_open(lab,path);if(ok)lab->selected_preset=preset;return ok;}
 if(preset==11)return ss_pf_open(lab,SS_GUI_SOURCE_ROOT "/examples/plastic_frame_portal.json");
 if(preset==6||preset==7)return ss_lab_material_open(lab,preset==6?SS_GUI_SOURCE_ROOT "/examples/material_steel_beam.json":SS_GUI_SOURCE_ROOT "/examples/material_restrained_beam.json");
 if(preset==10)return ss_lab_scene_open(lab,SS_GUI_SOURCE_ROOT "/examples/bridge_vibration_experiment.json");
 if(preset==9)return ss_lab_scene_open(lab,SS_GUI_SOURCE_ROOT "/examples/material_cabinet.json");
 if(preset==8)return ss_lab_scene_open(lab,SS_GUI_SOURCE_ROOT "/examples/bridge_serviceability_experiment.json");
 cJSON_Delete(lab->material_document);lab->material_document=NULL;lab->material_path[0]=0;memset(&lab->requested.material_profile,0,sizeof(lab->requested.material_profile));
 lab->scene_mode=false;
 lab->ramping=false;lab->slider=0;lab->preset_drag=false;lab->view.playing=false;
 if(preset>=3&&preset<6){const char *files[]={"beam_plastic_springback","beam_thermal_springback","beam_restrained_heat_cool"};char path[4096];snprintf(path,sizeof(path),"%s/examples/%s.json",SS_GUI_SOURCE_ROOT,files[preset-3]);
  if(!ss_beam_view_open(&lab->view,path)){snprintf(lab->error,sizeof(lab->error),"%s",lab->view.notice);return false;}
  snprintf(lab->history_path,sizeof(lab->history_path),"%s",path);lab->plastic_frame_mode=false;lab->history_mode=true;lab->browser=false;lab->selected_preset=preset;return true;
 }
 SSBeamHistory *empty=calloc(1,sizeof(*empty));if(!empty)return false;
 lab->plastic_frame_mode=false;free(lab->view.history);lab->view.history=empty;lab->view.frame=lab->view.fiber=lab->view.section=0;lab->view.zoom=1;lab->view.pan_x=lab->view.pan_y=0;lab->view.deformed=true;lab->view.magnification=preset>=6?10:preset==0?50:preset==1?200:1000;
 lab->browser=lab->history_mode=false;lab->selected_preset=preset;lab->requested.support=preset>=6?(preset==7?2:0):preset;lab->requested.plastic=preset>=6;lab->accepted_revision=0;lab->error[0]=0;
 ss_lab_reset(lab);return lab->requested_revision!=0;
}
bool ss_lab_accept(SSLab *lab,const SSLabSolution *completed){
 SSLabSolution solution=*completed;
 if(lab->browser||lab->history_mode||solution.revision<lab->minimum_revision||solution.revision>lab->requested_revision||solution.revision<lab->settled_revision||solution.revision<lab->accepted_revision||(solution.ok&&solution.revision==lab->accepted_revision)){lab->discarded++;return false;}
 lab->settled_revision=solution.revision;lab->refused=solution.refused;snprintf(lab->refusal,sizeof(lab->refusal),"%s",solution.refusal);
 if(!solution.ok&&solution.revision==lab->requested_revision)snprintf(lab->error,sizeof(lab->error),"%s",solution.error);
 uint64_t accepted=solution.accepted_revision?solution.accepted_revision:(solution.ok?solution.revision:0);
 if(accepted<lab->minimum_revision||accepted<=lab->accepted_revision)return false;
 SSBeamHistory *h=lab->view.history;h->model=solution.model;h->result[0]=solution.result;h->count=1;h->thermal=true;h->law=solution.law;
 snprintf(h->title,sizeof(h->title),"%s",ss_lab_preset_name(solution.parameters.plastic?(solution.parameters.support==2?7:6):solution.parameters.support));snprintf(h->label[0],80,solution.parameters.plastic?"Committed plastic equilibrium":"Independent thermoelastic equilibrium");lab->accepted=solution.parameters;lab->accepted_revision=accepted;lab->peak_load=solution.peak_load;lab->published++;if(solution.ok)lab->error[0]=0;return true;
}
void ss_lab_poll(SSLab *lab){ss_pf_poll(lab->plastic_frame);ss_scene_lab_poll(lab->scene);SSLabSolution solution;if(ss_lab_worker_poll(&lab->worker,&solution))ss_lab_accept(lab,&solution);}
static void slider(SSLab *lab,int x){
 double start=lab->view.width-345,width=285,t=fmin(1,fmax(0,(x-start)/width));
 if(lab->slider==1)ss_lab_set(lab,(lab->requested.plastic?SS_LAB_PLASTIC_MAX_LOAD:5000)*t,lab->requested.position);
 if(lab->slider==2)ss_lab_set(lab,lab->requested.load_n,fmin(.95,.05+.9*t));
 if(lab->slider==3)ss_lab_temperature(lab,lab->requested.plastic?-100+300*t:-10+60*t,lab->requested.gradient_k);
 if(lab->slider==4)ss_lab_temperature(lab,lab->requested.temperature_c,(2*t-1)*(lab->requested.plastic&&lab->requested.support==2?160:40));
}
bool ss_lab_event(SSLab *lab,const SDL_Event *e){
 if(e->type==SDL_KEYDOWN&&(e->key.keysym.mod&KMOD_GUI))return false;
 if(lab->softening_beam_mode&&!lab->browser){if(e->type==SDL_KEYDOWN&&e->key.keysym.sym==SDLK_F5)return ss_sb_open(lab,lab->softening_beam->path);bool handled=ss_sb_event(lab->softening_beam,e,lab->view.width,lab->view.height);if(lab->softening_beam->browser){lab->softening_beam->browser=false;lab->browser=true;}return handled;}

 if(lab->plastic_frame_mode&&!lab->browser){if(lab->plastic_frame->doc.comparison&&e->type==SDL_KEYDOWN&&!e->key.repeat){SDL_Keycode k=e->key.keysym.sym;if(k==SDLK_LEFTBRACKET||k==SDLK_RIGHTBRACKET)return ss_material_beam_edit(lab,(e->key.keysym.mod&KMOD_SHIFT)?"width_m":"depth_m",k==SDLK_LEFTBRACKET?-.005:.005);if(k==SDLK_COMMA||k==SDLK_PERIOD)return ss_material_beam_edit(lab,"span_m",k==SDLK_COMMA?-.25:.25);}bool handled=ss_pf_event(lab->plastic_frame,e,lab->view.width,lab->view.height);if(lab->plastic_frame->open_browser){lab->plastic_frame->open_browser=false;lab->browser=true;}return handled;}
 ss_lab_ui_sync(lab,lab->view.width,lab->view.height?lab->view.height:900);
 if(!lab->scene_mode||lab->browser){unsigned action=0;bool consumed=ss_ui_event(&lab->ordinary,e,&action);
  if(action>=1&&action<=SS_LAB_PRESETS)return ss_lab_select(lab,action-1);
  if(action==SS_UI_PRESETS){lab->browser=true;lab->ramping=lab->view.playing=false;lab->slider=0;return true;}
  if(action){SDL_Event key={0};key.type=SDL_KEYDOWN;key.key.keysym.sym=action==SS_UI_RUN?SDLK_SPACE:action==SS_UI_UNLOAD?SDLK_u:action==SS_UI_COOL?SDLK_c:SDLK_r;
   /* Existing domain shortcut bodies remain the only action implementation. */
   unsigned focus=lab->ordinary.interaction.focused_id;lab->ordinary.interaction.focused_id=0;bool result=ss_lab_event(lab,&key);lab->ordinary.interaction.focused_id=focus;return result;
  }
  if(consumed)return true;
 }

 if(lab->scene_mode&&!lab->browser){bool handled=ss_scene_lab_event(lab->scene,e,lab->view.width);if((e->type==SDL_KEYDOWN&&!e->key.repeat&&e->key.keysym.sym==SDLK_p)||lab->scene->open_browser){lab->scene->open_browser=false;lab->browser=true;lab->scene->playing=false;lab->scene->sweeping=false;lab->scene->slider=0;ss_ui_cancel(&lab->scene->ordinary);return true;}return handled;}
 if(lab->history_mode&&!lab->browser){
  if(e->type==SDL_KEYDOWN&&!e->key.repeat&&e->key.keysym.sym==SDLK_p){lab->browser=true;lab->view.playing=false;lab->view.scrubbing=lab->view.dragging=false;ss_ui_cancel(&lab->view.ordinary);return true;}
  bool handled=ss_beam_ui_event(&lab->view,e);if(lab->view.open_presets){lab->view.open_presets=false;lab->browser=true;}return handled;
 }
 if(e->type==SDL_KEYDOWN&&!e->key.repeat){
  SDL_Keycode key=e->key.keysym.sym;
  if(key==SDLK_p){lab->browser=true;lab->ramping=false;lab->view.playing=false;lab->slider=0;return true;}
  if(lab->browser&&key==SDLK_0)return ss_lab_select(lab,9);
  if(lab->browser&&key>=SDLK_1&&key<=SDLK_9)return ss_lab_select(lab,(unsigned)(key-SDLK_1));
  if(!lab->browser&&!lab->history_mode){
   if(key==SDLK_r){ss_lab_reset(lab);return true;}
   if(key==SDLK_c&&lab->requested.plastic){lab->plastic_ramp=3;lab->ramping=true;lab->ramp_seconds=-1;lab->slider=0;return true;}
   if(key==SDLK_u&&lab->requested.plastic){ss_lab_unload(lab);return true;}
   if(key==SDLK_SPACE&&lab->requested.plastic){if(lab->ramping)lab->ramping=false;else{lab->plastic_ramp=1;lab->ramp_seconds=-1;lab->ramping=true;}return true;}
   if(key==SDLK_SPACE){if(lab->ramping)lab->ramping=false;else{lab->ramp_target=lab->requested.load_n;lab->ramp_temperature=lab->requested.temperature_c;lab->ramp_gradient=lab->requested.gradient_k;lab->ramp_seconds=0;lab->ramping=true;lab->requested.temperature_c=20;lab->requested.gradient_k=0;ss_lab_set(lab,0,lab->requested.position);lab->minimum_revision=lab->requested_revision;}return true;}
   if(!lab->requested.plastic&&(key==SDLK_LEFT||key==SDLK_RIGHT))return ss_lab_set(lab,lab->requested.load_n,fmin(.95,fmax(.05,lab->requested.position+(key==SDLK_RIGHT?.01:-.01))));
   if(key==SDLK_UP||key==SDLK_DOWN)return ss_lab_set(lab,fmin(lab->requested.plastic?SS_LAB_PLASTIC_MAX_LOAD:5000,fmax(0,lab->requested.load_n+(key==SDLK_UP?50:-50))),lab->requested.position);
  }
 }
 if(e->type==SDL_MOUSEBUTTONDOWN&&e->button.button==SDL_BUTTON_LEFT){int x=e->button.x,y=e->button.y;

  if(lab->browser){SSLabPresetList list=ss_lab_preset_list(lab->view.height,SS_LAB_PRESETS,lab->preset_scroll);
   if(list.maximum&&x>=lab->view.width-55&&x<=lab->view.width-25&&y>=list.top&&y<list.top+list.height){lab->preset_drag=true;lab->preset_scroll=ss_lab_preset_thumb(list,y);return true;}
   return false;}
  if(!lab->history_mode&&x>=lab->view.width-360&&x<=lab->view.width-40){
   if(y>=200&&y<=250)lab->slider=1;else if(!lab->requested.plastic&&y>=320&&y<=370)lab->slider=2;else if(y>=(lab->requested.plastic?330:425)&&y<=(lab->requested.plastic?375:465))lab->slider=3;else if(y>=(lab->requested.plastic?415:525)&&y<=(lab->requested.plastic?460:565))lab->slider=4;
   if(lab->slider){lab->ramping=false;slider(lab,x);return true;}

  }
 }
 if(lab->browser&&e->type==SDL_MOUSEWHEEL){SSLabPresetList list=ss_lab_preset_list(lab->view.height,SS_LAB_PRESETS,lab->preset_scroll);lab->preset_scroll=fmin(list.maximum,fmax(0,list.scroll-e->wheel.y*list.row));return true;}
 if(lab->browser&&lab->preset_drag&&e->type==SDL_MOUSEMOTION){lab->preset_scroll=ss_lab_preset_thumb(ss_lab_preset_list(lab->view.height,SS_LAB_PRESETS,lab->preset_scroll),e->motion.y);return true;}
 if(e->type==SDL_MOUSEMOTION&&lab->slider){slider(lab,e->motion.x);return true;}
 if(e->type==SDL_MOUSEBUTTONUP&&e->button.button==SDL_BUTTON_LEFT){lab->slider=0;lab->preset_drag=false;return true;}
 if(lab->history_mode)return ss_beam_event(&lab->view,e);
 if(!lab->browser&&!lab->history_mode){
  /* Live experiments have no historical timeline/fiber picking in the HUD. */
  if(e->type==SDL_MOUSEBUTTONDOWN&&e->button.button==SDL_BUTTON_LEFT)return false;
  if(e->type==SDL_MOUSEBUTTONDOWN||e->type==SDL_MOUSEWHEEL){int x,y;if(e->type==SDL_MOUSEWHEEL)SDL_GetMouseState(&x,&y);else{x=e->button.x;y=e->button.y;}
   KitRenderRect v=ss_ui_viewport(lab->view.width,lab->view.height);if(x<v.x||x>=v.x+v.width||y<v.y||y>=v.y+v.height)return false;
  }
 }
 if(!lab->browser&&(e->type!=SDL_KEYDOWN||e->key.keysym.sym==SDLK_d||e->key.keysym.sym==SDLK_MINUS||e->key.keysym.sym==SDLK_EQUALS||e->key.keysym.sym==SDLK_f))return ss_beam_event(&lab->view,e);
 return false;
}
void ss_lab_advance(SSLab *lab,double seconds){
 if(lab->softening_beam_mode&&!lab->browser){ss_sb_advance(lab->softening_beam,seconds);return;}
 if(lab->plastic_frame_mode&&!lab->browser){ss_pf_advance(lab->plastic_frame,seconds);return;}
 if(lab->scene_mode&&!lab->browser){ss_scene_lab_advance(lab->scene,seconds);return;}
 if(lab->history_mode){ss_beam_advance(&lab->view,seconds);return;}
 if(lab->browser||!lab->ramping||!isfinite(seconds)||seconds<0)return;
 if(lab->requested.plastic){
  if(lab->ramp_seconds<0){if(lab->settled_revision!=lab->requested_revision||!lab->accepted_revision)return;lab->requested=lab->accepted;lab->ramp_start=lab->accepted.load_n;lab->ramp_temperature=lab->accepted.temperature_c;lab->ramp_gradient=lab->accepted.gradient_k;lab->ramp_seconds=0;}
  double next=fmin(4,lab->ramp_seconds+fmin(seconds,.1));if(next>4-1e-12)next=4;
  double target=lab->plastic_ramp==1?SS_LAB_PLASTIC_MAX_LOAD:0;
  if(lab->plastic_ramp==3){if(!ss_lab_temperature(lab,lab->ramp_temperature+(20-lab->ramp_temperature)*next/4,lab->ramp_gradient*(1-next/4)))return;}
  else if(!ss_lab_set(lab,lab->ramp_start+(target-lab->ramp_start)*next/4,.5))return;
  lab->ramp_seconds=next;
  if(next>=4){if(lab->plastic_ramp==1){lab->plastic_ramp=2;lab->ramp_seconds=-1;}else lab->ramping=false;}
  return;
 }
 lab->ramp_seconds=fmin(4,lab->ramp_seconds+fmin(seconds,.1));if(lab->ramp_seconds>4-1e-12)lab->ramp_seconds=4;double t=lab->ramp_seconds/4;lab->requested.temperature_c=20+(lab->ramp_temperature-20)*t;lab->requested.gradient_k=lab->ramp_gradient*t;ss_lab_set(lab,lab->ramp_target*t,lab->requested.position);if(lab->ramp_seconds>=4)lab->ramping=false;
}
cJSON *ss_lab_readback(const SSLab *lab){
 if(lab->softening_beam_mode&&!lab->browser)return ss_sb_readback(lab->softening_beam);
 if(lab->plastic_frame_mode&&!lab->browser)return ss_pf_readback(lab->plastic_frame);
 if(lab->scene_mode&&!lab->browser)return ss_scene_lab_readback(lab->scene);
 if(lab->history_mode&&!lab->browser)return ss_beam_readback(&lab->view);
 cJSON *o=cJSON_CreateObject();cJSON_AddStringToObject(o,"schema","structural_sim_beam_lab_v1");cJSON_AddBoolToObject(o,"browser",lab->browser);cJSON_AddNumberToObject(o,"preset",lab->selected_preset);cJSON_AddNumberToObject(o,"requested_revision",(double)lab->requested_revision);cJSON_AddNumberToObject(o,"accepted_revision",(double)lab->accepted_revision);
 cJSON_AddNumberToObject(o,"requested_load_n",lab->requested.load_n);cJSON_AddNumberToObject(o,"requested_position",lab->requested.position);cJSON_AddNumberToObject(o,"accepted_load_n",lab->accepted.load_n);cJSON_AddNumberToObject(o,"accepted_position",lab->accepted.position);cJSON_AddNumberToObject(o,"requested_temperature_c",lab->requested.temperature_c);cJSON_AddNumberToObject(o,"requested_gradient_k",lab->requested.gradient_k);cJSON_AddNumberToObject(o,"accepted_temperature_c",lab->accepted.temperature_c);cJSON_AddNumberToObject(o,"accepted_gradient_k",lab->accepted.gradient_k);cJSON_AddBoolToObject(o,"ramping",lab->ramping);cJSON_AddNumberToObject(o,"slider",lab->slider);
 cJSON_AddBoolToObject(o,"plastic",lab->requested.plastic);cJSON_AddNumberToObject(o,"epoch",(double)lab->requested.epoch);cJSON_AddNumberToObject(o,"peak_load_n",lab->peak_load);
 cJSON_AddNumberToObject(o,"refused_steps",lab->refused);cJSON_AddStringToObject(o,"last_refusal",lab->refusal);cJSON_AddNumberToObject(o,"settled_revision",(double)lab->settled_revision);
 cJSON_AddNumberToObject(o,"requests",lab->requests);cJSON_AddNumberToObject(o,"published",lab->published);cJSON_AddStringToObject(o,"error",lab->error);
 if(!lab->browser&&lab->accepted.material_profile.enabled)cJSON_AddItemToObject(o,"material_assignment",ss_material_assignment_json(&lab->accepted.material_profile));
 cJSON_AddStringToObject(o,"material_path",lab->material_path);cJSON_AddStringToObject(o,"save_scope","Setup and controls only; reopening starts virgin material history");
 if(!lab->browser&&lab->view.history&&lab->view.history->count)cJSON_AddItemToObject(o,"accepted",ss_beam_result_json(lab->view.history,0));return o;
}
