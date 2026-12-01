#include "../app/profile.h"
#include "lab.h"
#include "../softening_beam/lab.h"
#include "plastic.h"
#include "../plastic_frame/lab.h"
#include "../scene_lab/lab.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
static const KitRenderColor gold={255,211,91,255},blue={110,190,245,255},gray={112,130,150,255},green={135,225,175,255};
static bool rect(KitRenderFrame *f,double x,double y,double w,double h,KitRenderColor color){KitRenderRectCommand c={{(float)x,(float)y,(float)w,(float)h},0,color,kit_render_identity_transform()};return kit_render_push_rect(f,&c).code==CORE_OK;}
static bool line(KitRenderFrame *f,double x,double y,double ex,double ey,double width,KitRenderColor color){KitRenderLineCommand c={{(float)x,(float)y},{(float)ex,(float)ey},(float)width,color,kit_render_identity_transform()};return kit_render_push_line(f,&c).code==CORE_OK;}
static bool slider(KitRenderFrame *f,double x,double y,double width,double t){return rect(f,x,y-4,width,8,gray)&&rect(f,x,y-4,width*t,8,blue)&&rect(f,x+width*t-7,y-12,14,24,gold);}
static KitRenderColor temperature_color(double c){double t=fmin(1,fmax(0,(c+30)/100));return (KitRenderColor){(uint8_t)(70+185*t),(uint8_t)(150-55*fabs(2*t-1)),(uint8_t)(245-175*t),255};}
static bool support(KitRenderFrame *f,double x,double y,bool fixed){
 if(fixed)return line(f,x,y-35,x,y+35,5,green)&&line(f,x-12,y-35,x,y-25,2,green)&&line(f,x-12,y-10,x,y,2,green)&&line(f,x-12,y+15,x,y+25,2,green);
 return line(f,x,y+3,x-15,y+26,2,green)&&line(f,x,y+3,x+15,y+26,2,green)&&line(f,x-15,y+26,x+15,y+26,2,green);
}
static bool geometry(KitRenderFrame *f,SSLab *lab,int w,int h){
 const SSBeamView *v=&lab->view;const CoreStructuralFiberBeamModel *m=&v->history->model;const CoreStructuralFiberBeamResult *r=&v->history->result[0];KitRenderRect viewport=ss_ui_viewport(w,h);double width=viewport.width,scale=(width-120)/2*v->zoom,x0=60+v->pan_x,y0=viewport.y+viewport.height/2.+v->pan_y,mag=v->deformed?v->magnification:0;
 bool ok=kit_render_push_set_clip(f,viewport).code==CORE_OK;
 ok=line(f,x0,y0,x0+2*scale,y0,1,gray)&&ok;double x=0;
 for(size_t e=0;e<2;e++){double L=m->length_m[e];for(size_t j=0;j<48;j++){
  double q=0;for(unsigned f=0;f<16;f++)q=fmax(q,r->material[(2*e+(j>=24))*16+f].accumulated_plastic_strain);
  double t=j/48.,tn=(j+1)/48.,u,y,un,yn;ss_beam_position(r,e,t,L,&u,&y);ss_beam_position(r,e,tn,L,&un,&yn);
  ok=line(f,x0+(x+L*t+mag*u)*scale,y0-mag*y*scale,x0+(x+L*tn+mag*un)*scale,y0-mag*yn*scale,4,lab->accepted.plastic?(q>1e-12?gold:blue):temperature_color(lab->accepted.temperature_c))&&ok;
 }x+=L;}
 /* Fixed surface-temperature colors make heating/cooling visible even when
  * restraint suppresses transverse deformation. Geometry uses accepted solves. */
 double top=lab->accepted.temperature_c+lab->accepted.gradient_k/2,bottom=lab->accepted.temperature_c-lab->accepted.gradient_k/2;
 for(size_t e=0;e<2;e++)for(size_t j=0;j<48;j++){
  double L=m->length_m[e],at=e?m->length_m[0]:0,u,y,un,yn;
  ss_beam_position(r,e,j/48.,L,&u,&y);ss_beam_position(r,e,(j+1)/48.,L,&un,&yn);
  for(int face=-1;face<=1;face+=2)ok=line(f,x0+(at+L*j/48.+mag*u)*scale,y0-mag*y*scale+face*6,x0+(at+L*(j+1)/48.+mag*un)*scale,y0-mag*yn*scale+face*6,2,temperature_color(face<0?top:bottom))&&ok;
 }
 double at=x0+2*lab->accepted.position*scale,tip=y0-mag*r->displacement[4]*scale;
 if(lab->accepted.load_n>1e-9){ok=line(f,at,tip-75,at,tip-6,3,gold)&&ok;ok=line(f,at,tip-6,at-9,tip-22,3,gold)&&ok;ok=line(f,at,tip-6,at+9,tip-22,3,gold)&&ok;}
 ok=support(f,x0,y0,lab->accepted.support!=1)&&ok;if(lab->accepted.support)ok=support(f,x0+2*scale,y0,lab->accepted.support==2)&&ok;
 return kit_render_push_clear_clip(f).code==CORE_OK&&ok;
}
bool ss_lab_draw(KitRenderContext *ctx,SSLab *lab,int w,int h){
 lab->view.width=w;lab->view.height=h;ss_lab_ui_sync(lab,w,h);
 if(lab->softening_beam_mode&&!lab->browser)return ss_sb_draw(ctx,lab->softening_beam,w,h);
 if(lab->plastic_frame_mode&&!lab->browser)return ss_pf_draw(ctx,lab->plastic_frame,w,h);
 if(lab->scene_mode&&!lab->browser)return ss_scene_lab_draw(ctx,lab->scene,w,h);
 if(lab->history_mode&&!lab->browser)return ss_beam_draw(ctx,&lab->view,w,h);
 KitRenderCommand *commands=calloc(4096,sizeof(*commands));char (*labels)[SS_TEXT_BYTES]=calloc(160,SS_TEXT_BYTES);if(!commands||!labels){free(commands);free(labels);return false;}
 KitRenderCommandBuffer buffer={commands,4096,0};KitRenderFrame f;SSGeometryFrame store={labels,0,160,true};bool ok=kit_render_begin_frame(ctx,(unsigned)w,(unsigned)h,&buffer,&f).code==CORE_OK;if(!ok){free(commands);free(labels);return false;}
 #define TEXT(x,y,s) do{ok=ss_ui_experiment_text(ctx,&f,&store,w,h,x,y,s,lab->browser)&&ok;}while(0)
 char row[160];ok=rect(&f,0,0,w,h,(KitRenderColor){20,25,34,255})&&ok;
 TEXT(30,22,SS_APP_DISPLAY_NAME " | Beam experiments");
 if(lab->browser){
  TEXT(30,65,"Choose an experiment. The first three support live load, position and temperature editing.");TEXT(30,94,"The history presets inspect accepted mechanical and thermal loading / unloading paths. Press 1-9 / 0 or click a row.");
  SSLabPresetList list=ss_lab_preset_list(h,SS_LAB_PRESETS,lab->preset_scroll);lab->preset_scroll=list.scroll;
  ok=kit_render_push_set_clip(&f,(KitRenderRect){30,(float)list.top,(float)w-90,(float)list.height}).code==CORE_OK&&ok;
  for(unsigned i=0;i<SS_LAB_PRESETS;i++){double y=list.top+i*list.row-list.scroll;if(y+list.row<=list.top||y>=list.top+list.height)continue;
   ok=ss_ui_button(ctx,&f,&store,&lab->ordinary,i+1,"",i==lab->selected_preset)&&ok;
   snprintf(row,sizeof(row),"%u  %s",i+1,ss_lab_preset_name(i));
   ok=ss_ui_label(ctx,&f,&store,(KitRenderRect){46,(float)y+10,345,32},row,false)&&ok;
   ok=ss_ui_label(ctx,&f,&store,(KitRenderRect){410,(float)y+4,(float)w-490,24},ss_lab_preset_description(i),false)&&ok;
   ok=ss_ui_label(ctx,&f,&store,(KitRenderRect){410,(float)y+27,(float)w-490,24},i>=8?"LIVE EDITABLE SCENE":i>=6?"LIVE THERMOPLASTIC HISTORY":i<3?"LIVE THERMOELASTIC":"RECORDED HISTORY",true)&&ok;
  }
  ok=kit_render_push_clear_clip(&f).code==CORE_OK&&ok;
  if(list.maximum){ok=rect(&f,w-50,list.top,10,list.height,gray)&&ok;ok=rect(&f,w-52,list.thumb_top,14,list.thumb_height,blue)&&ok;}
  TEXT(30,list.top+list.height+20,"Click a row or press its number. Scroll the wheel or drag the scrollbar when more presets are available.");
  TEXT(30,h-85,"Elastic: 0-5000 N | Plastic: 0-32000 N | 2 m beam | E = 200 GPa | 50 x 100 mm section");
  TEXT(30,h-57,"Quasi-static equilibrium and prescribed temperatures; vibration and heat transport are separate simulation modes.");
 }else{
  ok=ss_ui_button(ctx,&f,&store,&lab->ordinary,SS_UI_PRESETS,"Presets · P",false)&&ok;snprintf(row,sizeof(row),"%s | %s",lab->material_document?lab->material_title:ss_lab_preset_name(lab->selected_preset),lab->requested.plastic?"committed material history":"live thermoelastic, quasi-static equilibrium");TEXT(30,65,row);
  TEXT(30,94,lab->requested.plastic?"Drag force / temperature | U Unload | C Return to 20 C | Space Cycle | R Virgin reset | P Presets":"Drag sliders | Up/Down Load | Left/Right Position | Space Ramp/Pause | R Reset | D Deform | -/+ Magnify | F Fit");
  ok=ss_ui_experiment_chrome(&f,w,h)&&ok;
  snprintf(row,sizeof(row),"Downward load: %.1f N",lab->requested.load_n);TEXT(w-345,164,row);
  ok=slider(&f,w-345,225,285,lab->requested.load_n/(lab->requested.plastic?SS_LAB_PLASTIC_MAX_LOAD:5000))&&ok;TEXT(w-345,255,"0 N");TEXT(w-105,255,lab->requested.plastic?"32000 N":"5000 N");
  if(!lab->requested.plastic){
  snprintf(row,sizeof(row),"Load position: %.1f %% of span",100*lab->requested.position);TEXT(w-345,285,row);
  ok=slider(&f,w-345,345,285,(lab->requested.position-.05)/.9)&&ok;TEXT(w-345,375,"5%");TEXT(w-90,375,"95%");
  snprintf(row,sizeof(row),"Mean temperature: %.1f C",lab->requested.temperature_c);TEXT(w-345,405,row);
  ok=slider(&f,w-345,445,285,(lab->requested.temperature_c+10)/60)&&ok;TEXT(w-345,470,"-10 C");TEXT(w-105,470,"50 C");
  snprintf(row,sizeof(row),"Top minus bottom: %+.1f K",lab->requested.gradient_k);TEXT(w-345,505,row);
  ok=slider(&f,w-345,545,285,(lab->requested.gradient_k+40)/80)&&ok;TEXT(w-345,570,"-40 K");TEXT(w-105,570,"+40 K");
  }else{
   snprintf(row,sizeof(row),"Midspan | yield %.5g MPa",lab->requested.material_profile.enabled?lab->requested.material_profile.uniaxial.yield_stress_pa/1e6:250);TEXT(w-345,285,row);
   snprintf(row,sizeof(row),"Mean temperature: %.1f C",lab->requested.temperature_c);TEXT(w-345,315,row);
   ok=slider(&f,w-345,350,285,(lab->requested.temperature_c+100)/300)&&ok;TEXT(w-345,375,"-100 C");TEXT(w-110,375,"200 C");
   double bound=lab->requested.support==2?160:40;
   snprintf(row,sizeof(row),"Top minus bottom: %+.1f K",lab->requested.gradient_k);TEXT(w-345,405,row);
   ok=slider(&f,w-345,435,285,(lab->requested.gradient_k/bound+1)/2)&&ok;
   snprintf(row,sizeof(row),"-%g K                     +%g K",bound,bound);TEXT(w-345,460,row);
   ok=ss_ui_button(ctx,&f,&store,&lab->ordinary,SS_UI_UNLOAD,"Unload over 4 seconds · U",false)&&ok;

   ok=ss_ui_button(ctx,&f,&store,&lab->ordinary,SS_UI_COOL,"Return to 20 C over 4 s · C",false)&&ok;
  }
  ok=ss_ui_button(ctx,&f,&store,&lab->ordinary,SS_UI_RUN,lab->ramping?"Pause ramp":lab->requested.plastic?"Run yield + unload (4 + 4 s)":"Run a 4-second ramp",lab->ramping)&&ok;
  ok=ss_ui_button(ctx,&f,&store,&lab->ordinary,SS_UI_RESET,lab->requested.plastic?"Clear history / virgin reset · R":"Reset to 20 C, no gradient",false)&&ok;
  snprintf(row,sizeof(row),"2 m | 50 x 100 mm | E %.5g GPa",lab->requested.material_profile.enabled?lab->requested.material_profile.uniaxial.youngs_modulus_pa/1e9:200);TEXT(w-345,725,row);TEXT(w-345,750,lab->requested.material_profile.enabled?lab->requested.material_profile.name:lab->requested.plastic?"Reset creates a new material owner":"Reference 20 C | alpha 12e-6 /K");TEXT(w-345,775,lab->requested.material_profile.enabled?"JSON / MCP | Open starts virgin":"Fresh elastic states; no heat flow");
  bool accepted=lab->view.history&&lab->view.history->count;
  if(accepted){
   ok=geometry(&f,lab,w,h)&&ok;
   const CoreStructuralFiberBeamResult *r=&lab->view.history->result[0];
   snprintf(row,sizeof(row),"Displayed: %.1f N | %.1f C | gradient %+.1f K | deformation x%.3g",lab->accepted.load_n,lab->accepted.temperature_c,lab->accepted.gradient_k,lab->view.deformed?lab->view.magnification:0);TEXT(40,h-235,row);
   if(lab->accepted.plastic){double q=0;for(unsigned p=0;p<64;p++)q=fmax(q,r->material[p].accumulated_plastic_strain);snprintf(row,sizeof(row),"Step %llu | max plastic strain %.6g | dissipation %.6g J | peak %.0f N | gold = plastic",(unsigned long long)r->step,q,r->dissipation_j,lab->peak_load);}else snprintf(row,sizeof(row),"Mean %.1f C | top %.1f C | bottom %.1f C | blue cold / red hot",lab->accepted.temperature_c,lab->accepted.temperature_c+lab->accepted.gradient_k/2,lab->accepted.temperature_c-lab->accepted.gradient_k/2);TEXT(40,h-265,row);
   snprintf(row,sizeof(row),"At load: uy %.8g m | tip uy %.8g m",r->displacement[4],r->displacement[7]);TEXT(40,h-200,row);
   snprintf(row,sizeof(row),"Reactions: left %.5g N | right %.5g N | axial %.5g N",r->reaction[1],r->reaction[7],r->reaction[0]);TEXT(40,h-165,row);
   double stress=0;for(size_t p=0;p<64;p++)stress=fmax(stress,fabs(r->material[p].stress_pa));snprintf(row,sizeof(row),"Peak sampled fiber stress %.7g Pa | elastic energy %.7g J",stress,r->elastic_energy_j);TEXT(40,h-130,row);
   snprintf(row,sizeof(row),"Accepted revision %llu | residual %.3g N / %.3g N m",(unsigned long long)lab->accepted_revision,r->residual_n,r->residual_nm);TEXT(40,h-95,row);
  }
  TEXT(30,lab->refused?h-66:h-57,lab->error[0]?lab->error:lab->accepted_revision!=lab->requested_revision?"Live preview updating; displayed values identify the last converged solve.":lab->requested.plastic?"Committed history retained. Drag force back to zero for springback; only Reset clears plastic strain.":"Up to date. Ramp moves from 20 C / zero load to slider targets; no inertia or heat transport.");
 }
 if(lab->refused&&!lab->browser&&!lab->history_mode){snprintf(row,sizeof(row),"%u refused step(s), history preserved: %.105s",lab->refused,lab->refusal);TEXT(30,h-36,row);}
 if(lab->error[0]&&lab->browser)TEXT(30,h-25,lab->error);
 ok=kit_render_end_frame(ctx,&f).code==CORE_OK&&ok;free(labels);free(commands);return ok&&store.valid;
 #undef TEXT
}
