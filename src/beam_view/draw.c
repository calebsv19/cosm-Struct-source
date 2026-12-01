#include "../app/profile.h"
#include "view.h"
#include "layout.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
static const KitRenderColor ink={220,228,240,255},muted={105,123,145,255},gold={255,216,90,255};
static bool box(KitRenderFrame *f,double x,double y,double w,double h,KitRenderColor color){KitRenderRectCommand c={{(float)x,(float)y,(float)w,(float)h},0,color,kit_render_identity_transform()};return kit_render_push_rect(f,&c).code==CORE_OK;}
static bool line(KitRenderFrame *f,double x,double y,double ex,double ey,double thick,KitRenderColor color){KitRenderLineCommand c={{(float)x,(float)y},{(float)ex,(float)ey},(float)thick,color,kit_render_identity_transform()};return kit_render_push_line(f,&c).code==CORE_OK;}
static KitRenderColor color(double value,double low,double high,bool available){
 if(!available)return muted;
 double t=high>low?(value-low)/(high-low):.5;t=fmin(1,fmax(0,t));
 return (KitRenderColor){(uint8_t)(65+190*t),(uint8_t)(150-75*fabs(2*t-1)),(uint8_t)(245-180*t),255};
}
void ss_beam_position(const CoreStructuralFiberBeamResult *r,size_t e,double t,double L,double *u,double *v){
 const double *d=&r->displacement[3*e];*u=(1-t)*d[0]+t*d[3];
 *v=(1-3*t*t+2*t*t*t)*d[1]+L*(t-2*t*t+t*t*t)*d[2]+(3*t*t-2*t*t*t)*d[4]+L*(-t*t+t*t*t)*d[5];
}
static bool beam(KitRenderFrame *f,const SSBeamView *v,double width,double height,double low,double high){
 const SSBeamHistory *h=v->history;const CoreStructuralFiberBeamResult *r=&h->result[v->frame];double total=0;for(size_t e=0;e<h->model.elements;e++)total+=h->model.length_m[e];
 double mag=v->deformed?v->magnification:0,minx=0,maxx=total,miny=0,maxy=0;
 for(size_t i=0;i<h->count;i++)for(size_t e=0;e<h->model.elements;e++)for(size_t j=0;j<=32;j++){
  double u,y;ss_beam_position(&h->result[i],e,j/32.,h->model.length_m[e],&u,&y);miny=fmin(miny,mag*y);maxy=fmax(maxy,mag*y);minx=fmin(minx,mag*u);maxx=fmax(maxx,total+mag*u);
 }
 double scale=fmin((width-70)/fmax(maxx-minx,1e-12),(height-50)/fmax(maxy-miny,.1*total))*v->zoom;
 double cx=30+width/2+v->pan_x,cy=140+height/2+v->pan_y;
 double x0=cx-(minx+maxx)*scale/2,y0=cy+(miny+maxy)*scale/2;
 bool ok=kit_render_push_set_clip(f,(KitRenderRect){30,140,(float)width,(float)height}).code==CORE_OK;
 ok=line(f,x0,y0,x0+total*scale,y0,1,muted)&&ok;
 double x=0;
 for(size_t e=0;e<h->model.elements;e++){
  double L=h->model.length_m[e];
  for(size_t j=0;j<32;j++){
   double t=j/32.,tn=(j+1)/32.,u,y,un,yn;ss_beam_position(r,e,t,L,&u,&y);ss_beam_position(r,e,tn,L,&un,&yn);
   bool available;double value=ss_beam_value(v,v->frame,2*e+(t>=.5),v->fiber,&available);
   ok=line(f,x0+(x+L*t+mag*u)*scale,y0-mag*y*scale,x0+(x+L*tn+mag*un)*scale,y0-mag*yn*scale,3,color(value,low,high,available))&&ok;
  }
  for(size_t g=0;g<2;g++){
   double t=.5+(g?1:-1)/sqrt(12),u,y;ss_beam_position(r,e,t,L,&u,&y);bool selected=2*e+g==v->section;
   ok=box(f,x0+(x+L*t+mag*u)*scale-3,y0-mag*y*scale-3,selected?9:6,selected?9:6,selected?gold:ink)&&ok;
  }
  x+=L;
 }
 return kit_render_push_clear_clip(f).code==CORE_OK&&ok;
}
static bool chart(KitRenderContext *ctx,KitRenderFrame *f,SSGeometryFrame *text,const SSBeamView *v,double x,double y,double width,double height){
 size_t p=v->section*v->history->model.fibers+v->fiber;double emin=0,emax=0,smin=0,smax=0;
 for(size_t i=0;i<v->history->count;i++){const CoreStructuralUniaxialState *s=&v->history->result[i].material[p];emin=fmin(emin,s->strain);emax=fmax(emax,s->strain);smin=fmin(smin,s->stress_pa);smax=fmax(smax,s->stress_pa);}
 double de=fmax(emax-emin,1e-12),ds=fmax(smax-smin,1);bool ok=true;char row[160];
 snprintf(row,sizeof(row),"Selected point: mechanical strain [%.4g, %.4g] vs stress [%.4g, %.4g] Pa",emin,emax,smin,smax);ok=ss_ui_label(ctx,f,text,(KitRenderRect){x,y-28,width,24},row,false)&&ok;
 ok=box(f,x,y,width,height,(KitRenderColor){18,24,33,255})&&ok;
 for(size_t i=1;i<v->history->count;i++){
  const CoreStructuralUniaxialState *a=&v->history->result[i-1].material[p],*b=&v->history->result[i].material[p];
  ok=line(f,x+8+(a->strain-emin)/de*(width-16),y+height-8-(a->stress_pa-smin)/ds*(height-16),x+8+(b->strain-emin)/de*(width-16),y+height-8-(b->stress_pa-smin)/ds*(height-16),2,i<=v->frame?ink:muted)&&ok;
 }
 const CoreStructuralUniaxialState *s=&v->history->result[v->frame].material[p];
 return box(f,x+8+(s->strain-emin)/de*(width-16)-4,y+height-8-(s->stress_pa-smin)/ds*(height-16)-4,8,8,gold)&&ok;
}
bool ss_beam_draw(KitRenderContext *ctx,SSBeamView *v,int w,int h){
 if(!v->history||w<1050||h<760)return false;ss_beam_ui_sync(v,w,h);
 KitRenderCommand *commands=calloc(8192,sizeof(*commands));char (*labels)[SS_TEXT_BYTES]=calloc(256,SS_TEXT_BYTES);if(!commands||!labels){free(commands);free(labels);return false;}
 KitRenderCommandBuffer buffer={commands,8192,0};KitRenderFrame f;SSGeometryFrame text={labels,0,256,true};
 bool ok=kit_render_begin_frame(ctx,(unsigned)w,(unsigned)h,&buffer,&f).code==CORE_OK;if(!ok){free(commands);free(labels);return false;}
 #define TEXT(x,y,s) do {ok=ss_ui_label(ctx,&f,&text,(KitRenderRect){x,y,(x)>=w-375?330:w-440-((x)-30),24},s,false)&&ok;}while(0)
 SSBeamLayout layout=ss_beam_layout(w,h,v->history->model.fibers);double width=layout.beam.width,beamheight=layout.beam.height,maptop=layout.map.y,cellh=layout.cell_height,side=layout.side;char row[160];
 const SSBeamHistory *history=v->history;const CoreStructuralFiberBeamResult *r=&history->result[v->frame];size_t p=v->section*history->model.fibers+v->fiber;const CoreStructuralUniaxialState *s=&r->material[p];
 ok=box(&f,0,0,w,h,(KitRenderColor){20,25,34,255})&&ok;ok=box(&f,side-15,140,375,h-170,(KitRenderColor){31,40,52,255})&&ok;
 ok=ss_ui_label(ctx,&f,&text,(KitRenderRect){24,16,w-230,24},SS_APP_DISPLAY_NAME " | Recorded beam history",false)&&ok;if(v->show_presets)ok=ss_ui_button(ctx,&f,&text,&v->ordinary,SS_UI_PRESETS,"Presets · P",false)&&ok;
 if(history->frozen)snprintf(row,sizeof(row),"%s | frozen TS9 thermal/plastic | source %.12s",history->title,history->thermal_source_sha256);
 else snprintf(row,sizeof(row),"%s | %s | %.12s",history->title,history->thermal?"Prescribed thermal + mechanical":"Mechanical plasticity",history->sha256);TEXT(24,43,row);
 ok=ss_ui_button(ctx,&f,&text,&v->ordinary,SS_BEAM_PREV,"‹",false)&&ok;
 ok=ss_ui_button(ctx,&f,&text,&v->ordinary,SS_BEAM_PLAY,v->playing?"Pause":"Play",v->playing)&&ok;
 ok=ss_ui_button(ctx,&f,&text,&v->ordinary,SS_BEAM_NEXT,"›",false)&&ok;
 snprintf(row,sizeof(row),"Field: %s",ss_beam_quantity(v->quantity));ok=ss_ui_button(ctx,&f,&text,&v->ordinary,SS_BEAM_FIELD,row,false)&&ok;
 ok=ss_ui_button(ctx,&f,&text,&v->ordinary,SS_BEAM_SCALE,v->shared?"All steps scale":"This step scale",v->shared)&&ok;
 ok=ss_ui_button(ctx,&f,&text,&v->ordinary,SS_BEAM_SHAPE,v->deformed?"Deformed":"Reference",v->deformed)&&ok;
 ok=ss_ui_button(ctx,&f,&text,&v->ordinary,SS_BEAM_FIT,"Fit",false)&&ok;
 double low,high;ss_beam_range(v,&low,&high);ok=beam(&f,v,width,beamheight,low,high)&&ok;
 snprintf(row,sizeof(row),"%s [%s] | range %.5g .. %.5g | %s | deformation x%.4g",ss_beam_quantity(v->quantity),ss_beam_units(v->quantity),low,high,v->shared?"all increments":"current increment",v->deformed?v->magnification:0);TEXT(30,maptop-25,row);
 double cellw=width/(2*history->model.elements);
 for(size_t section=0;section<2*history->model.elements;section++)for(size_t fiber=0;fiber<history->model.fibers;fiber++){
  bool available;double value=ss_beam_value(v,v->frame,section,fiber,&available);double x=30+section*cellw,y=maptop+fiber*cellh;
  ok=box(&f,x,y,cellw-1,cellh-1,color(value,low,high,available))&&ok;
  if(section==v->section&&fiber==v->fiber){ok=line(&f,x,y,x+cellw-1,y,2,gold)&&ok;ok=line(&f,x,y+cellh-2,x+cellw-1,y+cellh-2,2,gold)&&ok;}
 }
 snprintf(row,sizeof(row),"Click grid: columns = %zu Gauss sections, rows = %zu authored fibers | gray = unavailable",2*history->model.elements,history->model.fibers);TEXT(30,maptop+cellh*history->model.fibers+7,row);
 double charttop=layout.chart.y;ok=chart(ctx,&f,&text,v,30,charttop,width,layout.chart.height)&&ok;
 ok=line(&f,30,h-66,30+width,h-66,4,muted)&&ok;
 for(size_t i=0;i<history->count;i++){double x=30+(history->count>1?(double)i/(history->count-1):0)*width;ok=box(&f,x-2,h-70,4,8,ink)&&ok;}
 double cursor=30+(history->count>1?(double)v->frame/(history->count-1):0)*width;ok=box(&f,cursor-5,h-74,10,16,gold)&&ok;
 if(history->frozen)snprintf(row,sizeof(row),"%s | %zu/%zu | TS9 sample %llu | t=%llu/%llu s | frozen quasi-static",v->playing?"PLAY":"PAUSED",v->frame+1,history->count,(unsigned long long)history->sample[v->frame],(unsigned long long)history->time_num[v->frame],(unsigned long long)history->time_den[v->frame]);
 else snprintf(row,sizeof(row),"%s | increment %zu/%zu | %s | sequential quasi-static (no physical clock)",v->playing?"PLAY":"PAUSED",v->frame+1,history->count,history->label[v->frame]);TEXT(30,h-112,row);
 ok=ss_ui_label(ctx,&f,&text,(KitRenderRect){24,h-30,w-48,24},v->notice,false)&&ok;
 int y=158;
 #define ROW(...) do {snprintf(row,sizeof(row),__VA_ARGS__);TEXT(side,y,row);y+=25;}while(0)
 ROW("Section %zu/%zu | fiber %zu/%zu",v->section+1,2*history->model.elements,v->fiber+1,history->model.fibers);
 ROW("Element %zu | Gauss %zu",v->section/2+1,v->section%2+1);
 ROW("Fiber y %.6g m | A %.6g m2",history->model.fiber_y_m[v->fiber],history->model.fiber_area_m2[v->fiber]);
 ROW("Stress %.9g Pa",s->stress_pa);ROW("Plastic strain %.9g",s->plastic_strain);ROW("Accumulated plastic %.9g",s->accumulated_plastic_strain);
 ROW("Mechanical strain %.9g",s->strain);ROW("Total strain %.9g",s->strain+r->thermal_strain[p]);
 if(history->thermal){ROW("Temperature %.9g K",r->temperature_k[p]);ROW("Thermal strain %.9g",r->thermal_strain[p]);ROW("Reference %.6g K | alpha %.5g /K",history->law.reference_k[v->fiber],history->law.expansion_per_k[v->fiber]);}else{ROW("Temperature / thermal strain: N/A");}
 ROW("Curvature %.9g 1/m",r->curvature_per_m[v->section]);ROW("N %.8g N | M %.8g N m",r->axial_force_n[v->section],r->moment_nm[v->section]);
 ROW("Tip ux %.9g m",r->displacement[3*history->model.elements]);ROW("Tip uy %.9g m",r->displacement[3*history->model.elements+1]);ROW("Tip rotation %.9g rad",r->displacement[3*history->model.elements+2]);
 ROW("Elastic energy %.8g J",r->elastic_energy_j);ROW("Hardening energy %.8g J",r->hardening_energy_j);ROW("Plastic dissipation %.8g J",r->dissipation_j);ROW("Constitutive work %.8g J",r->internal_work_j);
 ROW("Iterations %zu | residual %.4g N",r->iterations,r->residual_n);ROW("Moment residual %.4g N m",r->residual_nm);
 TEXT(side,h-92,"Small-displacement beam; discrete fibers");TEXT(side,h-68,"Cmd+O Open | F5 Reload | -/+ Magnify");TEXT(side,h-44,"[/] Field | Arrows / PgUp / PgDn Select");
 ok=kit_render_end_frame(ctx,&f).code==CORE_OK&&ok;free(labels);free(commands);return ok&&text.valid;
 #undef ROW
 #undef TEXT
}
