#include "accuracy.h"
#include "sections.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
bool ss_accuracy_set(CoreStructuralNonlinearFrame *owner,const cJSON *request,CoreStructuralDiagnostic *d){
 const cJSON *method=cJSON_GetObjectItemCaseSensitive(request,"integrator");
 if(method){
  if(!cJSON_IsString(method)||!method->valuestring||(strcmp(method->valuestring,"newmark")&&strcmp(method->valuestring,"dormand_prince5")&&strcmp(method->valuestring,"dormand_prince5_events"))){snprintf(d->message,sizeof(d->message),"Invalid nonlinear integrator");return false;}
  CoreStructuralNonlinearIntegrator kind=!strcmp(method->valuestring,"newmark")?CORE_STRUCTURAL_NONLINEAR_NEWMARK:(!strcmp(method->valuestring,"dormand_prince5")?CORE_STRUCTURAL_NONLINEAR_DORMAND_PRINCE5:CORE_STRUCTURAL_NONLINEAR_DORMAND_PRINCE5_EVENTS);
  if(core_structural_nonlinear_frame_set_integrator(owner,kind,d)!=CORE_STRUCTURAL_OK)return false;
 }
 const cJSON *o=cJSON_GetObjectItemCaseSensitive(request,"accuracy");if(!o)return true;
 const char *keys[]={"time_tolerance_scale","maximum_substep_s","maximum_trials","maximum_bisections"};
 double scale=0,step=0,trials=0,depth=12;double maximum=method&&strcmp(method->valuestring,"newmark")?28:16;
 if(!ss_json_object(o,keys,cJSON_HasObjectItem(o,keys[3])?4:3)||!ss_json_number(o,keys[0],&scale)||!ss_json_number(o,keys[1],&step)||!ss_json_number(o,keys[2],&trials)||trials<1023||trials>16383||floor(trials)!=trials||(cJSON_HasObjectItem(o,keys[3])&&(!ss_json_number(o,keys[3],&depth)||depth<12||depth>maximum||floor(depth)!=depth))){snprintf(d->message,sizeof(d->message),"Invalid transient accuracy controls");return false;}
 CoreStructuralNonlinearAccuracy a={scale,step,(size_t)trials,(unsigned)depth};
 return core_structural_nonlinear_frame_set_accuracy(owner,&a,d)==CORE_STRUCTURAL_OK;
}
cJSON *ss_accuracy_report(const CoreStructuralNonlinearFrame *owner){
 const CoreStructuralNonlinearAccuracyReport *r=core_structural_nonlinear_frame_accuracy_report(owner);cJSON *o=cJSON_CreateObject();
 cJSON_AddNumberToObject(o,"rk_stage_evaluations",(double)r->rk_stage_evaluations);cJSON_AddNumberToObject(o,"stage_switch_refinements",(double)r->stage_switch_refinements);
 cJSON_AddNumberToObject(o,"root_localizations",(double)r->root_localizations);cJSON_AddNumberToObject(o,"root_probes",(double)r->root_probes);
 cJSON_AddNumberToObject(o,"maximum_root_width_s",r->maximum_root_width_s);cJSON_AddNumberToObject(o,"last_root_lower_s",r->last_root_lower_s);cJSON_AddNumberToObject(o,"last_root_upper_s",r->last_root_upper_s);
 cJSON_AddNumberToObject(o,"trials",(double)r->trials);cJSON_AddNumberToObject(o,"time_refinements",(double)r->time_refinements);
 cJSON_AddNumberToObject(o,"work_refinements",(double)r->work_refinements);cJSON_AddNumberToObject(o,"switch_refinements",(double)r->switch_refinements);cJSON_AddNumberToObject(o,"ceiling_refinements",(double)r->ceiling_refinements);cJSON_AddNumberToObject(o,"event_leaf_steps",(double)r->event_leaf_steps);
 cJSON_AddNumberToObject(o,"minimum_accepted_step_s",r->minimum_accepted_step_s);cJSON_AddNumberToObject(o,"maximum_accepted_step_s",r->maximum_accepted_step_s);cJSON_AddNumberToObject(o,"maximum_accepted_time_ratio",r->maximum_accepted_time_ratio);return o;
}
