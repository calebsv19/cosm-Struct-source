/* Thermal history admission and labels; never numerical stepping or interpolation. */
#include "view.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static bool integer(const cJSON *o,const char *key,double low,double high){const cJSON *x=cJSON_GetObjectItemCaseSensitive(o,key);return cJSON_IsNumber(x)&&isfinite(x->valuedouble)&&x->valuedouble>=low&&x->valuedouble<=high&&floor(x->valuedouble)==x->valuedouble;}
bool s3_thermal(const cJSON *r){return !strcmp(ss_string(r,"inspection_kind"),"thermal_quasistatic");}
bool s3_thermal_valid(const cJSON *r){
 if(!s3_thermal(r))return !cJSON_HasObjectItem(r,"inspection_kind");
 const cJSON *frames=cJSON_GetObjectItemCaseSensitive(r,"frames"),*f;int n=cJSON_GetArraySize(frames);if(n<1||n>64)return false;
 const char *initial_key=s3_assembly(r)?"initial_case":"initial_sample";
 double last_sample=-1,last_time=-1;bool found=!cJSON_HasObjectItem(r,initial_key);
 if(!found&&!integer(r,initial_key,0,s3_assembly(r)?63:1000))return false;
 cJSON_ArrayForEach(f,frames){const cJSON *t=cJSON_GetObjectItemCaseSensitive(f,"thermal_sample"),*seconds=cJSON_GetObjectItemCaseSensitive(f,"time_s"),*cells=cJSON_GetObjectItemCaseSensitive(f,"cells");
  if(!integer(t,"sample",0,1000)||!integer(t,"time_num",0,9007199254740991.)||!integer(t,"time_den",1,9007199254740991.)||!cJSON_IsNumber(seconds)||!cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(f,"tick"))||!cJSON_IsArray(cells)||cJSON_GetArraySize(cells)<1||cJSON_GetArraySize(cells)>64)return false;
  if(s3_assembly(r)!=cJSON_HasObjectItem(f,"assembly")||!s3_thermal_frame_valid(f))return false;
  double sample=cJSON_GetObjectItemCaseSensitive(t,"sample")->valuedouble,time=cJSON_GetObjectItemCaseSensitive(t,"time_num")->valuedouble/cJSON_GetObjectItemCaseSensitive(t,"time_den")->valuedouble;
  if(sample<=last_sample||time<=last_time||seconds->valuedouble!=time)return false;
  last_sample=sample;last_time=time;
  if(!found&&sample==cJSON_GetObjectItemCaseSensitive(r,initial_key)->valuedouble)found=true;
 }
 const cJSON *other=cJSON_GetObjectItemCaseSensitive(r,"comparison");if(other){const cJSON *other_frames=cJSON_GetObjectItemCaseSensitive(other,"frames");int i=0;cJSON_ArrayForEach(f,frames){if(!cJSON_Compare(cJSON_GetObjectItemCaseSensitive(f,"thermal_sample"),cJSON_GetObjectItemCaseSensitive(cJSON_GetArrayItem(other_frames,i++),"thermal_sample"),1))return false;}}
 return found;
}
void s3_thermal_label(const S3View *v,char *out,size_t cap){if(s3_assembly(v->root)){const cJSON *t=cJSON_GetObjectItemCaseSensitive(s3_frame(v),"thermal_sample");snprintf(out,cap,"Assembly case %.0f | %.0f/%.0f s | %d source bindings | %s",cJSON_GetObjectItemCaseSensitive(t,"case_index")->valuedouble,cJSON_GetObjectItemCaseSensitive(t,"time_num")->valuedouble,cJSON_GetObjectItemCaseSensitive(t,"time_den")->valuedouble,cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(t,"sources")),v->playing?"PLAY":"PAUSED");return;}const cJSON *t=cJSON_GetObjectItemCaseSensitive(s3_frame(v),"thermal_sample");snprintf(out,cap,"Case %u/%d | TS9 sample %.0f | %.0f/%.0f s | quasi-static | %s",v->frame+1,cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v->root,"frames")),cJSON_GetObjectItemCaseSensitive(t,"sample")->valuedouble,cJSON_GetObjectItemCaseSensitive(t,"time_num")->valuedouble,cJSON_GetObjectItemCaseSensitive(t,"time_den")->valuedouble,v->playing?"PLAY":"PAUSED");}
