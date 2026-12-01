#include "history.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
static const char *keys[]={"u_0","u_1","u_2","v_0","v_1","v_2","a_0","a_1","a_2","stress_pa_0","stress_pa_1","stress_pa_2","utilization","deflection_m","deflection_utilization","constraint_0","constraint_1","constraint_2","joint_force_0","joint_force_1","joint_force_2","moment_0","moment_1","moment_2"};
const char *ss_history_quantity(unsigned q){return keys[q%24];}
const cJSON *ss_history_frame(const SSHistory *h){return cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(h->root,"frames"),(int)h->selected);}
static double num(const cJSON *o,const char *key){const cJSON *v=cJSON_GetObjectItemCaseSensitive(o,key);return cJSON_IsNumber(v)?v->valuedouble:NAN;}
double ss_history_value(const cJSON *p,unsigned q,bool *ok){q%=24;const char *key=keys[q];unsigned kind=(unsigned)num(p,"kind");*ok=false;if(kind==0&&(q<9||(q>=15&&q<18))&&(q%3)>=(unsigned)num(p,"components"))return 0;unsigned expected=q<9||(q>=15&&q<18)?0:(q>=18&&q<21)?3:2;if((q<9||(q>=15&&q<21))&&kind!=expected)return 0;if(q>=21&&kind!=1&&kind!=2)return 0;if(q>=9&&q<12&&kind!=1&&kind!=2)return 0;if(q==12&&!cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(p,"stress_assessed")))return 0;if(q==14&&!cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(p,"deflection_assessed")))return 0;if(q==13&&kind!=0&&kind!=1)return 0;if(q>=18&&q<21&&!cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(p,"force_assessed")))return 0;
 const cJSON *v;if(q==12||q==13||q==14)v=cJSON_GetObjectItemCaseSensitive(p,key);else{char base[48];snprintf(base,sizeof(base),"%s",key);char *last=strrchr(base,'_');if(!last)return 0;unsigned c=(unsigned)strtoul(last+1,NULL,10);*last=0;v=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(p,base),(int)c);}*ok=cJSON_IsNumber(v)&&isfinite(v->valuedouble);return *ok?v->valuedouble:0;
}
static void exact_numbers(cJSON *v){for(cJSON *p=v;p;p=p->next){if(cJSON_IsNumber(p)){char bytes[40];snprintf(bytes,sizeof(bytes),p->valuedouble==0&&signbit(p->valuedouble)?"-0.0":"%.17g",p->valuedouble);cJSON *raw=cJSON_CreateRaw(bytes);if(raw){p->type=cJSON_Raw;p->valuestring=raw->valuestring;raw->valuestring=NULL;cJSON_Delete(raw);}}if(p->child)exact_numbers(p->child);}}
char *ss_history_print(const cJSON *value){cJSON *copy=cJSON_Duplicate(value,1);if(!copy)return NULL;exact_numbers(copy);char *bytes=cJSON_PrintUnformatted(copy);cJSON_Delete(copy);return bytes;}
/* The offline reader verifies provenance; this boundary also protects direct
 * bundle consumers before the renderer dereferences physical vectors. */
static bool fields_valid(const cJSON *inspection){
 const cJSON *points=cJSON_GetObjectItemCaseSensitive(inspection,"points"),*p;
 if(!cJSON_IsArray(points)||cJSON_GetArraySize(points)>4096)return false;
 cJSON_ArrayForEach(p,points){
  double kind=num(p,"kind"),components=num(p,"components"),index=num(p,"index");
  if(!isfinite(kind)||kind<0||kind>3||floor(kind)!=kind||!isfinite(components)||components<0||components>3||floor(components)!=components||(kind==0&&components<2)||!isfinite(index)||index<0||index>3||floor(index)!=index||!isfinite(num(p,"x_m"))||!isfinite(num(p,"y_m")))return false;
  const char *vectors[]={"u","v","a","stress_pa","constraint","joint_force","moment"};
  for(unsigned i=0;i<sizeof(vectors)/sizeof(vectors[0]);i++){
   const cJSON *vector=cJSON_GetObjectItemCaseSensitive(p,vectors[i]);
   if(!cJSON_IsArray(vector)||cJSON_GetArraySize(vector)!=3)return false;
   for(int j=0;j<3;j++){const cJSON *value=cJSON_GetArrayItem(vector,j);if(!cJSON_IsNumber(value)||!isfinite(value->valuedouble))return false;}
  }
 }
 return true;
}
bool ss_history_show(SSHistory *h,SSInspection *s,unsigned index){const cJSON *frames=cJSON_GetObjectItemCaseSensitive(h->root,"frames"),*f=cJSON_GetArrayItem(frames,(int)index);if(!f)return false;cJSON *r=cJSON_CreateObject(),*record=cJSON_CreateObject();if(!r||!record){cJSON_Delete(r);cJSON_Delete(record);return false;}
 cJSON_AddStringToObject(r,"schema","structural_sim_inspection_v1");cJSON_AddStringToObject(r,"profile",ss_string(cJSON_GetObjectItemCaseSensitive(h->root,"model"),"profile"));cJSON_AddStringToObject(r,"request_id",ss_string(h->root,"request_id"));char id[48];snprintf(id,sizeof(id),"tick-%.0f",num(cJSON_GetObjectItemCaseSensitive(f,"state"),"tick"));cJSON_AddStringToObject(r,"case_id",id);cJSON_AddStringToObject(r,"model_sha256",ss_string(h->root,"model_sha256"));cJSON_AddItemToObject(r,"model",cJSON_Duplicate(cJSON_GetObjectItemCaseSensitive(h->root,"model"),1));cJSON_AddStringToObject(r,"run_status",ss_string(h->root,"status"));cJSON_AddStringToObject(r,"case_status","dynamic");cJSON_AddBoolToObject(r,"physical_time_advance",false);cJSON_AddStringToObject(record,"status","dynamic");cJSON_AddStringToObject(record,"model_sha256",ss_string(h->root,"model_sha256"));cJSON_AddItemToObject(r,"case",record);cJSON_AddItemToObject(r,"dynamic",cJSON_Duplicate(f,1));cJSON_AddItemToObject(r,"governing",cJSON_Duplicate(cJSON_GetObjectItemCaseSensitive(h->root,"governing"),1));char *bytes=ss_history_print(r);bool ok=bytes&&ss_inspection_replace(s,bytes,strlen(bytes));free(bytes);cJSON_Delete(r);if(ok){h->selected=index;h->changes++;}return ok;
}
bool ss_history_replace(SSHistory *h,SSInspection *s,const char *bytes,size_t n){cJSON *r=ss_inspection_parse(bytes,n);const cJSON *frames=cJSON_GetObjectItemCaseSensitive(r,"frames");int count=cJSON_GetArraySize(frames);double last=-1,time=-1;
 if(strcmp(ss_string(r,"schema"),"structural_sim_dynamic_history_v1")||count<1||count>16385||!cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(r,"physical_time_advance")))goto invalid;
 for(int i=0;i<count;i++){const cJSON *f=cJSON_GetArrayItem(frames,i),*state=cJSON_GetObjectItemCaseSensitive(f,"state"),*inspection=cJSON_GetObjectItemCaseSensitive(f,"inspection");double tick=num(state,"tick"),t=num(state,"time_s");if(!isfinite(tick)||floor(tick)!=tick||tick<=last||!isfinite(t)||t<=time||strcmp(ss_string(inspection,"schema"),"structural_sim_dynamic_fields_v1")||!fields_valid(inspection))goto invalid;last=tick;time=t;}
 SSHistory candidate={.root=r,.shared=true};if(!ss_history_show(&candidate,s,0))goto invalid;cJSON_Delete(h->root);*h=candidate;return true;
invalid:cJSON_Delete(r);snprintf(h->error,sizeof(h->error),"Invalid saved history; previous state retained");return false;
}
bool ss_history_advance(SSHistory *h,SSInspection *s,double elapsed){if(!h->root||!h->playing||!isfinite(elapsed)||elapsed<0)return false;const cJSON *frames=cJSON_GetObjectItemCaseSensitive(h->root,"frames");int n=cJSON_GetArraySize(frames);double end=num(cJSON_GetObjectItemCaseSensitive(cJSON_GetArrayItem(frames,n-1),"state"),"time_s");h->cursor=fmin(end,h->cursor+elapsed);unsigned index=h->selected;while(index+1<(unsigned)n&&num(cJSON_GetObjectItemCaseSensitive(cJSON_GetArrayItem(frames,(int)index+1),"state"),"time_s")<=h->cursor)index++;if(h->cursor>=end)h->playing=false;return index!=h->selected&&ss_history_show(h,s,index);}
SSRange ss_history_range(const SSHistory *h,const SSInspection *s,unsigned q){SSRange r={0};if(h->shared){const cJSON *entry=cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(h->root,"governing"),ss_history_quantity(q));if(entry){r.low=num(cJSON_GetObjectItemCaseSensitive(entry,"minimum"),"value");r.high=num(cJSON_GetObjectItemCaseSensitive(entry,"maximum"),"value");r.count=1;}}
 else{const cJSON *points=cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(s->root,"dynamic"),"inspection"),"points"),*p; cJSON_ArrayForEach(p,points){bool ok;double v=ss_history_value(p,q,&ok);if(ok){if(!r.count)r.low=r.high=v;else{r.low=fmin(r.low,v);r.high=fmax(r.high,v);}r.count++;}}}r.observed_low=r.low;r.observed_high=r.high;if(q%24==12||q%24==14){r.low=0;r.high=fmax(1,r.high);}else{double b=fmax(fabs(r.low),fabs(r.high));r.low=-b;r.high=b;}return r;}
void ss_history_destroy(SSHistory *h){cJSON_Delete(h->root);memset(h,0,sizeof(*h));}
