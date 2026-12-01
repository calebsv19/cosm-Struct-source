/* Offline accepted-frame codec. Never calls a numerical create/step API. */
#include "history.h"
#include "../inspection/snapshot.h"
#include <CommonCrypto/CommonDigest.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
static void exact(cJSON *v){for(cJSON *p=v;p;p=p->next){if(cJSON_IsNumber(p)){char b[40];snprintf(b,sizeof(b),p->valuedouble==0&&signbit(p->valuedouble)?"-0.0":"%.17g",p->valuedouble);cJSON *r=cJSON_CreateRaw(b);if(r){p->type=cJSON_Raw;p->valuestring=r->valuestring;r->valuestring=NULL;cJSON_Delete(r);}}if(p->child)exact(p->child);}}
char *ss_beam_print(const cJSON *v){cJSON *copy=cJSON_Duplicate(v,1);if(!copy)return NULL;exact(copy);char *b=cJSON_PrintUnformatted(copy);cJSON_Delete(copy);return b;}
static bool fields(const cJSON *o,const char *const *names,size_t n){if(!cJSON_IsObject(o))return false;size_t count=0;for(const cJSON *p=o->child;p;p=p->next){bool found=false;for(size_t i=0;i<n;i++)if(!strcmp(p->string,names[i]))found=true;if(!found)return false;count++;}return count==n;}
static bool hexhash(const char *s){if(strlen(s)!=64)return false;for(size_t i=0;i<64;i++)if(!((s[i]>='0'&&s[i]<='9')||(s[i]>='a'&&s[i]<='f')))return false;return true;}
static bool hash(const char *s,const char *expected){unsigned char d[32];char h[65];if(strlen(expected)!=64)return false;CC_SHA256(s,(CC_LONG)strlen(s),d);for(unsigned i=0;i<32;i++)snprintf(h+2*i,3,"%02x",d[i]);return !strcmp(h,expected);}
static bool array(const cJSON *o,const char *key,double *v,size_t n){const cJSON *a=cJSON_GetObjectItemCaseSensitive(o,key);if(!cJSON_IsArray(a)||cJSON_GetArraySize(a)!=(int)n)return false;for(size_t i=0;i<n;i++){const cJSON *x=cJSON_GetArrayItem(a,(int)i);if(!cJSON_IsNumber(x)||!isfinite(x->valuedouble))return false;v[i]=x->valuedouble;}return true;}
static double number(const cJSON *o,const char *k){const cJSON *v=cJSON_GetObjectItemCaseSensitive(o,k);return cJSON_IsNumber(v)?v->valuedouble:NAN;}
static bool integer(double x){return isfinite(x)&&x>=0&&x<=9007199254740991.&&floor(x)==x;}
static bool frame(SSBeamHistory *h,size_t i,const cJSON *f,const cJSON *step){
 CoreStructuralFiberBeamResult *r=&h->result[i];size_t dofs=3*(h->model.elements+1),sections=2*h->model.elements,nf=h->model.fibers;
 if(strcmp(ss_string(f,"schema"),"structural_sim_beam_frame_v1")||strcmp(ss_string(f,"source_sha256"),h->sha256)||strcmp(ss_string(f,"core_version"),core_structural_version())||number(f,"frame")!=i||number(f,"accepted_step")!=i+1||number(f,"count")!=h->count||!cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(f,"thermal"))||strcmp(ss_string(f,"label"),ss_string(step,"label")))return false;
 snprintf(h->label[i],80,"%s",ss_string(step,"label"));r->step=i+1;r->thermal_enabled=true;r->elements=h->model.elements;r->fibers=nf;
 const char *keys[]={"displacement","applied","internal","reaction","axial_strain","curvature_per_m","axial_force_n","moment_nm"};double *out[]={r->displacement,r->applied,r->internal,r->reaction,r->axial_strain,r->curvature_per_m,r->axial_force_n,r->moment_nm};
 for(unsigned k=0;k<8;k++)if(!array(f,keys[k],out[k],k<4?dofs:sections))return false;
 const char *energies[]={"elastic_energy_j","hardening_energy_j","dissipation_j","constitutive_work_j","residual_n","residual_nm","iterations"};double values[7];for(unsigned k=0;k<7;k++){values[k]=number(f,energies[k]);if(!isfinite(values[k])||values[k]<0)return false;}
 if(!integer(values[6])||values[6]<1||values[6]>64)return false;
 r->elastic_energy_j=values[0];r->hardening_energy_j=values[1];r->dissipation_j=values[2];r->internal_work_j=values[3];r->residual_n=values[4];r->residual_nm=values[5];r->iterations=(size_t)values[6];r->correction_m=number(f,"correction_m");r->correction_rad=number(f,"correction_rad");if(!isfinite(r->correction_m)||!isfinite(r->correction_rad)||r->correction_m<0||r->correction_rad<0)return false;
 double loads[27],displacement[27],temperature[128];if(!array(step,"load",loads,dofs)||!array(step,"displacement",displacement,dofs)||!array(step,"temperature_k",temperature,h->model.elements*nf))return false;
 for(size_t k=0;k<dofs;k++)if(loads[k]!=r->applied[k]||(h->model.fixed[k]?displacement[k]!=r->displacement[k]:displacement[k]!=0))return false;
 const cJSON *points=cJSON_GetObjectItemCaseSensitive(f,"points");if(!cJSON_IsArray(points)||cJSON_GetArraySize(points)!=(int)(sections*nf))return false;
 for(size_t p=0;p<sections*nf;p++){
  const cJSON *v=cJSON_GetArrayItem(points,(int)p);CoreStructuralUniaxialState *m=&r->material[p];
  if(number(v,"section")!=p/nf||number(v,"fiber")!=p%nf||number(v,"material_step")!=i+1)return false;
  m->step=i+1;m->elastic_energy_j_m3=number(v,"elastic_energy_j_m3");m->hardening_energy_j_m3=number(v,"hardening_energy_j_m3");m->dissipation_j_m3=number(v,"dissipation_j_m3");m->work_j_m3=number(v,"work_j_m3");
  if(!isfinite(m->elastic_energy_j_m3)||!isfinite(m->hardening_energy_j_m3)||!isfinite(m->dissipation_j_m3)||!isfinite(m->work_j_m3)||m->elastic_energy_j_m3<0||m->hardening_energy_j_m3<0||m->dissipation_j_m3<0||m->work_j_m3<0)return false;
  m->stress_pa=number(v,"stress_pa");m->plastic_strain=number(v,"plastic_strain");m->accumulated_plastic_strain=number(v,"accumulated_plastic_strain");m->strain=number(v,"mechanical_strain");r->temperature_k[p]=number(v,"temperature_k");r->thermal_strain[p]=number(v,"thermal_strain");double total=number(v,"total_strain");
  if(!isfinite(m->stress_pa)||!isfinite(m->plastic_strain)||!isfinite(m->accumulated_plastic_strain)||m->accumulated_plastic_strain<0||!isfinite(m->strain)||!isfinite(total)||!isfinite(r->thermal_strain[p])||r->temperature_k[p]!=temperature[(p/nf/2)*nf+p%nf]||fabs(total-m->strain-r->thermal_strain[p])>1e-14||fabs(r->thermal_strain[p]-h->law.expansion_per_k[p%nf]*(r->temperature_k[p]-h->law.reference_k[p%nf]))>1e-14)return false;
 }
 return true;
}
bool ss_beam_frozen_replace(SSBeamHistory **accepted,const cJSON *envelope,char error[192]){
 SSBeamHistory *h=calloc(1,sizeof(*h));cJSON *payload=NULL,*doc=NULL;bool ok=false;
 const char *const envelope_keys[]={"schema","payload_json","payload_sha256"};
 const char *raw=ss_string(envelope,"payload_json");if(!fields(envelope,envelope_keys,3)||!h||!hash(raw,ss_string(envelope,"payload_sha256")))goto done;
 payload=ss_inspection_parse(raw,strlen(raw));const char *input=ss_string(payload,"document_json"),*sha=ss_string(payload,"document_sha256");if(!hash(input,sha))goto done;
 doc=ss_inspection_parse(input,strlen(input));if(strlen(input)>SS_BEAM_INPUT_BYTES||!ss_beam_parse_model(h,doc)||!h->thermal)goto done;
 double length=0,min_y=INFINITY,max_y=-INFINITY;
 for(size_t e=0;e<h->model.elements;e++){double l=h->model.length_m[e];if(l<=0||!isfinite(length+l)||length+l<=length)goto done;length+=l;}
 for(size_t f=0;f<h->model.fibers;f++){if(h->model.fiber_area_m2[f]<=0||h->model.material[f].youngs_modulus_pa<=0||h->model.material[f].yield_stress_pa<=0||h->model.material[f].hardening_modulus_pa<=0||h->law.reference_k[f]<0)goto done;min_y=fmin(min_y,h->model.fiber_y_m[f]);max_y=fmax(max_y,h->model.fiber_y_m[f]);}if(!(max_y>min_y))goto done;
 const char *const payload_keys[]={"schema","document_json","document_sha256","provenance","samples","frames","physical_time_advance"};if(!fields(payload,payload_keys,7))goto done;
 const cJSON *frames=cJSON_GetObjectItemCaseSensitive(payload,"frames"),*samples=cJSON_GetObjectItemCaseSensitive(payload,"samples"),*steps=cJSON_GetObjectItemCaseSensitive(doc,"steps"),*provenance=cJSON_GetObjectItemCaseSensitive(payload,"provenance");int n=cJSON_GetArraySize(frames);
 if(strcmp(ss_string(payload,"schema"),"structural_sim_accepted_thermal_plastic_beam_v1")||!cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(payload,"physical_time_advance"))||!cJSON_IsArray(frames)||!cJSON_IsArray(samples)||!cJSON_IsArray(steps)||n<1||n>64||cJSON_GetArraySize(samples)!=n||cJSON_GetArraySize(steps)!=n||!cJSON_IsObject(provenance))goto done;
 if(!hexhash(ss_string(provenance,"thermal_sha256"))||!hexhash(ss_string(provenance,"request_sha256"))||!hexhash(ss_string(provenance,"engine")))goto done;
 snprintf(h->thermal_source_sha256,65,"%s",ss_string(provenance,"thermal_sha256"));
 char *prov=ss_beam_print(provenance);if(!prov)goto done;if(strlen(prov)>=sizeof(h->provenance_json)){free(prov);goto done;}snprintf(h->provenance_json,sizeof(h->provenance_json),"%s",prov);free(prov);
 h->count=(size_t)n;h->frozen=true;snprintf(h->sha256,65,"%s",sha);
 for(int i=0;i<n;i++){
  const cJSON *s=cJSON_GetArrayItem(samples,i);double index=number(s,"sample"),num=number(s,"time_num"),den=number(s,"time_den");if(index!=i||!integer(num)||!integer(den)||den<1||(i==0&&num!=0))goto done;
  h->sample[i]=(uint64_t)index;h->time_num[i]=(uint64_t)num;h->time_den[i]=(uint64_t)den;
  if(i&&((long double)num/den<=(long double)h->time_num[i-1]/h->time_den[i-1]))goto done;
  if(!frame(h,(size_t)i,cJSON_GetArrayItem(frames,i),cJSON_GetArrayItem(steps,i)))goto done;
 }
 free(*accepted);*accepted=h;h=NULL;ok=true;error[0]=0;
 done:if(!ok)snprintf(error,192,"Frozen accepted history refused; previous history retained");free(h);cJSON_Delete(payload);cJSON_Delete(doc);return ok;
}
