#include "history.h"
#include "../inspection/snapshot.h"
#include <CommonCrypto/CommonDigest.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
static bool keys(const cJSON *o,const char *const *allowed,size_t n){
 if(!cJSON_IsObject(o))return false;
 for(const cJSON *x=o->child;x;x=x->next){bool found=false;for(size_t i=0;i<n;i++)if(!strcmp(x->string,allowed[i]))found=true;if(!found)return false;}return true;
}
static bool numbers(const cJSON *a,double *out,size_t n){
 if(!cJSON_IsArray(a)||cJSON_GetArraySize(a)!=(int)n)return false;
 for(size_t i=0;i<n;i++){const cJSON *x=cJSON_GetArrayItem(a,(int)i);if(!cJSON_IsNumber(x)||!isfinite(x->valuedouble))return false;out[i]=x->valuedouble;}return true;
}
static bool label(const cJSON *o,const char *key,char out[80]){
 const cJSON *x=cJSON_GetObjectItemCaseSensitive(o,key);if(!cJSON_IsString(x)||!x->valuestring[0]||strlen(x->valuestring)>=80)return false;
 for(const unsigned char *s=(const unsigned char *)x->valuestring;*s;s++)if(*s<32||*s>126)return false;
 snprintf(out,80,"%s",x->valuestring);return true;
}
bool ss_beam_parse_model(SSBeamHistory *h,const cJSON *root){
 const char *const rootkeys[]={"schema","title","model","thermal","steps"};
 const char *const modelkeys[]={"length_m","fibers","fixed"};
 const char *const fiberkeys[]={"y_m","area_m2","E_pa","yield_pa","hardening_pa"};
 if(!keys(root,rootkeys,5)||strcmp(ss_string(root,"schema"),"structural_sim_beam_history_v1")||!label(root,"title",h->title))return false;
 const cJSON *m=cJSON_GetObjectItemCaseSensitive(root,"model"),*length=cJSON_GetObjectItemCaseSensitive(m,"length_m"),*fibers=cJSON_GetObjectItemCaseSensitive(m,"fibers"),*fixed=cJSON_GetObjectItemCaseSensitive(m,"fixed");
 if(!keys(m,modelkeys,3)||!cJSON_IsArray(length)||!cJSON_IsArray(fibers))return false;
 h->model.elements=(size_t)cJSON_GetArraySize(length);h->model.fibers=(size_t)cJSON_GetArraySize(fibers);
 if(!h->model.elements||h->model.elements>8||h->model.fibers<2||h->model.fibers>16||!numbers(length,h->model.length_m,h->model.elements)||!cJSON_IsArray(fixed)||cJSON_GetArraySize(fixed)!=(int)(3*(h->model.elements+1)))return false;
 for(size_t i=0;i<3*(h->model.elements+1);i++){const cJSON *v=cJSON_GetArrayItem(fixed,(int)i);if(!cJSON_IsBool(v))return false;h->model.fixed[i]=cJSON_IsTrue(v);}
 for(size_t f=0;f<h->model.fibers;f++){
  const cJSON *fiber=cJSON_GetArrayItem(fibers,(int)f);if(!keys(fiber,fiberkeys,5))return false;
  double *values[]={&h->model.fiber_y_m[f],&h->model.fiber_area_m2[f],&h->model.material[f].youngs_modulus_pa,&h->model.material[f].yield_stress_pa,&h->model.material[f].hardening_modulus_pa};
  for(size_t k=0;k<5;k++){const cJSON *x=cJSON_GetObjectItemCaseSensitive(fiber,fiberkeys[k]);if(!cJSON_IsNumber(x)||!isfinite(x->valuedouble))return false;*values[k]=x->valuedouble;}
 }
 const cJSON *thermal=cJSON_GetObjectItemCaseSensitive(root,"thermal");h->thermal=thermal!=NULL;
 if(thermal){const char *const names[]={"reference_k","expansion_per_k"};if(!keys(thermal,names,2)||!numbers(cJSON_GetObjectItemCaseSensitive(thermal,names[0]),h->law.reference_k,h->model.fibers)||!numbers(cJSON_GetObjectItemCaseSensitive(thermal,names[1]),h->law.expansion_per_k,h->model.fibers))return false;}
 return true;
}
bool ss_beam_replace_cancel(SSBeamHistory **accepted,const char *bytes,size_t length,CoreStructuralFiberBeamCancel cancel,void *context,char error[192]){
 if(!accepted||!error)return false;
 snprintf(error,192,"Invalid beam history document; previous accepted history retained");
 if(!bytes||!length||length>SS_BEAM_FROZEN_BYTES)return false;
 cJSON *root=ss_inspection_parse(bytes,length);SSBeamHistory *h=calloc(1,sizeof(*h));CoreStructuralFiberBeam *owner=NULL;bool ok=false;
 if(root&&!strcmp(ss_string(root,"schema"),"structural_sim_frozen_beam_history_v1")){
  free(h);bool frozen_ok=ss_beam_frozen_replace(accepted,root,error);cJSON_Delete(root);return frozen_ok;
 }
 if(length>SS_BEAM_INPUT_BYTES||!root||!h||!ss_beam_parse_model(h,root))goto done;
 const cJSON *steps=cJSON_GetObjectItemCaseSensitive(root,"steps");int n=cJSON_GetArraySize(steps);
 if(!cJSON_IsArray(steps)||n<1||n>64)goto done;
 CoreStructuralDiagnostic d={0};CoreStructuralStatus status=h->thermal?core_structural_fiber_beam_create_thermal(&h->model,&h->law,&owner,&d):core_structural_fiber_beam_create(&h->model,&owner,&d);
 if(status!=CORE_STRUCTURAL_OK){snprintf(error,192,"Beam model refused: %.150s",d.message);goto done;}
 for(int i=0;i<n;i++){
  if(cancel&&cancel(context)){snprintf(error,192,"Beam history cancelled; previous accepted history retained");goto done;}
  const cJSON *step=cJSON_GetArrayItem(steps,i);const char *const names[]={"label","load","displacement","temperature_k"};
  CoreStructuralFiberBeamTarget target={0};CoreStructuralFiberTemperature temperature={0};size_t dofs=3*(h->model.elements+1);
  if(!keys(step,names,h->thermal?4:3)||!label(step,"label",h->label[i])||!numbers(cJSON_GetObjectItemCaseSensitive(step,"load"),target.load,dofs)||!numbers(cJSON_GetObjectItemCaseSensitive(step,"displacement"),target.displacement,dofs))goto done;
  if(h->thermal&&!numbers(cJSON_GetObjectItemCaseSensitive(step,"temperature_k"),temperature.kelvin,h->model.elements*h->model.fibers))goto done;
  status=h->thermal?core_structural_fiber_beam_step_thermal(owner,(uint64_t)i,&target,&temperature,64,cancel,context,&h->result[i],&d):core_structural_fiber_beam_step(owner,(uint64_t)i,&target,64,cancel,context,&h->result[i],&d);
  if(status!=CORE_STRUCTURAL_OK){snprintf(error,192,"Increment %d refused (%s): %.120s",i+1,core_structural_status_name(status),d.message);goto done;}
  h->count++;
 }
 unsigned char digest[CC_SHA256_DIGEST_LENGTH];CC_SHA256(bytes,(CC_LONG)length,digest);
 for(size_t i=0;i<sizeof(digest);i++)snprintf(h->sha256+2*i,3,"%02x",digest[i]);
 free(*accepted);*accepted=h;h=NULL;error[0]=0;ok=true;
done:core_structural_fiber_beam_destroy(owner);free(h);cJSON_Delete(root);return ok;
}

bool ss_beam_replace(SSBeamHistory **accepted,const char *bytes,size_t length,char error[192]){
 return ss_beam_replace_cancel(accepted,bytes,length,NULL,NULL,error);
}
