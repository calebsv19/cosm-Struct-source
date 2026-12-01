#include "profile.h"
#include "../document/document_internal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static bool text(const cJSON *v,const char *key,char *out,size_t cap){
 const cJSON *s=cJSON_GetObjectItemCaseSensitive(v,key);
 if(!cJSON_IsString(s)||!s->valuestring[0]||strlen(s->valuestring)>=cap)return false;
 snprintf(out,cap,"%s",s->valuestring);return true;
}
bool ss_material_profile_decode(const cJSON *v,SSMaterialProfile *p){
 const char *keys[]={"id","name","source","notes","law","properties"};char law[48];
 if(!ss_json_object(v,keys,6)||!ss_json_id(v,"id",p->id)||!text(v,"name",p->name,80)||!text(v,"source",p->source,256)||!text(v,"notes",p->notes,256)||!text(v,"law",law,48))return false;
 const cJSON *q=cJSON_GetObjectItemCaseSensitive(v,"properties");
 if(!strcmp(law,"uniaxial_isotropic_hardening")){
  const char *fields[]={"youngs_modulus_pa","yield_stress_pa","hardening_modulus_pa","reference_temperature_k","expansion_per_k"};p->steel=true;
  if(!ss_json_object(q,fields,5)||!ss_json_number(q,fields[0],&p->uniaxial.youngs_modulus_pa)||!ss_json_number(q,fields[1],&p->uniaxial.yield_stress_pa)||!ss_json_number(q,fields[2],&p->uniaxial.hardening_modulus_pa)||!ss_json_number(q,fields[3],&p->reference_k)||!ss_json_number(q,fields[4],&p->expansion_per_k))return false;
  if(p->uniaxial.youngs_modulus_pa<=0||p->uniaxial.yield_stress_pa<=0||p->uniaxial.hardening_modulus_pa<0||!isfinite(p->uniaxial.youngs_modulus_pa+p->uniaxial.hardening_modulus_pa)||p->reference_k<173.15||p->reference_k>473.15||fabs(p->expansion_per_k)>.001)return false;
 }else{
  const char *fields[]={"youngs_modulus_pa","poisson_ratio","density_kg_m3","allowable_tension_pa","allowable_compression_pa","allowable_shear_pa","orthotropic"};
  if(strcmp(law,"isotropic_plate_elastic")&&strcmp(law,"orthotropic_plate_elastic"))return false;
  bool ortho=!strcmp(law,"orthotropic_plate_elastic");CoreStructuralMaterial *m=&p->panel;
  if(!ss_json_object(q,fields,ortho?7:6)||!ss_json_number(q,fields[0],&m->youngs_modulus_pa)||!ss_json_number(q,fields[1],&m->poisson_ratio)||!ss_json_number(q,fields[2],&m->density_kg_m3)||!ss_json_number(q,fields[3],&m->allowable_tension_pa)||!ss_json_number(q,fields[4],&m->allowable_compression_pa)||!ss_json_number(q,fields[5],&m->allowable_shear_pa)||!ss_json_orthotropic(q,m))return false;
  if(m->youngs_modulus_pa<=0||m->poisson_ratio<=-1||m->poisson_ratio>=.5||m->density_kg_m3<0||m->allowable_tension_pa<0||m->allowable_compression_pa<0||m->allowable_shear_pa<0)return false;
  snprintf(m->id,48,"%s",p->id);
 }
 p->enabled=true;return true;
}
bool ss_material_assignment(const cJSON *root,const char *target,bool steel,SSMaterialProfile *out,CoreStructuralDiagnostic *d){
 const cJSON *profiles=cJSON_GetObjectItemCaseSensitive(root,"material_profiles"),*assign=cJSON_GetObjectItemCaseSensitive(root,"material_assignments");
 SSMaterialProfile all[8]={0};int count=cJSON_GetArraySize(profiles);const char *keys[]={"target","profile"};char profile[48],part[48];
 bool ok=cJSON_IsArray(profiles)&&count>=1&&count<=8&&cJSON_IsArray(assign)&&cJSON_GetArraySize(assign)==1;
 const cJSON *a=cJSON_GetArrayItem(assign,0);
 ok=ok&&ss_json_object(a,keys,2)&&ss_json_id(a,"target",part)&&ss_json_id(a,"profile",profile)&&!strcmp(target,part);
 for(int i=0;ok&&i<count;i++){ok=ss_material_profile_decode(cJSON_GetArrayItem(profiles,i),&all[i]);for(int j=0;j<i;j++)if(!strcmp(all[i].id,all[j].id))ok=false;}
 int selected=-1;for(int i=0;ok&&i<count;i++)if(!strcmp(all[i].id,profile))selected=i;
 if(!ok||selected<0||all[selected].steel!=steel){d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"Material profiles: strict supported law, unique IDs and one known compatible target/profile assignment required");return false;}
 *out=all[selected];snprintf(out->target,48,"%s",part);return true;
}
cJSON *ss_material_panel_json(const SSMaterialProfile *p){
 const CoreStructuralMaterial *m=&p->panel;cJSON *v=cJSON_CreateObject();cJSON_AddStringToObject(v,"id",p->id);
 cJSON_AddNumberToObject(v,"youngs_modulus_pa",m->youngs_modulus_pa);cJSON_AddNumberToObject(v,"poisson_ratio",m->poisson_ratio);cJSON_AddNumberToObject(v,"density_kg_m3",m->density_kg_m3);cJSON_AddNumberToObject(v,"allowable_tension_pa",m->allowable_tension_pa);cJSON_AddNumberToObject(v,"allowable_compression_pa",m->allowable_compression_pa);cJSON_AddNumberToObject(v,"allowable_shear_pa",m->allowable_shear_pa);
 if(m->kind==CORE_STRUCTURAL_ORTHOTROPIC){cJSON *o=cJSON_AddObjectToObject(v,"orthotropic");cJSON_AddNumberToObject(o,"ex_pa",m->ex_pa);cJSON_AddNumberToObject(o,"ey_pa",m->ey_pa);cJSON_AddNumberToObject(o,"gxy_pa",m->gxy_pa);cJSON_AddNumberToObject(o,"nu_xy",m->nu_xy);cJSON_AddNumberToObject(o,"gxz_pa",m->gxz_pa);cJSON_AddNumberToObject(o,"gyz_pa",m->gyz_pa);cJSON_AddNumberToObject(o,"allowable_y_tension_pa",m->allowable_y_tension_pa);cJSON_AddNumberToObject(o,"allowable_y_compression_pa",m->allowable_y_compression_pa);}
 return v;
}
cJSON *ss_material_profile_json(const SSMaterialProfile *p){
 cJSON *v=cJSON_CreateObject();cJSON_AddStringToObject(v,"id",p->id);cJSON_AddStringToObject(v,"name",p->name);cJSON_AddStringToObject(v,"source",p->source);cJSON_AddStringToObject(v,"notes",p->notes);cJSON_AddStringToObject(v,"law",p->steel?"uniaxial_isotropic_hardening":p->panel.kind==CORE_STRUCTURAL_ORTHOTROPIC?"orthotropic_plate_elastic":"isotropic_plate_elastic");
 cJSON *q;if(p->steel){q=cJSON_CreateObject();cJSON_AddNumberToObject(q,"youngs_modulus_pa",p->uniaxial.youngs_modulus_pa);cJSON_AddNumberToObject(q,"yield_stress_pa",p->uniaxial.yield_stress_pa);cJSON_AddNumberToObject(q,"hardening_modulus_pa",p->uniaxial.hardening_modulus_pa);cJSON_AddNumberToObject(q,"reference_temperature_k",p->reference_k);cJSON_AddNumberToObject(q,"expansion_per_k",p->expansion_per_k);}else{q=ss_material_panel_json(p);cJSON_DeleteItemFromObjectCaseSensitive(q,"id");}cJSON_AddItemToObject(v,"properties",q);return v;
}
cJSON *ss_material_assignment_json(const SSMaterialProfile *p){cJSON *v=cJSON_CreateObject();cJSON_AddStringToObject(v,"target",p->target);cJSON_AddItemToObject(v,"profile",ss_material_profile_json(p));cJSON_AddStringToObject(v,"scope",p->steel?"Constant-law small-strain plastic beam; no fracture or temperature weakening":"Linear elastic panel; engineering allowables do not cause damage or fracture");return v;}
void ss_material_beam_model(const SSMaterialProfile *p,unsigned support,CoreStructuralFiberBeamModel *m,CoreStructuralFiberThermalLaw *law){
 memset(m,0,sizeof(*m));memset(law,0,sizeof(*law));m->elements=2;m->fibers=16;m->length_m[0]=m->length_m[1]=1;m->fixed[0]=m->fixed[1]=m->fixed[2]=true;if(support==2)m->fixed[6]=m->fixed[7]=m->fixed[8]=true;
 for(unsigned f=0;f<16;f++){m->fiber_y_m[f]=.1*((f+.5)/16-.5);m->fiber_area_m2[f]=.005/16;m->material[f]=p&&p->enabled?p->uniaxial:(CoreStructuralUniaxialMaterial){2e11,2.5e8,5e9};law->reference_k[f]=p&&p->enabled?p->reference_k:293.15;law->expansion_per_k[f]=p&&p->enabled?p->expansion_per_k:12e-6;}
}
