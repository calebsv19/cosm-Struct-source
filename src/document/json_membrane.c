#include "document_internal.h"
#include <math.h>
#include <string.h>
bool ss_json_optional_bool(const cJSON *v,const char *key,bool *out){const cJSON *p=cJSON_GetObjectItemCaseSensitive(v,key);if(!p)return true;if(!cJSON_IsBool(p))return false;*out=cJSON_IsTrue(p);return true;}
bool ss_json_panel_controls(const cJSON *v,CoreStructuralPanel *p){
 const char *division[]={"divisions_x","divisions_y"};size_t *dest[]={&p->divisions_x,&p->divisions_y};
 for(size_t i=0;i<2;++i)if(cJSON_GetObjectItemCaseSensitive(v,division[i])){double n;if(!ss_json_number(v,division[i],&n)||n<0||n>64||floor(n)!=n)return false;*dest[i]=(size_t)n;}
 if(cJSON_GetObjectItemCaseSensitive(v,"material_angle_rad")&&!ss_json_number(v,"material_angle_rad",&p->material_angle_rad))return false;
 if(cJSON_GetObjectItemCaseSensitive(v,"displacement_limit_m")&&!ss_json_number(v,"displacement_limit_m",&p->displacement_limit_m))return false;
 return !cJSON_GetObjectItemCaseSensitive(v,"displacement_reference_region")||ss_json_id(v,"displacement_reference_region",p->displacement_reference_region);
}
bool ss_json_orthotropic(const cJSON *v,CoreStructuralMaterial *p){
 const cJSON *o=cJSON_GetObjectItemCaseSensitive(v,"orthotropic");if(!o)return true;
 const char *const keys[]={"ex_pa","ey_pa","gxy_pa","nu_xy","allowable_y_tension_pa","allowable_y_compression_pa","gxz_pa","gyz_pa"};
 double *dest[]={&p->ex_pa,&p->ey_pa,&p->gxy_pa,&p->nu_xy,&p->allowable_y_tension_pa,&p->allowable_y_compression_pa,&p->gxz_pa,&p->gyz_pa};
 if(!ss_json_optional_object(o,keys,6,8))return false;for(size_t i=0;i<6;++i)if(!ss_json_number(o,keys[i],dest[i]))return false;for(size_t i=6;i<8;++i)if(cJSON_GetObjectItemCaseSensitive(o,keys[i])&&!ss_json_number(o,keys[i],dest[i]))return false;p->kind=CORE_STRUCTURAL_ORTHOTROPIC;return true;
}
bool ss_json_membrane_records(const cJSON *root,CoreStructuralModel *m){
 const cJSON *a=cJSON_GetObjectItemCaseSensitive(root,"regions");m->region_count=(size_t)cJSON_GetArraySize(a);
 for(size_t i=0;i<m->region_count;++i){const cJSON *v=cJSON_GetArrayItem(a,(int)i);CoreStructuralRegion *p=&m->regions[i];double edge;
  const char *const keys[]={"id","panel","edge","start","end","rigid"};
  if(!ss_json_optional_object(v,keys,5,6)||!ss_json_id(v,"id",p->id)||!ss_json_id(v,"panel",p->panel)||!ss_json_number(v,"edge",&edge)||edge<0||edge>3||floor(edge)!=edge||!ss_json_number(v,"start",&p->start)||!ss_json_number(v,"end",&p->end)||!ss_json_optional_bool(v,"rigid",&p->rigid))return false;p->edge=(unsigned)edge;
 }
 a=cJSON_GetObjectItemCaseSensitive(root,"region_supports");m->region_support_count=(size_t)cJSON_GetArraySize(a);
 for(size_t i=0;i<m->region_support_count;++i){const cJSON *v=cJSON_GetArrayItem(a,(int)i);CoreStructuralRegionSupport *p=&m->region_supports[i];
  const char *const keys[]={"id","region","dof_mask","edge_basis","reference"};
  if(!ss_json_optional_object(v,keys,3,5)||!ss_json_id(v,"id",p->id)||!ss_json_id(v,"region",p->region)||!ss_json_mask(v,&p->dof_mask)||!ss_json_optional_bool(v,"edge_basis",&p->edge_basis)||!ss_json_optional_bool(v,"reference",&p->reference))return false;
 }
 a=cJSON_GetObjectItemCaseSensitive(root,"attachments");m->attachment_count=(size_t)cJSON_GetArraySize(a);
 for(size_t i=0;i<m->attachment_count;++i){const cJSON *v=cJSON_GetArrayItem(a,(int)i);CoreStructuralAttachment *p=&m->attachments[i];char kind[CORE_STRUCTURAL_ID_CAPACITY];
  const char *const keys[]={"id","region_a","region_b","kind","dof_mask","stiffness","force_limits","per_length"};
  if(!ss_json_optional_object(v,keys,6,8)||!ss_json_id(v,"id",p->id)||!ss_json_id(v,"region_a",p->region_a)||!ss_json_id(v,"region_b",p->region_b)||!ss_json_id(v,"kind",kind)||!ss_json_mask(v,&p->dof_mask)||!ss_json_vector(v,"stiffness",p->stiffness,3)||!ss_json_optional_bool(v,"per_length",&p->per_length))return false;
  if(!strcmp(kind,"rigid"))p->kind=CORE_STRUCTURAL_RIGID;else if(!strcmp(kind,"elastic"))p->kind=CORE_STRUCTURAL_ELASTIC;else return false;
  if(cJSON_GetObjectItemCaseSensitive(v,"force_limits")&&!ss_json_vector(v,"force_limits",p->force_limits,3))return false;
 }
 return true;
}
