#include "dynamic_session_internal.h"
#include "core_structural_inspection.h"
#include <math.h>
cJSON *ss_spatial_dynamic_inspection(const SsDynamicRuntime *,CoreStructuralDiagnostic *);
static void vec(cJSON *o,const char *key,const double *v,int n){cJSON_AddItemToObject(o,key,cJSON_CreateDoubleArray(v,n));}
static bool point(void *context,const CoreStructuralInspectionPoint *p){
 cJSON *array=context,*o=cJSON_CreateObject();if(!o)return false;cJSON_AddItemToArray(array,o);cJSON_AddStringToObject(o,"id",p->id);cJSON_AddStringToObject(o,"panel_id",p->panel_id);cJSON_AddStringToObject(o,"moment_units",p->kind==1?"N m":"N m/m");cJSON_AddNumberToObject(o,"kind",p->kind);cJSON_AddNumberToObject(o,"components",p->components);cJSON_AddNumberToObject(o,"index",p->index);cJSON_AddNumberToObject(o,"x_m",p->x_m);cJSON_AddNumberToObject(o,"y_m",p->y_m);
 const char *keys[]={"u","v","a","strain","stress_pa","material_stress_pa","moment","constraint","joint_force"};const double *values[]={p->u,p->v,p->a,p->strain,p->stress_pa,p->material_stress_pa,p->moment,p->constraint,p->joint_force};for(size_t i=0;i<9;i++)vec(o,keys[i],values[i],3);vec(o,"average_transverse_shear_pa",p->shear,2);
 cJSON_AddNumberToObject(o,"utilization",p->utilization);cJSON_AddNumberToObject(o,"deflection_m",p->deflection_m);cJSON_AddNumberToObject(o,"deflection_utilization",p->deflection_utilization);cJSON_AddBoolToObject(o,"stress_assessed",p->stress_assessed);cJSON_AddBoolToObject(o,"deflection_assessed",p->deflection_assessed);cJSON_AddBoolToObject(o,"force_assessed",p->force_assessed);return true;
}
cJSON *ss_dynamic_inspection_json(const SsDynamicRuntime *r,CoreStructuralDiagnostic *d){
 if(r->spatial)return ss_spatial_dynamic_inspection(r,d);
 cJSON *result=cJSON_CreateObject();if(!result)return NULL;cJSON_AddStringToObject(result,"schema","structural_sim_dynamic_fields_v1");cJSON_AddStringToObject(result,"profile",core_structural_profile_name(core_structural_transient_operators(r->owner)->profile));cJSON_AddStringToObject(result,"scope","accepted integration tick; raw panel 2x2 samples, frame Hermite endpoints/chord critical points; constraint includes ties; no fatigue/aliasing certification");cJSON *points=cJSON_AddArrayToObject(result,"points");if(core_structural_transient_inspect(r->owner,point,points,d)!=CORE_STRUCTURAL_OK){cJSON_Delete(result);return NULL;}return result;
}
