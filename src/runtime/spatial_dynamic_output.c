#include "dynamic_session_internal.h"
#include "../document/spatial_document.h"
#include "core_base.h"
#include <string.h>
static CoreStructuralStatus fail(CoreStructuralDiagnostic *d,const char *message){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;snprintf(d->message,sizeof(d->message),"%s",message);return d->status;}
CoreStructuralStatus ss_spatial_dynamic_build(StructuralSimApp *app,const cJSON *args,CoreStructuralSpatialDynamic **out,uint64_t *fingerprint,CoreStructuralDiagnostic *d){
 const cJSON *path=cJSON_GetObjectItemCaseSensitive(args,"path");if(!cJSON_IsString(path)||!ss_resolve_model_path(app->input_root,path->valuestring,app->path,d))return d->status;
 CoreStructuralSpatialModel *m=core_calloc(1,sizeof(*m));CoreStructuralSpatialInertia *inertia=core_calloc(1,sizeof(*inertia));CoreStructuralStatus s=CORE_STRUCTURAL_ALLOCATION_FAILED;if(!m||!inertia)goto done;if(!ss_spatial_document_read(app->path,m,fingerprint,d)){s=d->status;goto done;}
 const cJSON *masses=cJSON_GetObjectItemCaseSensitive(args,"masses");if(masses){if(!cJSON_IsArray(masses)||cJSON_GetArraySize(masses)>64){s=fail(d,"Spatial payload requires bounded array");goto done;}for(const cJSON *item=masses->child;item;item=item->next){const char *keys[]={"node","mass_kg","offset_m","inertia_kg_m2"};const cJSON *node=cJSON_GetObjectItemCaseSensitive(item,"node");CoreStructuralSpatialPayload *p=&inertia->items[inertia->count++];if(!ss_json_object(item,keys,4)||!cJSON_IsString(node)||!node->valuestring[0]||strlen(node->valuestring)>=48||!ss_json_number(item,"mass_kg",&p->mass_kg)||!ss_json_vector(item,"offset_m",p->offset_m,3)||!ss_json_vector(item,"inertia_kg_m2",p->inertia_kg_m2,9)){s=fail(d,"Spatial payload requires node/mass/explicit world COM offset and nine-component inertia tensor");goto done;}strcpy(p->node,node->valuestring);}}
 s=core_structural_spatial_dynamic_build(m,inertia,out,d);
done:core_free(m);core_free(inertia);return s;
}
cJSON *ss_spatial_dynamic_inspection(const SsDynamicRuntime *r,CoreStructuralDiagnostic *d){
 CoreStructuralSpatialStaticResult *fields=core_calloc(1,sizeof(*fields));if(!fields)return NULL;CoreStructuralStatus s=core_structural_spatial_transient_fields(r->spatial,r->owner,fields,d);cJSON *out=NULL;
 if(s==CORE_STRUCTURAL_OK){out=ss_spatial_result_json(fields);if(out){cJSON_ReplaceItemInObjectCaseSensitive(out,"schema",cJSON_CreateString("structural_sim_spatial_dynamic_fields_v1"));cJSON_ReplaceItemInObjectCaseSensitive(out,"checkpoint",cJSON_CreateString("SS8.12"));cJSON_ReplaceItemInObjectCaseSensitive(out,"scope",cJSON_CreateString("instantaneous FE elastic spatial fields; dynamic aggregate constraint reactions include inertia and damping; no static-equilibrium or continuous peak claim"));cJSON_DeleteItemFromObjectCaseSensitive(out,"force_balance_n");cJSON_DeleteItemFromObjectCaseSensitive(out,"moment_balance_nm");cJSON_DeleteItemFromObjectCaseSensitive(out,"minimum_scaled_pivot");cJSON_AddStringToObject(out,"frame_field_scope","Hermite kinematic interpolation and elastic KU end forces; no static distributed-load bubble; constitutive stress interpolation, not inertia-load equilibrium reconstruction");cJSON_AddBoolToObject(out,"spatial",true);}}
 core_free(fields);return out;
}
