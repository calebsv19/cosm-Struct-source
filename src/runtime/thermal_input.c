#include "command_internal.h"
#include "core_structural_thermal_strain.h"
#include "core_base.h"
#include <stdio.h>
#include <string.h>
bool ss_thermal_document_read(const char *path,CoreStructuralThermalStrainInput *out,uint64_t *hash,CoreStructuralDiagnostic *d){
    FILE *f=fopen(path,"rb");unsigned char *bytes=NULL;cJSON *root=NULL;bool ok=false;
    if(!f)goto done;bytes=core_alloc(STRUCTURAL_SIM_INPUT_LIMIT+2);if(!bytes)goto done;
    size_t n=fread(bytes,1,STRUCTURAL_SIM_INPUT_LIMIT+1,f);bool error=ferror(f)!=0;
    if(error||!n||n>STRUCTURAL_SIM_INPUT_LIMIT||!ss_json_lexical(bytes,n))goto done;
    bytes[n]=0;root=cJSON_ParseWithLengthOpts((const char *)bytes,n+1,NULL,1);
    const char *keys[]={"schema","members"};const cJSON *schema=cJSON_GetObjectItemCaseSensitive(root,"schema"),*rows=cJSON_GetObjectItemCaseSensitive(root,"members");
    if(!ss_json_object(root,keys,2)||!cJSON_IsString(schema)||strcmp(schema->valuestring,"structural_sim_prescribed_member_temperature_v1")||!cJSON_IsArray(rows)||cJSON_GetArraySize(rows)<1||cJSON_GetArraySize(rows)>128)goto done;
    memset(out,0,sizeof(*out));const cJSON *row;
    cJSON_ArrayForEach(row,rows){CoreStructuralMemberTemperature *p=&out->members[out->count++];const char *fields[]={"member","temperature_k","stress_free_temperature_k","expansion_per_k"};
        if(!ss_json_object(row,fields,4)||!ss_json_id(row,fields[0],p->member)||!ss_json_number(row,fields[1],&p->temperature_k)||!ss_json_number(row,fields[2],&p->stress_free_temperature_k)||!ss_json_number(row,fields[3],&p->expansion_per_k))goto done;
    }
    *hash=core_hash64_fnv1a(bytes,n);ok=true;
 done:if(f)fclose(f);core_free(bytes);cJSON_Delete(root);if(!ok){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"Invalid explicit member-temperature sidecar or unreadable input");}return ok;
}
void ss_thermal_result_output(cJSON *r,const CoreStructuralSpatialStaticResult *v){
    cJSON_AddBoolToObject(r,"prescribed_thermal_strain",true);cJSON_ReplaceItemInObjectCaseSensitive(r,"checkpoint",cJSON_CreateString("SS9.thermal1"));
    cJSON_AddStringToObject(r,"thermal_scope","one uniform-section temperature per frame member; explicit member segmentation; constant properties; mechanical load_factor excludes thermal input");
    cJSON_AddStringToObject(r,"strain_energy_scope","generalized elastic member and spring energy with eigenstrain removed; excludes distributed-load bubble energy; no thermoelastic heat/work balance");
    cJSON *rows=cJSON_GetObjectItemCaseSensitive(r,"members");
    for(size_t i=0;i<v->member_count;i++){cJSON *row=cJSON_GetArrayItem(rows,(int)i);const CoreStructuralSpatialMemberResult *m=&v->members[i];
#define FIELD(name) cJSON_AddNumberToObject(row,#name,m->name)
        FIELD(temperature_k);FIELD(stress_free_temperature_k);FIELD(expansion_per_k);FIELD(thermal_strain);FIELD(mean_total_axial_strain);FIELD(mean_elastic_axial_strain);
#undef FIELD
    }
    rows=cJSON_GetObjectItemCaseSensitive(r,"nodes");for(size_t i=0;i<v->node_count;i++){cJSON *values=cJSON_CreateDoubleArray(v->nodes[i].thermal_equivalent,6);cJSON_AddItemToObject(cJSON_GetArrayItem(rows,(int)i),"thermal_equivalent",values);}
}
