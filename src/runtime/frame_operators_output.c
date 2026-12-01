#include "command_internal.h"
#include "core_structural_dynamic.h"
#include "core_base.h"
#include <string.h>
static CoreStructuralStatus fail(CoreStructuralDiagnostic *d,const char *message){
    memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;(void)snprintf(d->message,sizeof(d->message),"%s",message);return d->status;
}
CoreStructuralStatus ss_frame_operators_command(StructuralSimApp *a,const cJSON *args,cJSON **out,CoreStructuralDiagnostic *d){
    CoreStructuralFrameInertia mass={0};if(!ss_json_inertia(cJSON_GetObjectItemCaseSensitive(args,"masses"),&mass))return fail(d,"Invalid attached inertia fields");
    const char *path=cJSON_GetObjectItemCaseSensitive(args,"path")->valuestring;uint64_t fingerprint=0;
    if(!ss_resolve_model_path(a->input_root,path,a->path,d)||!ss_document_read(a->path,a->candidate,&fingerprint,d))return d->status;
    CoreStructuralFrameOperators *owner=NULL;CoreStructuralStatus status=core_structural_frame_operators_build(a->candidate,&mass,&owner,d);
    if(status!=CORE_STRUCTURAL_OK)return status;
    const CoreStructuralFrameOperatorView *v=core_structural_frame_operators_view(owner);cJSON *r=cJSON_CreateObject();
    if(!r){core_structural_frame_operators_destroy(owner);memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_ALLOCATION_FAILED;return d->status;}
    cJSON_AddStringToObject(r,"schema","structural_sim_frame_operators_v1");cJSON_AddStringToObject(r,"status","ok");cJSON_AddStringToObject(r,"core_version",core_structural_version());
    cJSON_AddStringToObject(r,"checkpoint","SS7.3");cJSON_AddBoolToObject(r,"physical_time_advance",false);cJSON_AddBoolToObject(r,"ss7_qualified",false);
    cJSON_AddNumberToObject(r,"coordinates",(double)v->coordinates);cJSON_AddNumberToObject(r,"free_coordinates",(double)v->free_coordinates);cJSON_AddNumberToObject(r,"released_coordinates",(double)v->released_coordinates);
    cJSON_AddNumberToObject(r,"scratch_estimate_bytes",(double)v->allocated_bytes);cJSON_AddNumberToObject(r,"member_mass_kg",v->member_mass_kg);cJSON_AddNumberToObject(r,"attached_mass_kg",v->attached_mass_kg);
    cJSON_AddNumberToObject(r,"stiffness_pivot",v->stiffness_pivot);cJSON_AddNumberToObject(r,"mass_pivot",v->mass_pivot);
    cJSON_AddStringToObject(r,"mass_formulation","consistent_EB_translational_inertia_no_independent_section_rotary_term");
    cJSON_AddStringToObject(r,"units","ux/uy:m;rz:rad;K:work-conjugate;M:kg,kg*m,kg*m^2 by coordinate pair;force:N/N*m");
    cJSON *order=cJSON_AddArrayToObject(r,"order");for(size_t i=0;i<v->coordinates;i++){
        cJSON *item=cJSON_CreateObject();cJSON_AddStringToObject(item,"id",v->order[i].id);cJSON_AddNumberToObject(item,"component",v->order[i].component);
        cJSON_AddNumberToObject(item,"member_end",v->order[i].member_end);cJSON_AddNumberToObject(item,"free_index",v->order[i].free_index);cJSON_AddItemToArray(order,item);
    }
    bool matrices=v->coordinates<=96;cJSON_AddBoolToObject(r,"matrices_included",matrices);
    if(matrices){
        cJSON_AddItemToObject(r,"stiffness",cJSON_CreateDoubleArray(v->stiffness,(int)(v->coordinates*v->coordinates)));
        cJSON_AddItemToObject(r,"mass",cJSON_CreateDoubleArray(v->mass,(int)(v->coordinates*v->coordinates)));
        cJSON_AddItemToObject(r,"force",cJSON_CreateDoubleArray(v->force,(int)v->coordinates));
        cJSON_AddItemToObject(r,"reduced_stiffness",cJSON_CreateDoubleArray(v->reduced_stiffness,(int)(v->free_coordinates*v->free_coordinates)));
        cJSON_AddItemToObject(r,"reduced_mass",cJSON_CreateDoubleArray(v->reduced_mass,(int)(v->free_coordinates*v->free_coordinates)));
        cJSON_AddItemToObject(r,"reduced_force",cJSON_CreateDoubleArray(v->reduced_force,(int)v->free_coordinates));
    }else cJSON_AddStringToObject(r,"matrix_scope","Summary only above96 full coordinates; complete operators available through shared API");
    core_structural_frame_operators_destroy(owner);*out=r;return CORE_STRUCTURAL_OK;
}
