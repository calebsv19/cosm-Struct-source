#include "command_internal.h"
#include "core_base.h"
#include <stdlib.h>
#include <string.h>

static CoreStructuralStatus fail(CoreStructuralDiagnostic *d, CoreStructuralStatus status, const char *message) {
    memset(d,0,sizeof(*d));d->status=status;(void)snprintf(d->message,sizeof(d->message),"%s",message);return status;
}
static cJSON *summary_json(const CoreStructuralSummary *s, uint64_t revision) {
    cJSON *r=cJSON_CreateObject();if(!r)return NULL;
    if(!cJSON_AddStringToObject(r,"schema","structural_sim_inspection_v1") ||
       !cJSON_AddStringToObject(r,"status","ok") ||
       !cJSON_AddStringToObject(r,"validation_scope","descriptors_only") ||
       !cJSON_AddStringToObject(r,"core_version",core_structural_version()) ||
       !cJSON_AddStringToObject(r,"profile",core_structural_profile_name(s->profile)) ||
       !cJSON_AddNumberToObject(r,"revision",(double)revision) ||
       !cJSON_AddBoolToObject(r,"solve_static",s->static_solve_available)) goto incomplete;
    cJSON *counts=cJSON_AddObjectToObject(r,"counts");if(!counts)goto incomplete;
    const char *const names[]={"nodes","materials","sections","members","panels","supports","connections","loads","regions","region_supports","attachments"};
    const size_t values[]={s->nodes,s->materials,s->sections,s->members,s->panels,s->supports,s->connections,s->loads,s->regions,s->region_supports,s->attachments};
    for(size_t i=0;i<11;++i)if(!cJSON_AddNumberToObject(counts,names[i],(double)values[i]))goto incomplete;
    if(!cJSON_AddNumberToObject(r,"active_dof_mask",s->active_dof_mask) ||
       !cJSON_AddNumberToObject(r,"authored_coordinate_count",(double)s->authored_coordinate_count))goto incomplete;
    double bounds[]={s->min_x_m,s->min_y_m,s->max_x_m,s->max_y_m};
    cJSON *array=cJSON_CreateDoubleArray(bounds,4);if(!array)goto incomplete;
    if(!cJSON_AddItemToObject(r,"bounds_m",array)){cJSON_Delete(array);goto incomplete;}
    return r;
incomplete:
    cJSON_Delete(r);return NULL;
}
CoreStructuralStatus ss_command_execute(StructuralSimApp *a,const char *name,const cJSON *args,
                                        cJSON **out,CoreStructuralDiagnostic *d) {
    if(!ss_command_arguments(name,args))return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Unknown command or invalid command arguments");
    cJSON *result=NULL;CoreStructuralStatus status=CORE_STRUCTURAL_OK;bool model_accepted=false;
    if(!strcmp(name,"elastic_vibration_validate")||!strcmp(name,"elastic_vibration_run"))return ss_elastic_vibration_command(a,args,!strcmp(name,"elastic_vibration_run"),out,d);
    if(!strcmp(name,"dynamic_open")||!strcmp(name,"dynamic_read")||!strcmp(name,"dynamic_advance")||!strcmp(name,"dynamic_time")||!strcmp(name,"dynamic_restore")||!strcmp(name,"dynamic_close"))return ss_dynamic_session_command(a,name,args,out,d);
    if(!strcmp(name,"plastic_frame_experiment_run")||!strcmp(name,"plastic_experiment_run")||!strcmp(name,"vibration_experiment_run")||!strcmp(name,"experiment_solve")||!strcmp(name,"surface_experiment_solve"))return ss_experiment_command(a,args,out,d);
    if(!strcmp(name,"softening_beam_experiment_run"))return ss_softening_beam_command(a,args,out,d);
    if(!strcmp(name,"softening_experiment_run"))return ss_softening_command(a,args,out,d);
    if(!strcmp(name,"scene_verify"))return ss_scene_bundle_verify(a,args,out,d);
    if(!strcmp(name,"spatial_solve"))return ss_spatial_solve_command(a,args,out,d);
    if(!strcmp(name,"spatial_inspect")||!strcmp(name,"spatial_validate"))return ss_spatial_command(a,args,out,d);
    if(!strcmp(name,"transient_probe"))return ss_transient_probe_command(a,args,out,d);
    if(!strcmp(name,"dynamic_baseline"))return ss_dynamic_baseline_command(a,args,out,d);
    if(!strcmp(name,"frame_operators"))return ss_frame_operators_command(a,args,out,d);
    if(!strcmp(name,"capabilities")) result=ss_capabilities_json();
    else if(!strcmp(name,"session_state")) {
        result=cJSON_CreateObject();if(result) {
            cJSON_AddStringToObject(result,"schema","structural_sim_session_v1");cJSON_AddNumberToObject(result,"revision",(double)a->session.revision);
            cJSON_AddBoolToObject(result,"has_model",a->session.analysis!=NULL);
            cJSON_AddBoolToObject(result,"has_result",core_structural_analysis_has_result(a->session.analysis));
        }
    } else if(!strcmp(name,"inspect")||!strcmp(name,"validate")||!strcmp(name,"apply_model")||!strcmp(name,"mesh_inspect")) {
        uint64_t expected=0;double number=0;
        if(!strcmp(name,"apply_model")) {
            (void)ss_json_number(args,"expected_revision",&number);expected=(uint64_t)number;
            if(a->session.revision!=expected||expected==SS_JSON_INTEGER_MAX)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Stale or exhausted JSON session revision");
        }
        const char *path=cJSON_GetObjectItemCaseSensitive(args,"path")->valuestring;
        uint64_t fingerprint=0;
        if(!ss_resolve_model_path(a->input_root,path,a->path,d)||!ss_document_read(a->path,a->candidate,&fingerprint,d))return d->status;
        if(!strcmp(name,"mesh_inspect")) {
            CoreStructuralMembraneMesh *mesh=core_calloc(1,sizeof(*mesh));
            if(!mesh)return fail(d,CORE_STRUCTURAL_ALLOCATION_FAILED,"Mesh inspection allocation failed");
            status=a->candidate->profile==CORE_STRUCTURAL_PLATE_2D?core_structural_plate_mesh(a->candidate,mesh,d):core_structural_membrane_mesh(a->candidate,mesh,d);
            if(status==CORE_STRUCTURAL_OK){result=ss_membrane_mesh_json(mesh);if(result&&a->candidate->profile==CORE_STRUCTURAL_PLATE_2D){cJSON_ReplaceItemInObjectCaseSensitive(result,"profile",cJSON_CreateString("plate_2d"));cJSON_ReplaceItemInObjectCaseSensitive(result,"schema",cJSON_CreateString("structural_sim_plate_mesh_v1"));}}
            core_free(mesh);
        } else if(!strcmp(name,"apply_model")) {
            status=structural_sim_session_apply(&a->session,a->candidate,expected,d);
            if(status==CORE_STRUCTURAL_OK) { model_accepted=true;a->input_fingerprint=fingerprint;CoreStructuralSummary summary;
                status=core_structural_analysis_inspect(a->session.analysis,&summary);if(status==CORE_STRUCTURAL_OK)result=summary_json(&summary,a->session.revision); }
        } else {
            CoreStructuralAnalysis *candidate=NULL;status=core_structural_analysis_create(a->candidate,&candidate,d);
            if(status==CORE_STRUCTURAL_OK) { CoreStructuralSummary summary;status=core_structural_analysis_inspect(candidate,&summary);
                if(status==CORE_STRUCTURAL_OK)result=summary_json(&summary,a->session.revision); }
            core_structural_analysis_destroy(candidate);
        }
    } else {
        double number=0;(void)ss_json_number(args,"expected_revision",&number);
        CoreStructuralSummary summary;
        bool membrane=a->session.analysis&&core_structural_analysis_inspect(a->session.analysis,&summary)==CORE_STRUCTURAL_OK&&summary.profile==CORE_STRUCTURAL_MEMBRANE_2D;
        bool plate=a->session.analysis&&summary.profile==CORE_STRUCTURAL_PLATE_2D;
        if(plate){CoreStructuralPlateResult *response=core_calloc(1,sizeof(*response));if(!response)return fail(d,CORE_STRUCTURAL_ALLOCATION_FAILED,"Plate response allocation failed");
            status=!strcmp(name,"solve_static")?structural_sim_session_solve_plate(&a->session,(uint64_t)number,response,d):structural_sim_session_read_plate(&a->session,(uint64_t)number,response,d);
            if(status==CORE_STRUCTURAL_OK)result=ss_plate_result_json(response,a->session.revision,a->input_fingerprint);core_free(response);
        } else if(membrane) {
            CoreStructuralMembraneResult *response=core_calloc(1,sizeof(*response));
            if(!response)return fail(d,CORE_STRUCTURAL_ALLOCATION_FAILED,"Membrane result allocation failed");
            status=!strcmp(name,"solve_static")?structural_sim_session_solve_membrane(&a->session,(uint64_t)number,response,d):structural_sim_session_read_membrane(&a->session,(uint64_t)number,response,d);
            if(status==CORE_STRUCTURAL_OK)result=ss_membrane_result_json(response,a->session.revision,a->input_fingerprint);
            core_free(response);
        } else {
        CoreStructuralFrameResult *frame=core_calloc(1,sizeof(*frame));
        if(!frame)return fail(d,CORE_STRUCTURAL_ALLOCATION_FAILED,"Result buffer allocation failed");
        status=!strcmp(name,"solve_static") ? structural_sim_session_solve(&a->session,(uint64_t)number,frame,d) :
            structural_sim_session_read_result(&a->session,(uint64_t)number,frame,d);
        if(status==CORE_STRUCTURAL_OK) {
            char *text=ss_frame_result_text(frame,a->session.revision,a->input_fingerprint);
            if(text)result=cJSON_Parse(text);free(text);
        }
        core_free(frame);
        }
    }
    if(status!=CORE_STRUCTURAL_OK) { cJSON_Delete(result);return status; }
    if(!result) {
        if(model_accepted) {
            char message[192];snprintf(message,sizeof(message),"Model accepted at revision %llu; result serialization failed. Read session_state before retry.",(unsigned long long)a->session.revision);
            return fail(d,CORE_STRUCTURAL_ALLOCATION_FAILED,message);
        }
        return fail(d,CORE_STRUCTURAL_ALLOCATION_FAILED,"Command result serialization failed; inspect accepted state before retry.");
    }
    *out=result;return CORE_STRUCTURAL_OK;
}
