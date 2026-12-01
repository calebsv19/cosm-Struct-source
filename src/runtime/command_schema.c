#include "command_internal.h"
#include <math.h>
#include "core_sim.h"
#include "core_structural_spatial_dynamic.h"
#include <string.h>

static const char *const names[] = {"capabilities","session_state","inspect","validate","apply_model","solve_static","read_result","mesh_inspect","frame_operators","dynamic_baseline","transient_probe","dynamic_open","dynamic_read","dynamic_advance","dynamic_time","dynamic_restore","dynamic_close","spatial_inspect","spatial_validate","spatial_solve","scene_verify","experiment_solve","surface_experiment_solve","vibration_experiment_run","plastic_experiment_run","plastic_frame_experiment_run","softening_experiment_run","softening_beam_experiment_run","elastic_vibration_validate","elastic_vibration_run"};
static const char *const descriptions[] = {"Inspect available solver and transport capabilities.","Read owner revision and model/result availability.",
    "Inspect a candidate file without changing the owner.","Validate a candidate file without changing the owner.",
    "Apply a validated file at expected_revision; invalid/stale candidates preserve owner.",
    "Solve current revision and publish accepted frame, membrane or plate results.","Read the current revision's copied accepted result without re-solving.","Inspect a deterministic panel mesh from a candidate file without changing the owner.","Inspect admitted frame stiffness/inertia and coordinate maps without stepping or changing the owner.","Inspect admitted dynamic mass/modes/damping/history/initial state without advancing time.","Run a bounded ephemeral transient probe; no durable worker/history publication.","Open immutable driven dynamic owner on an exact rational time grid.","Read accepted dynamic checkpoint and optional full forces.","Advance guarded accepted ticks through the shared time adapter.","Admit exact elapsed time, pause or single-step without dropping backlog.","Restore a compatible verified dynamic checkpoint.","Close guarded dynamic owner.","Inspect spatial descriptor/basis/order foundation only; no solve or owner mutation.","Validate spatial descriptor/basis/order foundation only; no numerical admission or owner mutation.","Solve a bounded candidate spatial frame/shell assembly without changing planar or dynamic owners.","Verify a confined scene package against its externally expected bundle digest.","Solve an authored planar experiment at bounded moving-load controls without changing session owners.","Solve a finite pressure footprint on an authored plate surface at bounded X/Y controls.","Compute a bounded moving-force bridge vibration and ring-down history."};
const char *ss_command_name(size_t i) { return i < sizeof(names)/sizeof(names[0]) ? names[i] : NULL; }
const char *ss_command_description(size_t i) { if(i==29)return "Run saved elastic harmonic forcing with immutable held load and bounded sampled results.";if(i==28)return "Validate saved elastic vibration and held equilibrium without advancing history.";if(i==25)return "Run a bounded connected plastic frame history.";if(i==24)return "Run a bounded material beam history."; if(i==27)return "Run controlled pure-bending softening beam equilibrium and release.";if(i==26)return "Run a bounded strain-controlled tension softening material experiment.";return i < sizeof(names)/sizeof(names[0]) ? descriptions[i] : NULL; }
static int command(const char *name) {
    for (size_t i=0;ss_command_name(i);++i) if (!strcmp(name,names[i])) return (int)i;
    return -1;
}
bool ss_command_arguments(const char *name,const cJSON *args) {
    int index=command(name);if(index<0)return false;
    if(index==27){const char *keys[]={"path","history"};const cJSON *p=cJSON_GetObjectItemCaseSensitive(args,"path"),*h=cJSON_GetObjectItemCaseSensitive(args,"history");return ss_json_object(args,keys,2)&&cJSON_IsString(p)&&p->valuestring[0]&&strlen(p->valuestring)<SS_PATH_CAPACITY&&cJSON_IsArray(h)&&cJSON_GetArraySize(h)>=1&&cJSON_GetArraySize(h)<=64;}
    if(index==26){const char *keys[]={"path","strains"};const cJSON *p=cJSON_GetObjectItemCaseSensitive(args,"path"),*v=cJSON_GetObjectItemCaseSensitive(args,"strains");if(!ss_json_object(args,keys,2)||!cJSON_IsString(p)||!p->valuestring[0]||strlen(p->valuestring)>=SS_PATH_CAPACITY||!cJSON_IsArray(v)||cJSON_GetArraySize(v)<1||cJSON_GetArraySize(v)>64)return false;const cJSON *x=NULL;cJSON_ArrayForEach(x,v)if(!cJSON_IsNumber(x)||!isfinite(x->valuedouble)||x->valuedouble<0||x->valuedouble>.01)return false;return true;}
    if(index==25){const char *keys[]={"path","factors"};const cJSON *p=cJSON_GetObjectItemCaseSensitive(args,"path"),*f=cJSON_GetObjectItemCaseSensitive(args,"factors");return ss_json_object(args,keys,2)&&cJSON_IsString(p)&&p->valuestring[0]&&strlen(p->valuestring)<SS_PATH_CAPACITY&&cJSON_IsArray(f)&&cJSON_GetArraySize(f)>=1&&cJSON_GetArraySize(f)<=64;}
    if(index==24){const char *keys[]={"path","commands"};const cJSON *p=cJSON_GetObjectItemCaseSensitive(args,"path"),*c=cJSON_GetObjectItemCaseSensitive(args,"commands");return ss_json_object(args,keys,2)&&cJSON_IsString(p)&&p->valuestring[0]&&strlen(p->valuestring)<SS_PATH_CAPACITY&&cJSON_IsArray(c)&&cJSON_GetArraySize(c)>=1&&cJSON_GetArraySize(c)<=64;}
    if(index==23||index==28||index==29){const char *keys[]={"path"};const cJSON *p=cJSON_GetObjectItemCaseSensitive(args,"path");return ss_json_object(args,keys,1)&&cJSON_IsString(p)&&p->valuestring[0]&&strlen(p->valuestring)<SS_PATH_CAPACITY;}
    if(index==22){const char *keys[]={"path","force_n","x","y"};double force=0,x=0,y=0;const cJSON *p=cJSON_GetObjectItemCaseSensitive(args,"path");return ss_json_object(args,keys,4)&&cJSON_IsString(p)&&p->valuestring[0]&&strlen(p->valuestring)<SS_PATH_CAPACITY&&ss_json_number(args,"force_n",&force)&&force>=0&&force<=1e6&&ss_json_number(args,"x",&x)&&x>=0&&x<=1&&ss_json_number(args,"y",&y)&&y>=0&&y<=1;}
    if(index==21){const char *keys[]={"path","force_n","position"};double force=0,position=0;const cJSON *p=cJSON_GetObjectItemCaseSensitive(args,"path");return ss_json_object(args,keys,3)&&cJSON_IsString(p)&&p->valuestring[0]&&strlen(p->valuestring)<SS_PATH_CAPACITY&&ss_json_number(args,"force_n",&force)&&force>=0&&force<=1e6&&ss_json_number(args,"position",&position)&&position>=0&&position<=1;}
    if(index==20){const char *keys[]={"path","expected_bundle_sha256"};const cJSON *p=cJSON_GetObjectItemCaseSensitive(args,"path"),*h=cJSON_GetObjectItemCaseSensitive(args,"expected_bundle_sha256");return ss_json_object(args,keys,2)&&cJSON_IsString(p)&&*p->valuestring&&strlen(p->valuestring)<SS_PATH_CAPACITY-40&&cJSON_IsString(h)&&strlen(h->valuestring)==64;}
    if(index>=11&&index<17)return ss_dynamic_session_arguments(name,args);
    if(index==19){const char *fields[]={"path","load_factor","thermal_path"};const cJSON *path=cJSON_GetObjectItemCaseSensitive(args,"path");double factor=1;return ss_json_optional_object(args,fields,1,3)&&cJSON_IsString(path)&&*path->valuestring&&strlen(path->valuestring)<SS_PATH_CAPACITY&&(!cJSON_GetObjectItemCaseSensitive(args,"load_factor")||ss_json_number(args,"load_factor",&factor))&&fabs(factor)<=1e6&&(!cJSON_GetObjectItemCaseSensitive(args,"thermal_path")||(cJSON_IsString(cJSON_GetObjectItemCaseSensitive(args,"thermal_path"))&&cJSON_GetObjectItemCaseSensitive(args,"thermal_path")->valuestring[0]&&strlen(cJSON_GetObjectItemCaseSensitive(args,"thermal_path")->valuestring)<SS_PATH_CAPACITY));}
    if(index==10)return ss_transient_probe_arguments(args);
    if(index==9)return ss_dynamic_baseline_arguments(args)==CORE_STRUCTURAL_OK;
    if(index==8){const char *keys[]={"path","masses"};const cJSON *p=cJSON_GetObjectItemCaseSensitive(args,"path");return ss_json_optional_object(args,keys,1,2)&&cJSON_IsString(p)&&*p->valuestring&&strlen(p->valuestring)<SS_PATH_CAPACITY;}
    const char *const keys[] = {"path","expected_revision"};
    const char *const revision[] = {"expected_revision"};
    size_t count=index==4 ? 2u : index==2 || index==3 || index==5 || index==6 || index==7 || index==17 || index==18 ? 1u : 0u;
    if(!ss_json_object(args,(index==5||index==6) ? revision : keys,count))return false;
    if(index==2 || index==3 || index==4 || index==7 || index==17 || index==18) {
        const cJSON *path=cJSON_GetObjectItemCaseSensitive(args,"path");
        if(!cJSON_IsString(path)||!*path->valuestring||strlen(path->valuestring)>=SS_PATH_CAPACITY)return false;
    }
    if(index>=4&&index<=6) {
        double value;if(!ss_json_number(args,"expected_revision",&value)||value<0||value>(double)SS_JSON_INTEGER_MAX||floor(value)!=value)return false;
    }
    return true;
}
cJSON *ss_command_schema(const char *name) {
    int index=command(name);if(index<0)return NULL;
    if(index==27)return cJSON_Parse("{\"type\":\"object\",\"additionalProperties\":false,\"required\":[\"path\",\"history\"],\"properties\":{\"path\":{\"type\":\"string\"},\"history\":{\"type\":\"array\",\"minItems\":1,\"maxItems\":64,\"items\":{\"anyOf\":[{\"type\":\"number\",\"minimum\":0},{\"type\":\"string\",\"enum\":[\"release\"]}]}}}}");
    if(index==26)return cJSON_Parse("{\"type\":\"object\",\"additionalProperties\":false,\"required\":[\"path\",\"strains\"],\"properties\":{\"path\":{\"type\":\"string\"},\"strains\":{\"type\":\"array\",\"minItems\":1,\"maxItems\":64,\"items\":{\"type\":\"number\",\"minimum\":0,\"maximum\":0.01}}}}");
    if(index==25)return cJSON_Parse("{\"type\":\"object\",\"additionalProperties\":false,\"required\":[\"path\",\"factors\"],\"properties\":{\"path\":{\"type\":\"string\"},\"factors\":{\"type\":\"array\",\"minItems\":1,\"maxItems\":64,\"items\":{\"type\":\"number\"}}}}");
    if(index==24)return cJSON_Parse("{\"type\":\"object\",\"additionalProperties\":false,\"required\":[\"path\",\"commands\"],\"properties\":{\"path\":{\"type\":\"string\"},\"commands\":{\"type\":\"array\",\"minItems\":1,\"maxItems\":64,\"items\":{\"type\":\"object\",\"additionalProperties\":false,\"required\":[\"force_n\",\"temperature_c\",\"gradient_k\"],\"properties\":{\"force_n\":{\"type\":\"number\"},\"temperature_c\":{\"type\":\"number\"},\"gradient_k\":{\"type\":\"number\"}}}}}}");
    if(index==22)return cJSON_Parse("{\"type\":\"object\",\"additionalProperties\":false,\"required\":[\"path\",\"force_n\",\"x\",\"y\"],\"properties\":{\"path\":{\"type\":\"string\"},\"force_n\":{\"type\":\"number\",\"minimum\":0,\"maximum\":1000000},\"x\":{\"type\":\"number\",\"minimum\":0,\"maximum\":1},\"y\":{\"type\":\"number\",\"minimum\":0,\"maximum\":1}}}");
    if(index==21)return cJSON_Parse("{\"type\":\"object\",\"additionalProperties\":false,\"required\":[\"path\",\"force_n\",\"position\"],\"properties\":{\"path\":{\"type\":\"string\"},\"force_n\":{\"type\":\"number\",\"minimum\":0,\"maximum\":1000000},\"position\":{\"type\":\"number\",\"minimum\":0,\"maximum\":1}}}");
    if(index==20)return cJSON_Parse("{\"type\":\"object\",\"additionalProperties\":false,\"required\":[\"path\",\"expected_bundle_sha256\"],\"properties\":{\"path\":{\"type\":\"string\",\"minLength\":1},\"expected_bundle_sha256\":{\"type\":\"string\",\"pattern\":\"^[0-9a-f]{64}$\"}}}");
    if(index>=11&&index<17)return ss_dynamic_session_schema(name);
    if(index==10)return ss_transient_probe_schema();
    if(index==9)return ss_dynamic_baseline_schema();
    cJSON *schema=cJSON_CreateObject(),*properties=cJSON_CreateObject(),*required=cJSON_CreateArray();
    if(!schema||!properties||!required) { cJSON_Delete(schema);cJSON_Delete(properties);cJSON_Delete(required);return NULL; }
    cJSON_AddStringToObject(schema,"type","object");cJSON_AddBoolToObject(schema,"additionalProperties",false);
    cJSON_AddItemToObject(schema,"properties",properties);cJSON_AddItemToObject(schema,"required",required);
    if(index==2||index==3||index==4||index==7||index==8||index==17||index==18||index==19||index==23||index==28||index==29) {
        cJSON *path=cJSON_CreateObject();cJSON_AddStringToObject(path,"type","string");cJSON_AddNumberToObject(path,"minLength",1);
        cJSON_AddNumberToObject(path,"maxLength",SS_PATH_CAPACITY-1);cJSON_AddItemToObject(properties,"path",path);
        cJSON_AddItemToArray(required,cJSON_CreateString("path"));
    }
    if(index==19){cJSON *t=cJSON_AddObjectToObject(properties,"thermal_path");cJSON_AddStringToObject(t,"type","string");cJSON_AddNumberToObject(t,"minLength",1);cJSON_AddNumberToObject(t,"maxLength",SS_PATH_CAPACITY-1);cJSON *f=cJSON_AddObjectToObject(properties,"load_factor");cJSON_AddStringToObject(f,"type","number");cJSON_AddNumberToObject(f,"minimum",-1e6);cJSON_AddNumberToObject(f,"maximum",1e6);}
    if(index==8){
        cJSON *m=cJSON_AddObjectToObject(properties,"masses");cJSON_AddStringToObject(m,"type","array");cJSON_AddNumberToObject(m,"maxItems",128);
        cJSON *item=cJSON_AddObjectToObject(m,"items");cJSON_AddStringToObject(item,"type","object");cJSON_AddBoolToObject(item,"additionalProperties",false);
        cJSON *props=cJSON_AddObjectToObject(item,"properties"),*req=cJSON_AddArrayToObject(item,"required");
        const char *fields[]={"id","node","mass_kg","inertia_kg_m2"};
        for(unsigned j=0;j<4;j++){cJSON *f=cJSON_AddObjectToObject(props,fields[j]);cJSON_AddStringToObject(f,"type",j<2?"string":"number");if(j<2){cJSON_AddNumberToObject(f,"minLength",1);cJSON_AddNumberToObject(f,"maxLength",47);}else cJSON_AddNumberToObject(f,"minimum",0);if(j<3)cJSON_AddItemToArray(req,cJSON_CreateString(fields[j]));}
    }
    if(index>=4&&index<=6) {
        cJSON *revision=cJSON_CreateObject();cJSON_AddStringToObject(revision,"type","integer");cJSON_AddNumberToObject(revision,"minimum",0);
        cJSON_AddNumberToObject(revision,"maximum",(double)SS_JSON_INTEGER_MAX);cJSON_AddItemToObject(properties,"expected_revision",revision);
        cJSON_AddItemToArray(required,cJSON_CreateString("expected_revision"));
    }
    return schema;
}
cJSON *ss_capabilities_json(void) {
    cJSON *r=cJSON_Parse("{\"schema\":\"structural_sim_capabilities_v1\",\"phase\":\"SS3\",\"inspect\":true,\"validate\":true,\"solve_static\":true,\"mcp\":true,"
        "\"input_schema\":\"structural_sim_model_v1\",\"profiles\":[\"frame_2d\",\"membrane_2d\",\"plate_2d\"],\"solve_profiles\":[\"frame_linear_uniform_v1\",\"membrane_q4_v1\",\"plate_mitc4_rectangular_v1\"],"
        "\"gravity\":true,\"elastic_joints\":true,\"uniform_member_loads\":true,\"member_recovery\":true,\"authored_limits\":true,\"panel_solve\":true,\"orthotropic_membrane\":true,\"mesh_inspect\":true,\"full_membrane_qualification\":true,\"membrane_qualification_profile\":\"SS2_linear_plane_stress_v1\","
        "\"transports\":[\"agent-stdio\",\"mcp-stdio\"],\"mcp_protocol_version\":\"2025-11-25\"}");
    if(r) { cJSON_AddBoolToObject(r,"saved_elastic_vibration",true);cJSON_AddStringToObject(r,"elastic_vibration_schema","structural_sim_elastic_vibration_experiment_v1"); cJSON_AddNumberToObject(r,"spatial_static_free_limit",CORE_STRUCTURAL_SPATIAL_STATIC_FREE_LIMIT);cJSON_AddNumberToObject(r,"spatial_dynamic_free_limit",CORE_STRUCTURAL_SPATIAL_DYNAMIC_FREE_LIMIT);cJSON_AddBoolToObject(r,"prescribed_member_thermal_strain",true);cJSON_AddBoolToObject(r,"spatial_foundation",true);cJSON_AddItemToObject(r,"spatial_descriptor_profiles",cJSON_Parse("[\"frame_3d\",\"shell_3d\",\"assembly_3d\"]"));cJSON_AddStringToObject(r,"spatial_input_schema","structural_sim_spatial_model_v1");cJSON_AddStringToObject(r,"spatial_scope","SS8.12 spatial frames and flat rectangular shells/mixed assemblies, physical inertia and explicit massless condensation, modal/transient and durable local execution; no scene mapping");cJSON_AddBoolToObject(r,"spatial_solve",true);cJSON_AddBoolToObject(r,"spatial_dynamics",true);cJSON_AddBoolToObject(r,"ss8_qualified",false);cJSON_AddBoolToObject(r,"dynamic_sessions",true);cJSON_AddStringToObject(r,"core_sim_version",core_sim_version());cJSON_AddBoolToObject(r,"frame_operators",true);cJSON_AddBoolToObject(r,"dynamic_baseline",true);cJSON_AddBoolToObject(r,"transient_solve",true);cJSON_AddStringToObject(r,"transient_scope","guarded driven sessions and checkpoint restore; durable runs through shared workbench; no playback"); cJSON_AddBoolToObject(r,"plate_bending",true);cJSON_AddBoolToObject(r,"orthotropic_plate",true);cJSON_AddBoolToObject(r,"finite_pressure_patches",true);cJSON_AddBoolToObject(r,"full_plate_qualification",true);cJSON_AddStringToObject(r,"plate_qualification_profile","SS3_linear_mindlin_rectangular_v1"); cJSON_AddStringToObject(r,"program_version",STRUCTURAL_SIM_VERSION);cJSON_AddStringToObject(r,"core_version",core_structural_version());
        cJSON_AddNumberToObject(r,"input_limit_bytes",STRUCTURAL_SIM_INPUT_LIMIT);cJSON_AddNumberToObject(r,"json_integer_max",(double)SS_JSON_INTEGER_MAX); }
    return r;
}
cJSON *ss_diagnostic_json(const CoreStructuralDiagnostic *d) {
    cJSON *r=cJSON_CreateObject();if(!r)return NULL;
    cJSON_AddStringToObject(r,"status",core_structural_status_name(d->status));cJSON_AddStringToObject(r,"entity_id",d->entity_id);cJSON_AddStringToObject(r,"message",d->message);
    if(d->has_attempt_metrics) {
        cJSON *a=cJSON_AddObjectToObject(r,"attempt");cJSON_AddBoolToObject(a,"accepted",false);
        cJSON_AddNumberToObject(a,"free_coordinates",(double)d->attempt_free_coordinates);cJSON_AddNumberToObject(a,"geometric_rank",(double)d->attempt_geometric_rank);
        cJSON_AddNumberToObject(a,"minimum_scaled_pivot",d->attempt_minimum_scaled_pivot);cJSON_AddNumberToObject(a,"relative_residual",d->attempt_relative_residual);
        cJSON_AddNumberToObject(a,"force_balance_n",d->attempt_force_balance_n);cJSON_AddNumberToObject(a,"moment_balance_nm",d->attempt_moment_balance_nm);
    }
    return r;
}
