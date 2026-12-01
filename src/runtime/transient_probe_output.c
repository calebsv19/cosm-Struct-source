#include "command_internal.h"
#include "core_structural_transient.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
static CoreStructuralStatus fail(CoreStructuralDiagnostic *d,const char *message){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;(void)snprintf(d->message,sizeof(d->message),"%s",message);return d->status;}
bool ss_transient_probe_arguments(const cJSON *a){const char *keys[]={"path","dt_s","steps","sample_every","history","initial","damping","masses"};const cJSON *p=cJSON_GetObjectItemCaseSensitive(a,"path");return ss_json_optional_object(a,keys,1,8)&&cJSON_IsString(p)&&*p->valuestring&&strlen(p->valuestring)<SS_PATH_CAPACITY;}
cJSON *ss_transient_probe_schema(void){
    cJSON *s=ss_dynamic_baseline_schema();if(!s)return NULL;cJSON *p=cJSON_GetObjectItemCaseSensitive(s,"properties");cJSON_DeleteItemFromObjectCaseSensitive(p,"mode_count");
    const char *names[]={"dt_s","steps","sample_every"};for(unsigned i=0;i<3;i++){cJSON *v=cJSON_AddObjectToObject(p,names[i]);cJSON_AddStringToObject(v,"type",i?"integer":"number");cJSON_AddNumberToObject(v,i?"minimum":"exclusiveMinimum",i?1:0);if(i)cJSON_AddNumberToObject(v,"maximum",2048);}return s;
}
static bool number(const cJSON *o,const char *key,double *v){return !cJSON_HasObjectItem(o,key)||ss_json_number(o,key,v);}
static cJSON *sample_json(const CoreStructuralTransientState *s){
    cJSON *r=cJSON_CreateObject();if(!r)return NULL;size_t n=s->physical.coordinates;cJSON_AddNumberToObject(r,"tick",(double)s->tick);cJSON_AddNumberToObject(r,"time_s",s->physical.time);cJSON_AddNumberToObject(r,"load_factor",s->load_factor);
    cJSON_AddItemToObject(r,"u",cJSON_CreateDoubleArray(s->physical.u,(int)n));cJSON_AddItemToObject(r,"v",cJSON_CreateDoubleArray(s->physical.v,(int)n));cJSON_AddItemToObject(r,"a",cJSON_CreateDoubleArray(s->physical.a,(int)n));
    cJSON_AddNumberToObject(r,"relative_residual",s->physical.relative_residual);cJSON_AddNumberToObject(r,"strain_energy_j",s->physical.strain_energy_j);cJSON_AddNumberToObject(r,"kinetic_energy_j",s->physical.kinetic_energy_j);cJSON_AddNumberToObject(r,"damping_power_w",s->physical.damping_power_w);cJSON_AddNumberToObject(r,"external_work_j",s->external_work_j);cJSON_AddNumberToObject(r,"dissipated_work_j",s->dissipated_work_j);cJSON_AddNumberToObject(r,"energy_balance_j",s->energy_balance_j);return r;
}
CoreStructuralStatus ss_transient_probe_command(StructuralSimApp *app,const cJSON *args,cJSON **out,CoreStructuralDiagnostic *d){
    double dt=.001,steps=1,stride=1;if(!number(args,"dt_s",&dt)||!number(args,"steps",&steps)||!number(args,"sample_every",&stride)||dt<=0||steps<1||steps>2048||floor(steps)!=steps||stride<1||stride>2048||floor(stride)!=stride)return fail(d,"Invalid bounded transient probe schedule");
    /* Reuse the existing strict baseline parser/initializer and basis serializer. */
    cJSON *baseargs=cJSON_Duplicate(args,true),*base=NULL,*result=NULL;CoreStructuralTransient *owner=NULL;CoreStructuralTransientFields *fields=NULL;CoreStructuralStatus status=CORE_STRUCTURAL_ALLOCATION_FAILED;
    if(!baseargs)goto done;cJSON_DeleteItemFromObjectCaseSensitive(baseargs,"dt_s");cJSON_DeleteItemFromObjectCaseSensitive(baseargs,"steps");cJSON_DeleteItemFromObjectCaseSensitive(baseargs,"sample_every");
    status=ss_dynamic_baseline_command(app,baseargs,&base,d);if(status!=CORE_STRUCTURAL_OK)goto done;
    size_t n=(size_t)cJSON_GetObjectItemCaseSensitive(base,"free_coordinates")->valuedouble;
    size_t samples=1+(size_t)steps/(size_t)stride+((size_t)steps%(size_t)stride!=0);
    if(samples>257||samples*(3*n+12)>200000){status=fail(d,"Probe output sample budget exceeded; increase sample_every");goto done;}
    double u[768],v[768];if(!ss_json_vector(base,"u",u,n)||!ss_json_vector(base,"v",v,n)){status=fail(d,"Initial copied state unavailable");goto done;}
    CoreStructuralFrameInertia masses={0};if(!ss_json_inertia(cJSON_GetObjectItemCaseSensitive(args,"masses"),&masses)){status=fail(d,"Invalid transient masses");goto done;}
    CoreStructuralTransientSettings settings={dt,cJSON_GetObjectItemCaseSensitive(base,"alpha_m_per_s")->valuedouble,cJSON_GetObjectItemCaseSensitive(base,"beta_k_s")->valuedouble,(uint64_t)steps};double origin=cJSON_GetObjectItemCaseSensitive(base,"initial_time_s")->valuedouble;CoreStructuralHistory history;CoreStructuralHistorySample h;
    status=ss_dynamic_history(cJSON_GetObjectItemCaseSensitive(args,"history"),&history,origin,&h,d);if(status!=CORE_STRUCTURAL_OK)goto done;
    status=core_structural_transient_create(app->candidate,&masses,&settings,CORE_STRUCTURAL_INITIAL_AUTHORED,origin,h.value,u,v,n,&owner,d);if(status!=CORE_STRUCTURAL_OK)goto done;
    result=cJSON_CreateObject();if(!result){status=CORE_STRUCTURAL_ALLOCATION_FAILED;goto done;}
    cJSON_AddStringToObject(result,"schema","structural_sim_transient_probe_v1");cJSON_AddStringToObject(result,"status","ok");cJSON_AddStringToObject(result,"core_version",core_structural_version());cJSON_AddStringToObject(result,"profile",core_structural_profile_name(core_structural_transient_operators(owner)->profile));cJSON_AddBoolToObject(result,"physical_time_advance",true);cJSON_AddBoolToObject(result,"ss7_qualified",false);cJSON_AddNumberToObject(result,"dt_s",dt);cJSON_AddNumberToObject(result,"free_coordinates",(double)n);
    const char *copied[]={"free_order","full_order","expansion","mesh"};for(size_t i=0;i<4;i++){const cJSON *item=cJSON_GetObjectItemCaseSensitive(base,copied[i]);if(item)cJSON_AddItemToObject(result,copied[i],cJSON_Duplicate(item,true));}
    cJSON *array=cJSON_AddArrayToObject(result,"samples");cJSON_AddItemToArray(array,sample_json(core_structural_transient_state(owner)));double maximum_residual=0,maximum_energy_error=0;
    for(uint64_t i=0;i<(uint64_t)steps;i++){
        if(history.count){status=core_structural_history_evaluate(&history,origin+(double)(i+1)*dt,&h,d);if(status!=CORE_STRUCTURAL_OK)goto done;}
        status=core_structural_transient_step(owner,i,h.value,d);if(status!=CORE_STRUCTURAL_OK)goto done;
        const CoreStructuralTransientState *state=core_structural_transient_state(owner);maximum_residual=fmax(maximum_residual,state->physical.relative_residual);maximum_energy_error=fmax(maximum_energy_error,fabs(state->energy_balance_j));
        if((i+1)%(uint64_t)stride==0||i+1==(uint64_t)steps)cJSON_AddItemToArray(array,sample_json(state));
    }
    cJSON_AddNumberToObject(result,"maximum_step_relative_residual",maximum_residual);cJSON_AddNumberToObject(result,"maximum_energy_balance_error_j",maximum_energy_error);
    CoreStructuralTransientForces force;status=core_structural_transient_forces(owner,&force,d);if(status!=CORE_STRUCTURAL_OK)goto done;cJSON *f=cJSON_AddObjectToObject(result,"final_full");
    const char *names[]={"u","v","a","elastic","inertial","damping","applied","constraint"};const double *values[]={force.u,force.v,force.a,force.elastic,force.inertial,force.damping,force.applied,force.constraint};for(size_t i=0;i<8;i++)cJSON_AddItemToObject(f,names[i],cJSON_CreateDoubleArray(values[i],(int)force.count));cJSON_AddNumberToObject(f,"projected_relative_residual",force.projected_relative_residual);cJSON_AddStringToObject(f,"constraint_scope","full generalized constraint forces including internal ties; no per-support decomposition");
    fields=core_calloc(1,sizeof(*fields));if(!fields){status=CORE_STRUCTURAL_ALLOCATION_FAILED;goto done;}status=core_structural_transient_fields(owner,fields,d);if(status!=CORE_STRUCTURAL_OK)goto done;
    array=cJSON_AddArrayToObject(result,"final_fields");bool frame=core_structural_transient_operators(owner)->profile==CORE_STRUCTURAL_FRAME_2D;bool plate=core_structural_transient_operators(owner)->profile==CORE_STRUCTURAL_PLATE_2D;
    for(size_t i=0;i<fields->count;i++){
        cJSON *entry=cJSON_CreateObject();cJSON_AddStringToObject(entry,"id",fields->id[i]);cJSON_AddItemToArray(array,entry);
        if(frame){cJSON_AddItemToObject(entry,"local_u",cJSON_CreateDoubleArray(fields->frame_local_u[i],6));cJSON_AddItemToObject(entry,"elastic_end_force",cJSON_CreateDoubleArray(fields->frame_end_force[i],6));}
        else{cJSON *points=cJSON_AddArrayToObject(entry,"points");for(size_t q=0;q<4;q++){cJSON *point=cJSON_CreateObject();cJSON_AddItemToArray(points,point);cJSON_AddItemToObject(point,plate?"curvature_per_m":"strain",cJSON_CreateDoubleArray(fields->strain[i][q],3));cJSON_AddItemToObject(point,plate?"moment_nm_per_m":"stress_pa",cJSON_CreateDoubleArray(fields->stress[i][q],3));if(plate)cJSON_AddItemToObject(point,"shear_n_per_m",cJSON_CreateDoubleArray(fields->shear_resultant[i][q],2));}}
    }*out=result;result=NULL;
done:
    cJSON_Delete(baseargs);cJSON_Delete(base);cJSON_Delete(result);core_free(fields);core_structural_transient_destroy(owner);if(status==CORE_STRUCTURAL_ALLOCATION_FAILED){memset(d,0,sizeof(*d));d->status=status;(void)snprintf(d->message,sizeof(d->message),"Transient probe allocation failed");}return status;
}
