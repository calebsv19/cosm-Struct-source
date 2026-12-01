#include "dynamic_session_internal.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
/* Explicit member names/offsets avoid binary struct persistence or padding. */
typedef struct Metric {const char *key;size_t offset;} Metric;
#define P(key,member) {key,offsetof(CoreStructuralTransientState,physical)+offsetof(CoreStructuralInitialState,member)}
#define S(key,member) {key,offsetof(CoreStructuralTransientState,member)}
static const Metric metrics[]={P("time_s",time),P("reduced_strain_energy_j",strain_energy_j),P("reduced_kinetic_energy_j",kinetic_energy_j),P("reduced_damping_power_w",damping_power_w),P("relative_residual",relative_residual),S("load_factor",load_factor),S("reduced_effective_work_j",external_work_j),S("reduced_dissipated_work_j",dissipated_work_j),S("reduced_energy_balance_j",energy_balance_j),S("full_strain_energy_j",full_strain_energy_j),S("full_kinetic_energy_j",full_kinetic_energy_j),S("applied_work_j",applied_work_j),S("support_work_j",support_work_j),S("full_dissipated_work_j",full_dissipated_work_j),S("support_quadrature_defect_j",support_quadrature_defect_j),S("full_energy_balance_j",full_energy_balance_j)};
static cJSON *exact(double value){char bytes[40];if(value==0&&signbit(value))(void)snprintf(bytes,sizeof(bytes),"-0.0");else (void)snprintf(bytes,sizeof(bytes),"%.17g",value);return cJSON_CreateRaw(bytes);}
static cJSON *vector(const double *values,size_t n){cJSON *a=cJSON_CreateArray();if(a)for(size_t i=0;i<n;i++)cJSON_AddItemToArray(a,exact(values[i]));return a;}
cJSON *ss_dynamic_state_json(const CoreStructuralTransientState *s){
    cJSON *r=cJSON_CreateObject();if(!r)return NULL;cJSON_AddNumberToObject(r,"tick",(double)s->tick);cJSON_AddNumberToObject(r,"coordinates",(double)s->physical.coordinates);
    for(size_t i=0;i<sizeof(metrics)/sizeof(*metrics);i++)cJSON_AddItemToObject(r,metrics[i].key,exact(*(const double *)((const char *)s+metrics[i].offset)));
    cJSON_AddItemToObject(r,"u",vector(s->physical.u,s->physical.coordinates));cJSON_AddItemToObject(r,"v",vector(s->physical.v,s->physical.coordinates));cJSON_AddItemToObject(r,"a",vector(s->physical.a,s->physical.coordinates));return r;
}
bool ss_dynamic_state_parse(const cJSON *r,size_t n,CoreStructuralTransientState *out){
    const char *keys[21]={"tick","coordinates","u","v","a"};for(size_t i=0;i<16;i++)keys[5+i]=metrics[i].key;if(!ss_json_object(r,keys,21))return false;CoreStructuralTransientState s={0};double tick,coordinates;
    if(!ss_json_number(r,"tick",&tick)||tick<0||tick>1000000||floor(tick)!=tick||!ss_json_number(r,"coordinates",&coordinates)||coordinates!=(double)n||!ss_json_vector(r,"u",s.physical.u,n)||!ss_json_vector(r,"v",s.physical.v,n)||!ss_json_vector(r,"a",s.physical.a,n))return false;s.tick=(uint64_t)tick;s.physical.coordinates=n;
    for(size_t i=0;i<16;i++)if(!ss_json_number(r,metrics[i].key,(double *)((char *)&s+metrics[i].offset)))return false;*out=s;return true;
}
cJSON *ss_dynamic_checkpoint_json(const SsDynamicRuntime *r){
    cJSON *j=cJSON_CreateObject();if(!j)return NULL;char binding[24];(void)snprintf(binding,sizeof(binding),"%016llx",(unsigned long long)r->binding);cJSON_AddStringToObject(j,"schema","structural_sim_dynamic_checkpoint_v1");cJSON_AddStringToObject(j,"core_version",core_structural_version());cJSON_AddStringToObject(j,"binding",binding);cJSON_AddItemToObject(j,"state",ss_dynamic_state_json(core_structural_transient_state(r->owner)));cJSON *clock=cJSON_AddObjectToObject(j,"clock");cJSON_AddNumberToObject(clock,"pending_ticks",(double)r->pending_ticks);cJSON_AddBoolToObject(clock,"paused",r->paused);return j;
}
cJSON *ss_dynamic_snapshot(const SsDynamicRuntime *r,bool forces,CoreStructuralDiagnostic *d){
    cJSON *j=cJSON_CreateObject();if(!j)return NULL;const CoreStructuralTransientState *s=core_structural_transient_state(r->owner);cJSON_AddStringToObject(j,"schema","structural_sim_dynamic_session_v1");cJSON_AddBoolToObject(j,"ss7_qualified",false);cJSON_AddStringToObject(j,"core_sim_version",core_sim_version());cJSON_AddNumberToObject(j,"maximum_steps",(double)r->maximum_steps);cJSON_AddNumberToObject(j,"free_coordinates",(double)core_structural_transient_operators(r->owner)->free_coordinates);cJSON_AddNumberToObject(j,"cadence_ticks",(double)r->cadence.ticks);cJSON_AddItemToObject(j,"checkpoint",ss_dynamic_checkpoint_json(r));
    CoreSimDuration elapsed;CoreSimTimePoint zero,point;CoreSimTimeRatio ratio;
    if(core_sim_duration_scale(r->cadence,(CoreSimTimeRatio){s->tick,1},&elapsed)!=CORE_SIM_TIME_OK||core_sim_time_point_make(r->timebase,0,&zero)!=CORE_SIM_TIME_OK||core_sim_time_point_add(zero,elapsed,&point)!=CORE_SIM_TIME_OK||core_sim_time_point_to_seconds(point,&ratio)!=CORE_SIM_TIME_OK){cJSON_Delete(j);return NULL;}
    cJSON *time=cJSON_AddObjectToObject(j,"logical_time");cJSON_AddNumberToObject(time,"ticks",(double)point.ticks);cJSON_AddNumberToObject(time,"ticks_per_second",(double)r->timebase.ticks_per_second);cJSON_AddNumberToObject(time,"seconds_numerator",(double)ratio.numerator);cJSON_AddNumberToObject(time,"seconds_denominator",(double)ratio.denominator);
    cJSON_AddNumberToObject(j,"pending_time_ticks",(double)r->pending_ticks);cJSON_AddBoolToObject(j,"paused",r->paused);
    if(forces){CoreStructuralTransientForces f;if(core_structural_transient_forces(r->owner,&f,d)!=CORE_STRUCTURAL_OK){cJSON_Delete(j);return NULL;}cJSON *full=cJSON_AddObjectToObject(j,"full");const char *keys[]={"u","v","a","elastic","inertial","damping","applied","constraint"};const double *values[]={f.u,f.v,f.a,f.elastic,f.inertial,f.damping,f.applied,f.constraint};for(size_t i=0;i<8;i++)cJSON_AddItemToObject(full,keys[i],cJSON_CreateDoubleArray(values[i],(int)f.count));cJSON_AddNumberToObject(full,"projected_relative_residual",f.projected_relative_residual);}
    return j;
}
