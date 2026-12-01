#include "command_internal.h"
#include "../document/spatial_document.h"
#include "core_structural_spatial_frame.h"
#include "core_base.h"
#include "core_structural_thermal_strain.h"
bool ss_thermal_document_read(const char *,CoreStructuralThermalStrainInput *,uint64_t *,CoreStructuralDiagnostic *);
void ss_thermal_result_output(cJSON *,const CoreStructuralSpatialStaticResult *);
#include <stdio.h>
#include <string.h>
void ss_spatial_shell_output(cJSON *,const CoreStructuralSpatialStaticResult *);
static cJSON *vec(const double *v,size_t n){cJSON *a=cJSON_CreateArray();for(size_t i=0;i<n;i++){char text[40];snprintf(text,sizeof(text),"%.17g",v[i]);cJSON_AddItemToArray(a,cJSON_CreateRaw(text));}return a;}
cJSON *ss_spatial_result_json(const CoreStructuralSpatialStaticResult *v){
    cJSON *r=cJSON_CreateObject();if(!r)return NULL;
    cJSON_AddStringToObject(r,"schema","structural_sim_spatial_static_v1");cJSON_AddStringToObject(r,"status","ok");cJSON_AddStringToObject(r,"checkpoint",v->panel_count?"SS8.9":"SS8.5");cJSON_AddStringToObject(r,"core_version",core_structural_version());cJSON_AddStringToObject(r,"profile",v->panel_count?(v->member_count?"spatial_mixed_frame_shell_v1":"spatial_shell_q4_mitc4_v1"):"spatial_frame_euler_bernoulli_v1");cJSON_AddBoolToObject(r,"ss8_qualified",false);cJSON_AddBoolToObject(r,"physical_time_advance",false);
    cJSON_AddStringToObject(r,"scope",v->panel_count?"linear small-displacement homogeneous rectangular shells and optional isotropic frames; no warping, buckling, fracture or dynamics":"linear small displacement isotropic uniform-section frame; no shells, warping, buckling, fracture or dynamics");
    cJSON_AddStringToObject(r,"reactions_scope","aggregate nodal constraint reactions including ties; individual exact-joint force sharing is not assessed");cJSON_AddStringToObject(r,"deflection_scope","conservative Euclidean bound from separate component maxima relative to member chord");cJSON_AddStringToObject(r,"shear_scope","conservative effective-area transverse plus authored torsion-modulus bound; no cross-section failure interaction");
    cJSON_AddNumberToObject(r,"coordinates",(double)v->coordinates);cJSON_AddNumberToObject(r,"free_coordinates",(double)v->free_coordinates);cJSON_AddNumberToObject(r,"inactive_rotations",(double)v->inactive_rotations);cJSON_AddNumberToObject(r,"scratch_bytes",(double)v->scratch_bytes);
    cJSON_AddNumberToObject(r,"load_factor",v->load_factor);cJSON_AddNumberToObject(r,"strain_energy_j",v->strain_energy_j);cJSON_AddNumberToObject(r,"relative_residual",v->relative_residual);cJSON_AddNumberToObject(r,"minimum_scaled_pivot",v->minimum_scaled_pivot);cJSON_AddItemToObject(r,"force_balance_n",vec(v->force_balance_n,3));cJSON_AddItemToObject(r,"moment_balance_nm",vec(v->moment_balance_nm,3));
    cJSON *nodes=cJSON_AddArrayToObject(r,"nodes");for(size_t i=0;i<v->node_count;i++){const CoreStructuralSpatialNodeResult *n=&v->nodes[i];cJSON *p=cJSON_CreateObject();cJSON_AddStringToObject(p,"id",n->id);cJSON_AddItemToObject(p,"displacement",vec(n->displacement,6));cJSON_AddItemToObject(p,"applied",vec(n->applied,6));cJSON_AddItemToObject(p,"reaction",vec(n->reaction,6));cJSON_AddItemToArray(nodes,p);}
    cJSON *members=cJSON_AddArrayToObject(r,"members");for(size_t i=0;i<v->member_count;i++){
        const CoreStructuralSpatialMemberResult *m=&v->members[i];cJSON *p=cJSON_CreateObject();cJSON_AddStringToObject(p,"id",m->id);cJSON_AddNumberToObject(p,"length_m",m->length_m);cJSON_AddItemToObject(p,"local_displacement",vec(m->local_displacement,12));cJSON_AddItemToObject(p,"end_forces",vec(m->end_forces,12));cJSON_AddItemToObject(p,"uniform_load",vec(m->uniform_load,3));cJSON *c=cJSON_AddArrayToObject(p,"displacement_coefficients");for(unsigned j=0;j<3;j++)cJSON_AddItemToArray(c,vec(m->displacement_coefficients[j],5));cJSON_AddItemToObject(p,"chord_deflection_components_m",vec(m->chord_deflection_components_m,2));
#define NUMBER(name) cJSON_AddNumberToObject(p,#name,m->name)
#define FLAG(name) cJSON_AddBoolToObject(p,#name,m->name)
        NUMBER(chord_deflection_bound_m);NUMBER(maximum_tension_pa);NUMBER(maximum_compression_pa);NUMBER(shear_stress_bound_pa);NUMBER(stress_utilization);NUMBER(deflection_utilization);FLAG(normal_stress_assessed);FLAG(shear_stress_assessed);FLAG(stress_limits_assessed);FLAG(deflection_limit_assessed);
#undef NUMBER
#undef FLAG
        cJSON_AddItemToArray(members,p);
    }
    cJSON *connections=cJSON_AddArrayToObject(r,"connections");for(size_t i=0;i<v->connection_count;i++){const CoreStructuralSpatialConnectionResult *j=&v->connections[i];cJSON *p=cJSON_CreateObject();cJSON_AddStringToObject(p,"id",j->id);cJSON_AddItemToObject(p,"relative_displacement",vec(j->relative_displacement,6));cJSON_AddItemToObject(p,"force_on_a_local",vec(j->force_on_a_local,6));cJSON_AddBoolToObject(p,"force_assessed",j->force_assessed);cJSON_AddBoolToObject(p,"limits_assessed",j->limits_assessed);cJSON_AddNumberToObject(p,"utilization",j->utilization);cJSON_AddItemToArray(connections,p);}
    if(v->panel_count)ss_spatial_shell_output(r,v);
    if(v->prescribed_thermal)ss_thermal_result_output(r,v);
    return r;
}
CoreStructuralStatus ss_spatial_solve_command(StructuralSimApp *a,const cJSON *args,cJSON **out,CoreStructuralDiagnostic *d){
    const char *path=cJSON_GetObjectItemCaseSensitive(args,"path")->valuestring;if(!ss_resolve_model_path(a->input_root,path,a->path,d))return d->status;
    CoreStructuralSpatialModel *m=core_calloc(1,sizeof(*m));CoreStructuralSpatialStaticResult *r=core_calloc(1,sizeof(*r));CoreStructuralThermalStrainInput *thermal=NULL;uint64_t thermal_hash=0;CoreStructuralSpatialAnalysis *owner=NULL;CoreStructuralStatus s=CORE_STRUCTURAL_ALLOCATION_FAILED;
    if(!m||!r)goto done;const cJSON *tp=cJSON_GetObjectItemCaseSensitive(args,"thermal_path");
    if(tp){if(!ss_resolve_model_path(a->input_root,tp->valuestring,a->path,d)){s=d->status;goto done;}thermal=core_calloc(1,sizeof(*thermal));if(!thermal)goto done;if(!ss_thermal_document_read(a->path,thermal,&thermal_hash,d)){s=d->status;goto done;}if(!ss_resolve_model_path(a->input_root,path,a->path,d)){s=d->status;goto done;}}
    uint64_t hash=0;if(!ss_spatial_document_read(a->path,m,&hash,d)){s=d->status;goto done;}s=core_structural_spatial_analysis_create(m,&owner,d);double factor=1;(void)ss_json_number(args,"load_factor",&factor);if(s==CORE_STRUCTURAL_OK)s=thermal?core_structural_spatial_solve_thermal_static(owner,factor,thermal,r,d):core_structural_spatial_solve_static(owner,factor,r,d);
    if(s==CORE_STRUCTURAL_OK){*out=ss_spatial_result_json(r);if(!*out)s=CORE_STRUCTURAL_ALLOCATION_FAILED;else {char hex[24];snprintf(hex,sizeof(hex),"%016llx",(unsigned long long)hash);cJSON_AddStringToObject(*out,"input_fingerprint_fnv1a64",hex);if(thermal){snprintf(hex,sizeof(hex),"%016llx",(unsigned long long)thermal_hash);cJSON_AddStringToObject(*out,"thermal_input_fingerprint_fnv1a64",hex);}cJSON_AddNumberToObject(*out,"revision",(double)a->session.revision);}}
 done:core_free(thermal);core_structural_spatial_analysis_destroy(owner);core_free(r);core_free(m);if(s==CORE_STRUCTURAL_ALLOCATION_FAILED){memset(d,0,sizeof(*d));d->status=s;snprintf(d->message,sizeof(d->message),"Spatial solve allocation failed");}return s;
}
