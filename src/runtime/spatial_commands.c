#include "command_internal.h"
#include "../document/spatial_document.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
static cJSON *number(double x) { char text[40];snprintf(text,sizeof(text),x==0&&signbit(x)?"-0.0":"%.17g",x);return cJSON_CreateRaw(text); }
static cJSON *vector(const double *x,size_t n) { cJSON *r=cJSON_CreateArray();if(r)for(size_t i=0;i<n;i++)cJSON_AddItemToArray(r,number(x[i]));return r; }
static cJSON *bases(const CoreStructuralSpatialElementBasis *b,size_t count) {
    cJSON *array=cJSON_CreateArray();if(!array)return NULL;
    for(size_t i=0;i<count;i++){cJSON *p=cJSON_CreateObject();if(!p){cJSON_Delete(array);return NULL;}cJSON_AddStringToObject(p,"id",b[i].id);cJSON_AddItemToObject(p,"origin_m",vector(b[i].basis.origin_m,3));cJSON *axes=cJSON_AddArrayToObject(p,"axes_local_to_world");for(unsigned j=0;j<3;j++)cJSON_AddItemToArray(axes,vector(b[i].basis.axes[j],3));cJSON_AddItemToArray(array,p);}return array;
}
CoreStructuralStatus ss_spatial_command(StructuralSimApp *a,const cJSON *args,cJSON **out,CoreStructuralDiagnostic *d) {
    const char *path=cJSON_GetObjectItemCaseSensitive(args,"path")->valuestring;
    if(!ss_resolve_model_path(a->input_root,path,a->path,d))return d->status;
    CoreStructuralSpatialModel *m=core_calloc(1,sizeof(*m));CoreStructuralSpatialLayout *v=core_calloc(1,sizeof(*v));
    if(!m||!v){core_free(m);core_free(v);memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_ALLOCATION_FAILED;return d->status;}
    uint64_t fingerprint=0;CoreStructuralStatus status;
    if(!ss_spatial_document_read(a->path,m,&fingerprint,d)){status=d->status;goto done;}
    status=core_structural_spatial_compile(m,v,d);if(status!=CORE_STRUCTURAL_OK)goto done;
    cJSON *r=cJSON_CreateObject();if(!r){status=CORE_STRUCTURAL_ALLOCATION_FAILED;goto done;}
    cJSON_AddStringToObject(r,"schema","structural_sim_spatial_foundation_v1");cJSON_AddStringToObject(r,"status","ok");cJSON_AddStringToObject(r,"checkpoint","SS8.2");cJSON_AddStringToObject(r,"core_version",core_structural_version());cJSON_AddStringToObject(r,"profile",core_structural_spatial_profile_name(v->profile));
    cJSON_AddStringToObject(r,"validation_scope","descriptors_bases_coordinate_order_only");cJSON_AddStringToObject(r,"coordinate_system","right_handed_z_up_meters");cJSON_AddStringToObject(r,"axis_storage","axes[local_axis][world_component]; proper orthonormal basis");
    cJSON_AddStringToObject(r,"coordinate_scope","sorted nodal global coordinates, then sorted member A/B released local rotations; authored restraint metadata is not a constraint reduction/rank proof");
    cJSON_AddStringToObject(r,"units","ux/uy/uz:m;rx/ry/rz:rad;force:N;moment:N m;section A:m2;Iy/Iz/J:m4");
    cJSON_AddBoolToObject(r,"solve_static",false);cJSON_AddBoolToObject(r,"spatial_operators",false);cJSON_AddBoolToObject(r,"physical_time_advance",false);cJSON_AddBoolToObject(r,"ss8_qualified",false);cJSON_AddNumberToObject(r,"revision",(double)a->session.revision);
    char hash[24];snprintf(hash,sizeof(hash),"%016llx",(unsigned long long)fingerprint);cJSON_AddStringToObject(r,"input_fingerprint_fnv1a64",hash);
    cJSON_AddNumberToObject(r,"coordinate_count",(double)v->coordinate_count);cJSON_AddNumberToObject(r,"released_coordinates",(double)v->released_coordinates);cJSON_AddNumberToObject(r,"authored_restraints",(double)v->authored_restraints);cJSON_AddNumberToObject(r,"core_compile_scratch_estimate_bytes",(double)v->scratch_estimate_bytes);
    cJSON *counts=cJSON_AddObjectToObject(r,"counts");const char *names[]={"nodes","materials","sections","members","panels","supports"};size_t sizes[]={m->node_count,m->material_count,m->section_count,m->member_count,m->panel_count,m->support_count};for(unsigned i=0;i<6;i++)cJSON_AddNumberToObject(counts,names[i],(double)sizes[i]);
    cJSON_AddItemToObject(r,"bounds_m",vector(v->bounds_m,6));cJSON_AddItemToObject(r,"gravity_m_s2",vector(m->gravity_m_s2,3));cJSON_AddItemToObject(r,"member_bases",bases(v->members,v->member_count));cJSON_AddItemToObject(r,"panel_bases",bases(v->panels,v->panel_count));
    cJSON *nodes=cJSON_AddArrayToObject(r,"nodes");for(size_t i=0;i<v->node_count;i++){cJSON *p=cJSON_CreateObject();cJSON_AddStringToObject(p,"id",v->nodes[i].id);cJSON_AddItemToObject(p,"xyz_m",vector(v->nodes[i].xyz_m,3));cJSON_AddItemToArray(nodes,p);}
    cJSON *order=cJSON_AddArrayToObject(r,"order");for(size_t i=0;i<v->coordinate_count;i++){const CoreStructuralSpatialCoordinate *q=&v->order[i];cJSON *p=cJSON_CreateObject();cJSON_AddStringToObject(p,"id",q->id);cJSON_AddNumberToObject(p,"index",(double)i);cJSON_AddStringToObject(p,"kind",q->kind?"member_release":"node");cJSON_AddStringToObject(p,"basis",q->kind?"member_local":"global");cJSON_AddNumberToObject(p,"component",q->component);cJSON_AddStringToObject(p,"name",core_structural_spatial_component_name(q->component));cJSON_AddStringToObject(p,"unit",q->component<3?"m":"rad");cJSON_AddNumberToObject(p,"member_end",q->member_end);cJSON_AddBoolToObject(p,"authored_restraint",q->authored_restraint);cJSON_AddItemToArray(order,p);}
    *out=r;
done:if(status==CORE_STRUCTURAL_ALLOCATION_FAILED){memset(d,0,sizeof(*d));d->status=status;snprintf(d->message,sizeof(d->message),"Spatial inspection allocation failed");}core_free(v);core_free(m);return status;
}
