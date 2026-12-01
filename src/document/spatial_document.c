#include "spatial_document.h"
#include "document_internal.h"
#include "core_base.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static bool fail(CoreStructuralDiagnostic *d,CoreStructuralStatus s,const char *message) {
    if(d){memset(d,0,sizeof(*d));d->status=s;snprintf(d->message,sizeof(d->message),"%s",message);}return false;
}
static bool mask(const cJSON *o,const char *key,unsigned maximum,bool required,unsigned *out) {
    if(!cJSON_GetObjectItemCaseSensitive(o,key))return !required;
    double value;if(!ss_json_number(o,key,&value)||value<0||value>maximum||floor(value)!=value)return false;*out=(unsigned)value;return true;
}
static bool optional_number(const cJSON *o,const char *key,double *out){return !cJSON_GetObjectItemCaseSensitive(o,key)||ss_json_number(o,key,out);}
static bool records(const cJSON *r,CoreStructuralSpatialModel *m) {
    const cJSON *v;
    cJSON_ArrayForEach(v,cJSON_GetObjectItemCaseSensitive(r,"nodes")) {
        const char *keys[]={"id","xyz_m"};CoreStructuralSpatialNode *n=&m->nodes[m->node_count++];
        if(!ss_json_object(v,keys,2)||!ss_json_id(v,"id",n->id)||!ss_json_vector(v,"xyz_m",n->xyz_m,3))return false;
    }
    cJSON_ArrayForEach(v,cJSON_GetObjectItemCaseSensitive(r,"materials")) {
        const char *keys[]={"id","youngs_modulus_pa","shear_modulus_pa","poisson_ratio","density_kg_m3","allowable_tension_pa","allowable_compression_pa","allowable_shear_pa","kind","ex_pa","ey_pa","gxy_pa","nu_xy","gxz_pa","gyz_pa","allowable_y_tension_pa","allowable_y_compression_pa"};CoreStructuralSpatialMaterial *a=&m->materials[m->material_count++];
        if(!ss_json_optional_object(v,keys,5,17)||!ss_json_id(v,"id",a->id)||!ss_json_number(v,keys[1],&a->youngs_modulus_pa)||!ss_json_number(v,keys[2],&a->shear_modulus_pa)||!ss_json_number(v,keys[3],&a->poisson_ratio)||!ss_json_number(v,keys[4],&a->density_kg_m3)||!optional_number(v,keys[5],&a->allowable_tension_pa)||!optional_number(v,keys[6],&a->allowable_compression_pa)||!optional_number(v,keys[7],&a->allowable_shear_pa)||!optional_number(v,keys[9],&a->ex_pa)||!optional_number(v,keys[10],&a->ey_pa)||!optional_number(v,keys[11],&a->gxy_pa)||!optional_number(v,keys[12],&a->nu_xy)||!optional_number(v,keys[13],&a->gxz_pa)||!optional_number(v,keys[14],&a->gyz_pa)||!optional_number(v,keys[15],&a->allowable_y_tension_pa)||!optional_number(v,keys[16],&a->allowable_y_compression_pa))return false;
        unsigned kind=0;if(!mask(v,keys[8],1,false,&kind))return false;a->kind=(CoreStructuralMaterialKind)kind;
    }
    cJSON_ArrayForEach(v,cJSON_GetObjectItemCaseSensitive(r,"sections")) {
        const char *keys[]={"id","area_m2","iy_m4","iz_m4","torsion_j_m4","extreme_y_m","extreme_z_m","shear_area_y_m2","shear_area_z_m2","torsion_modulus_m3"};CoreStructuralSpatialSection *s=&m->sections[m->section_count++];
        if(!ss_json_optional_object(v,keys,5,10)||!ss_json_id(v,"id",s->id)||!ss_json_number(v,keys[1],&s->area_m2)||!ss_json_number(v,keys[2],&s->iy_m4)||!ss_json_number(v,keys[3],&s->iz_m4)||!ss_json_number(v,keys[4],&s->torsion_j_m4)||!optional_number(v,keys[5],&s->extreme_y_m)||!optional_number(v,keys[6],&s->extreme_z_m)||!optional_number(v,keys[7],&s->shear_area_y_m2)||!optional_number(v,keys[8],&s->shear_area_z_m2)||!optional_number(v,keys[9],&s->torsion_modulus_m3))return false;
    }
    cJSON_ArrayForEach(v,cJSON_GetObjectItemCaseSensitive(r,"members")) {
        const char *keys[]={"id","node_a","node_b","material","section","local_y_hint","release_a","release_b","deflection_limit_m"};CoreStructuralSpatialMember *s=&m->members[m->member_count++];
        if(!ss_json_optional_object(v,keys,6,9)||!ss_json_id(v,keys[0],s->id)||!ss_json_id(v,keys[1],s->node_a)||!ss_json_id(v,keys[2],s->node_b)||!ss_json_id(v,keys[3],s->material)||!ss_json_id(v,keys[4],s->section)||!ss_json_vector(v,keys[5],s->local_y_hint,3)||!mask(v,keys[6],7,false,&s->release_a)||!mask(v,keys[7],7,false,&s->release_b)||!optional_number(v,keys[8],&s->deflection_limit_m))return false;
    }
    cJSON_ArrayForEach(v,cJSON_GetObjectItemCaseSensitive(r,"panels")) {
        const char *keys[]={"id","nodes","material","thickness_m","material_angle_rad","deflection_limit_m"};CoreStructuralSpatialPanel *p=&m->panels[m->panel_count++];
        if(!ss_json_optional_object(v,keys,4,6)||!ss_json_id(v,keys[0],p->id)||!ss_json_id(v,keys[2],p->material)||!ss_json_number(v,keys[3],&p->thickness_m)||!optional_number(v,keys[4],&p->material_angle_rad)||!optional_number(v,keys[5],&p->deflection_limit_m))return false;
        const cJSON *nodes=cJSON_GetObjectItemCaseSensitive(v,"nodes");if(!cJSON_IsArray(nodes)||cJSON_GetArraySize(nodes)!=4)return false;
        for(unsigned j=0;j<4;j++){const cJSON *n=cJSON_GetArrayItem(nodes,(int)j);if(!cJSON_IsString(n)||!n->valuestring[0]||strlen(n->valuestring)>=48)return false;snprintf(p->nodes[j],48,"%s",n->valuestring);}
    }
    cJSON_ArrayForEach(v,cJSON_GetObjectItemCaseSensitive(r,"supports")) {
        const char *keys[]={"id","node","dof_mask"};CoreStructuralSpatialSupport *s=&m->supports[m->support_count++];
        if(!ss_json_object(v,keys,3)||!ss_json_id(v,keys[0],s->id)||!ss_json_id(v,keys[1],s->node)||!mask(v,keys[2],63,true,&s->dof_mask))return false;
    }
    cJSON_ArrayForEach(v,cJSON_GetObjectItemCaseSensitive(r,"loads")) {
        const char *keys[]={"id","target","kind","local","values","edge"};CoreStructuralSpatialLoad *s=&m->loads[m->load_count++];unsigned local=0;
        if(!ss_json_optional_object(v,keys,5,6)||!ss_json_id(v,keys[0],s->id)||!ss_json_id(v,keys[1],s->target)||!mask(v,keys[2],3,true,&s->kind)||!mask(v,keys[3],1,true,&local)||!ss_json_vector(v,keys[4],s->values,6)||!mask(v,keys[5],3,false,&s->edge))return false;s->local=local!=0;
    }
    cJSON_ArrayForEach(v,cJSON_GetObjectItemCaseSensitive(r,"connections")) {
        const char *keys[]={"id","node_a","node_b","kind","dof_mask","axis_x","local_y_hint","offset_a_m","offset_b_m","stiffness","force_limits"};CoreStructuralSpatialConnection *s=&m->connections[m->connection_count++];
        if(!ss_json_optional_object(v,keys,10,11)||!ss_json_id(v,keys[0],s->id)||!ss_json_id(v,keys[1],s->node_a)||!ss_json_id(v,keys[2],s->node_b)||!mask(v,keys[3],1,true,&s->kind)||!mask(v,keys[4],63,true,&s->dof_mask)||!ss_json_vector(v,keys[5],s->axis_x,3)||!ss_json_vector(v,keys[6],s->local_y_hint,3)||!ss_json_vector(v,keys[7],s->offset_a_m,3)||!ss_json_vector(v,keys[8],s->offset_b_m,3)||!ss_json_vector(v,keys[9],s->stiffness,6)||(cJSON_GetObjectItemCaseSensitive(v,keys[10])&&!ss_json_vector(v,keys[10],s->force_limits,6)))return false;
    }
    return true;
}
bool ss_spatial_document_read(const char *path,CoreStructuralSpatialModel *out,uint64_t *hash,CoreStructuralDiagnostic *d) {
    if(!path||!out)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Missing spatial document path/output");
    FILE *f=fopen(path,"rb");if(!f)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Cannot open spatial input");
    unsigned char *bytes=core_alloc(STRUCTURAL_SIM_INPUT_LIMIT+2);if(!bytes){fclose(f);return fail(d,CORE_STRUCTURAL_ALLOCATION_FAILED,"Spatial input allocation failed");}
    size_t n=fread(bytes,1,STRUCTURAL_SIM_INPUT_LIMIT+1,f);bool error=ferror(f)!=0;fclose(f);
    if(error||!n||n>STRUCTURAL_SIM_INPUT_LIMIT||!ss_json_lexical(bytes,n)){core_free(bytes);return fail(d,n>STRUCTURAL_SIM_INPUT_LIMIT?CORE_STRUCTURAL_CAPACITY:CORE_STRUCTURAL_INVALID_MODEL,"Spatial input exceeds bound or is not strict UTF-8 JSON");}
    bytes[n]=0;uint64_t fingerprint=core_hash64_fnv1a(bytes,n);cJSON *r=cJSON_ParseWithLengthOpts((const char *)bytes,n+1,NULL,1);core_free(bytes);
    CoreStructuralSpatialModel *m=core_calloc(1,sizeof(*m));if(!m){cJSON_Delete(r);return fail(d,CORE_STRUCTURAL_ALLOCATION_FAILED,"Spatial descriptor allocation failed");}
    const char *keys[]={"schema","profile","coordinate_system","length_unit","gravity_m_s2","nodes","materials","sections","members","panels","supports","loads","connections","shell_drilling_factor"};
    char schema[48],profile[48],basis[48],unit[48];bool ok=ss_json_optional_object(r,keys,11,14)&&ss_json_id(r,keys[0],schema)&&!strcmp(schema,"structural_sim_spatial_model_v1")&&ss_json_id(r,keys[1],profile)&&ss_json_id(r,keys[2],basis)&&!strcmp(basis,"right_handed_z_up_meters")&&ss_json_id(r,keys[3],unit)&&!strcmp(unit,"m")&&ss_json_vector(r,keys[4],m->gravity_m_s2,3);
    CoreStructuralStatus status=CORE_STRUCTURAL_INVALID_MODEL;
    if(ok){if(!strcmp(profile,"frame_3d"))m->profile=CORE_STRUCTURAL_SPATIAL_FRAME_3D;else if(!strcmp(profile,"shell_3d"))m->profile=CORE_STRUCTURAL_SPATIAL_SHELL_3D;else if(!strcmp(profile,"assembly_3d"))m->profile=CORE_STRUCTURAL_SPATIAL_ASSEMBLY_3D;else{ok=false;status=CORE_STRUCTURAL_UNSUPPORTED;}}
    const size_t limits[]={81,16,32,128,64,81};
    for(unsigned i=0;ok&&i<6;i++){const cJSON *array=cJSON_GetObjectItemCaseSensitive(r,keys[5+i]);if(!cJSON_IsArray(array))ok=false;else if((size_t)cJSON_GetArraySize(array)>limits[i]){ok=false;status=CORE_STRUCTURAL_CAPACITY;}}
    for(unsigned i=11;ok&&i<13;i++){const cJSON *array=cJSON_GetObjectItemCaseSensitive(r,keys[i]);if(array&&(!cJSON_IsArray(array)||cJSON_GetArraySize(array)>(i==11?128:64))){ok=false;status=CORE_STRUCTURAL_CAPACITY;}}
    if(ok)ok=optional_number(r,"shell_drilling_factor",&m->shell_drilling_factor);
    if(ok)ok=records(r,m);
    if(ok){status=core_structural_spatial_validate(m,d);ok=status==CORE_STRUCTURAL_OK;}
    else fail(d,status,"Spatial schema/profile/field/unit/capacity rejected");
    if(ok){*out=*m;if(hash)*hash=fingerprint;}
    core_free(m);cJSON_Delete(r);return ok;
}
