#include "core_structural_spatial_frame_internal.h"
#include "core_structural_thermal_physical.h"
#include <math.h>
#include <string.h>
static const CoreStructuralMemberTemperature *entry(const CoreStructuralThermalStrainInput *t,const char *id){
    for(size_t i=0;i<t->count;i++)if(!strcmp(t->members[i].member,id))return &t->members[i];return NULL;
}
CoreStructuralStatus sf_thermal_validate(const CoreStructuralSpatialAnalysis *a,const CoreStructuralThermalStrainInput *t,CoreStructuralDiagnostic *d){
    if(a->model.profile!=CORE_STRUCTURAL_SPATIAL_FRAME_3D)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Thermal strain admits frame_3d only");
    if(!t->count||t->count>128||t->count!=a->model.member_count)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Explicit temperature required for every member");
    for(size_t i=0;i<t->count;i++){
        const CoreStructuralMemberTemperature *p=&t->members[i];
        if(!memchr(p->member,0,sizeof(p->member))||!p->member[0])return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid thermal member identity");
        if(cs_find(a->model.members,a->model.member_count,sizeof(a->model.members[0]),p->member)<0)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Unknown thermal member");
        for(size_t j=0;j<i;j++)if(!strcmp(t->members[j].member,p->member))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,p->member,"Duplicate thermal member");
        double strain=sf_th_eigenstrain(p->temperature_k,p->stress_free_temperature_k,p->expansion_per_k);
        if(!isfinite(p->temperature_k)||!isfinite(p->stress_free_temperature_k)||p->temperature_k<0||p->stress_free_temperature_k<0||!isfinite(p->expansion_per_k)||!isfinite(strain)||fabs(strain)>.01)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,p->member,"Invalid absolute temperature/coefficient or thermal strain exceeds .01");
    }return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus sf_thermal_element(SfWork *w,SfElement *e,const CoreStructuralSpatialMember *member,const CoreStructuralSpatialMaterial *mat,const CoreStructuralSpatialSection *sec,CoreStructuralDiagnostic *d){
    const CoreStructuralMemberTemperature *p=entry(w->thermal,member->id);double strain=sf_th_eigenstrain(p->temperature_k,p->stress_free_temperature_k,p->expansion_per_k);double force=sf_th_force(mat->youngs_modulus_pa,sec->area_m2,strain);
    if(!isfinite(force))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,member->id,"Thermal equivalent force overflow");
    for(unsigned end=0;end<2;end++){unsigned c=6*end;double f=end?force:-force;e->element.equivalent_load[c]+=f;
        for(unsigned j=0;j<e->map[c].count;j++)w->thermal_f[e->map[c].index[j]]+=e->map[c].value[j]*f;
    }return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus sf_thermal_recover(const CoreStructuralSpatialAnalysis *a,SfWork *w,CoreStructuralSpatialStaticResult *r,CoreStructuralDiagnostic *d){
    r->prescribed_thermal=true;r->strain_energy_j=0;
    for(size_t i=0;i<r->member_count;i++){
        CoreStructuralSpatialMemberResult *m=&r->members[i];const CoreStructuralMemberTemperature *t=entry(w->thermal,m->id);
        m->temperature_k=t->temperature_k;m->stress_free_temperature_k=t->stress_free_temperature_k;m->expansion_per_k=t->expansion_per_k;m->thermal_strain=sf_th_eigenstrain(t->temperature_k,t->stress_free_temperature_k,t->expansion_per_k);
        m->mean_total_axial_strain=sf_th_total(m->local_displacement[6],m->local_displacement[0],m->length_m);m->mean_elastic_axial_strain=sf_th_elastic(m->mean_total_axial_strain,m->thermal_strain);
        if(!isfinite(m->mean_total_axial_strain)||!isfinite(m->mean_elastic_axial_strain))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,m->id,"Thermal axial strain recovery overflow");
        /* Remove rigid translations/rotations before the quadratic. Complete
         * each bending square using the already assembled EB coefficients;
         * never subtract two large total/thermal energies or clamp negatives. */
        const double *u=m->local_displacement;double L=m->length_m;
        double axial=sf_th_axial(u[6],u[0],m->thermal_strain,L),twist=u[9]-u[3];
        double dy=(u[7]-u[1])-L*u[5],dz=(u[8]-u[2])+L*u[4];
        double rz=u[11]-u[5],ry=u[10]-u[4];
        const double (*k)[12]=w->elements[i].element.stiffness;
        double by=dy-.5*L*rz,bz=dz+.5*L*ry;
        r->strain_energy_j=sf_th_elastic_sum(cs_frame_elastic_restore_assumed_linear(r->strain_energy_j),cs_frame_elastic_restore_assumed_linear(sf_th_translation_energy(k[6][6],axial)+sf_th_rotation_energy(k[9][9],twist)));
        r->strain_energy_j=sf_th_elastic_sum(cs_frame_elastic_restore_assumed_linear(r->strain_energy_j),cs_frame_elastic_restore_assumed_linear(sf_th_bending_energy(k[7][7],by,L,rz)+sf_th_bending_energy(k[8][8],bz,L,ry)));
    }
    for(size_t i=0;i<a->model.connection_count;i++)if(a->model.connections[i].kind)for(unsigned c=0;c<6;c++)if(a->model.connections[i].dof_mask&(1u<<c)){
        double slip=r->connections[i].relative_displacement[c];r->strain_energy_j+=.5*a->model.connections[i].stiffness[c]*slip*slip;
    }
    if(!isfinite(r->strain_energy_j)||r->strain_energy_j<0)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Thermal elastic energy invalid");return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_spatial_solve_thermal_static(CoreStructuralSpatialAnalysis *a,double factor,const CoreStructuralThermalStrainInput *t,CoreStructuralSpatialStaticResult *out,CoreStructuralDiagnostic *d){
    if(!t)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Explicit thermal input required");return sf_solve_prescribed(a,factor,t,out,d);
}
