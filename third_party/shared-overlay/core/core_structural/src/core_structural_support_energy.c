#include "core_structural_transient_internal.h"
#include <math.h>
CoreStructuralStatus st_motion_finish(const CoreStructuralTransient *o,CoreStructuralTransientState *next,CoreStructuralDiagnostic *d){
    if(!o->motion_count&&core_structural_dynamic_view(o->system)->spatial){CoreStructuralTransientForces full;CoreStructuralStatus s=st_forces(o,next,&full,d);if(s!=CORE_STRUCTURAL_OK)return s;next->full_strain_energy_j=next->full_kinetic_energy_j=0;for(size_t i=0;i<full.count;i++){next->full_strain_energy_j+=.5*full.u[i]*full.elastic[i];for(size_t j=0;j<full.count;j++)next->full_kinetic_energy_j+=.5*full.v[i]*o->full_m[i*full.count+j]*full.v[j];}next->applied_work_j=next->external_work_j;next->full_dissipated_work_j=next->dissipated_work_j;next->full_energy_balance_j=next->full_strain_energy_j+next->full_kinetic_energy_j-o->full_initial_energy+next->full_dissipated_work_j-next->applied_work_j;double scale=fabs(next->full_strain_energy_j)+fabs(next->full_kinetic_energy_j)+fabs(o->full_initial_energy)+fabs(next->applied_work_j)+fabs(next->full_dissipated_work_j);if(next->tick&&(!isfinite(scale)||fabs(next->full_energy_balance_j)>1e-12+1e-8*scale))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Spatial full energy balance failed");return CORE_STRUCTURAL_OK;}
    if(!o->motion_count){next->full_strain_energy_j=next->physical.strain_energy_j;next->full_kinetic_energy_j=next->physical.kinetic_energy_j;next->applied_work_j=next->external_work_j;next->full_dissipated_work_j=next->dissipated_work_j;next->full_energy_balance_j=next->energy_balance_j;return CORE_STRUCTURAL_OK;}
    CoreStructuralTransientForces current,old;CoreStructuralStatus s=st_forces(o,next,&current,d);if(s!=CORE_STRUCTURAL_OK)return s;s=st_forces(o,&o->accepted,&old,d);if(s!=CORE_STRUCTURAL_OK)return s;
    size_t f=current.count;double u0[CORE_STRUCTURAL_TRANSIENT_FULL]={0},v0[CORE_STRUCTURAL_TRANSIENT_FULL]={0},a0[CORE_STRUCTURAL_TRANSIENT_FULL]={0},u1[CORE_STRUCTURAL_TRANSIENT_FULL]={0},v1[CORE_STRUCTURAL_TRANSIENT_FULL]={0},a1[CORE_STRUCTURAL_TRANSIENT_FULL]={0};
    s=st_motion_values(o,o->accepted.physical.time,u0,v0,a0,d);if(s!=CORE_STRUCTURAL_OK)return s;s=st_motion_values(o,next->physical.time,u1,v1,a1,d);if(s!=CORE_STRUCTURAL_OK)return s;
    next->full_strain_energy_j=next->full_kinetic_energy_j=0;double dt=o->settings.dt_s;
    for(size_t i=0;i<f;i++){
        next->full_strain_energy_j+=.5*current.u[i]*current.elastic[i];next->full_kinetic_energy_j+=.5*current.v[i]*o->full_m[i*f+i]*current.v[i];
        for(size_t j=0;j<f;j++)if(i!=j)next->full_kinetic_energy_j+=.5*current.v[i]*o->full_m[i*f+j]*current.v[j];
        if(!next->tick)continue;
        next->applied_work_j+=.5*(current.applied[i]+old.applied[i])*(current.u[i]-old.u[i]);next->support_work_j+=.5*(current.constraint[i]+old.constraint[i])*(u1[i]-u0[i]);
        for(size_t j=0;j<f;j++){
            double vm=.5*(current.v[i]+old.v[i]),am=.5*(current.a[i]+old.a[i]),vj=.5*(current.v[j]+old.v[j]);double c=o->settings.alpha_m*o->full_m[i*f+j]+o->settings.beta_k*o->full_k[i*f+j];
            double du=u1[j]-u0[j]-.5*dt*(v1[j]+v0[j]),dv=v1[j]-v0[j]-.5*dt*(a1[j]+a0[j]);
            next->full_dissipated_work_j+=dt*vm*c*vj;next->support_quadrature_defect_j+=vm*o->full_m[i*f+j]*dv-am*o->full_m[i*f+j]*du-vm*c*du;
        }
    }
    double energy=next->full_strain_energy_j+next->full_kinetic_energy_j;next->full_energy_balance_j=energy-o->full_initial_energy+next->full_dissipated_work_j-next->applied_work_j-next->support_work_j;
    double corrected=next->full_energy_balance_j-next->support_quadrature_defect_j,scale=fabs(energy)+fabs(o->full_initial_energy)+fabs(next->full_dissipated_work_j)+fabs(next->applied_work_j)+fabs(next->support_work_j)+fabs(next->support_quadrature_defect_j);
    if(!isfinite(scale)||!isfinite(corrected)||next->full_dissipated_work_j<0||next->full_kinetic_energy_j<0||next->full_strain_energy_j< -1e-12||(next->tick&&fabs(corrected)>1e-12+1e-8*scale))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Prescribed-support energy/work/quadrature balance failed");return CORE_STRUCTURAL_OK;
}
