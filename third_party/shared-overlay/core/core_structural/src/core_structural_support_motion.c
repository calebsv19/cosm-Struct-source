#include "core_structural_transient_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
CoreStructuralStatus st_motion_values(const CoreStructuralTransient *o,double time,double *u,double *v,double *a,CoreStructuralDiagnostic *d){
    size_t f=core_structural_dynamic_view(o->system)->coordinates;
    for(size_t k=0;k<o->motion_count;k++){CoreStructuralHistorySample h;CoreStructuralStatus s=core_structural_history_evaluate(&o->motions[k].history,time,&h,d);if(s!=CORE_STRUCTURAL_OK)return s;
        for(size_t i=0;i<f;i++){u[i]+=o->lift[k][i]*h.value;v[i]+=o->lift[k][i]*h.velocity;a[i]+=o->lift[k][i]*h.acceleration;if(!isfinite(u[i])||!isfinite(v[i])||!isfinite(a[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Support motion overflow");}}
    return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus st_motion_force(const CoreStructuralTransient *o,double time,double load,double *force,CoreStructuralDiagnostic *d){
    const CoreStructuralDynamicView *w=core_structural_dynamic_view(o->system);size_t n=w->free_coordinates,f=w->coordinates;for(size_t i=0;i<n;i++)force[i]=load*w->force[i];if(o->forcing){double full[CORE_STRUCTURAL_TRANSIENT_FULL];CoreStructuralStatus status=st_applied_force(o,time,0,full,d);if(status!=CORE_STRUCTURAL_OK)return status;for(size_t i=0;i<f;i++)for(size_t j=w->map_offsets[i];j<w->map_offsets[i+1];j++)force[w->map_columns[j]]+=w->map_values[j]*full[i];}if(!o->motion_count)return CORE_STRUCTURAL_OK;
    double u[CORE_STRUCTURAL_TRANSIENT_FULL]={0},v[CORE_STRUCTURAL_TRANSIENT_FULL]={0},a[CORE_STRUCTURAL_TRANSIENT_FULL]={0};CoreStructuralStatus s=st_motion_values(o,time,u,v,a,d);if(s!=CORE_STRUCTURAL_OK)return s;
    for(size_t i=0;i<f;i++){double effect=0;for(size_t j=0;j<f;j++)effect+=o->full_k[i*f+j]*u[j]+o->full_m[i*f+j]*a[j]+(o->settings.alpha_m*o->full_m[i*f+j]+o->settings.beta_k*o->full_k[i*f+j])*v[j];for(size_t j=w->map_offsets[i];j<w->map_offsets[i+1];j++)force[w->map_columns[j]]-=w->map_values[j]*effect;}
    for(size_t i=0;i<n;i++)if(!isfinite(force[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Support equivalent force overflow");return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_transient_create_driven(const CoreStructuralModel *model,const CoreStructuralFrameInertia *masses,const CoreStructuralTransientSettings *settings,CoreStructuralInitialKind kind,double time,double load,const double *u,const double *v,size_t n,const CoreStructuralSupportMotion *motions,size_t count,CoreStructuralTransient **out,CoreStructuralDiagnostic *d){
    if(!out||count>8||(count&&!motions))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid support motion count/owner");
    for(size_t i=0;i<count;i++){
        if(!memchr(motions[i].support_id,0,48)||!motions[i].support_id[0]||motions[i].component>2||motions[i].history.interpolation!=CORE_STRUCTURAL_HISTORY_SMOOTH)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Support histories require finite C2 displacement and explicit support/component");
        for(size_t j=0;j<i;j++)if(!strcmp(motions[i].support_id,motions[j].support_id)&&motions[i].component==motions[j].component)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Duplicate support motion channel");
        CoreStructuralHistorySample h;CoreStructuralStatus s=core_structural_history_evaluate(&motions[i].history,time,&h,d);if(s!=CORE_STRUCTURAL_OK)return s;
        if(kind==CORE_STRUCTURAL_INITIAL_PRELOAD&&(h.velocity!=0||h.acceleration!=0))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Static preload requires initially stationary supports");
    }
    CoreStructuralTransient *o=NULL;CoreStructuralStatus s=core_structural_transient_create(model,masses,settings,CORE_STRUCTURAL_INITIAL_ZERO,time,load,NULL,NULL,0,&o,d);if(s!=CORE_STRUCTURAL_OK)return s;
    o->motion_count=count;if(count)memcpy(o->motions,motions,count*sizeof(*motions));s=st_motion_patterns(o,d);if(s!=CORE_STRUCTURAL_OK)goto done;
    double force[CORE_STRUCTURAL_TRANSIENT_FREE];s=st_motion_force(o,time,load,force,d);if(s!=CORE_STRUCTURAL_OK)goto done;const double *saved=o->system->view.force;o->system->view.force=force;
    s=core_structural_dynamic_initialize(o->system,kind,time,1,u,v,n,settings->alpha_m,settings->beta_k,&o->accepted.physical,d);o->system->view.force=saved;if(s!=CORE_STRUCTURAL_OK)goto done;
    o->initial_energy=o->accepted.physical.strain_energy_j+o->accepted.physical.kinetic_energy_j;
    CoreStructuralTransientState initial=o->accepted;s=st_motion_finish(o,&initial,d);if(s!=CORE_STRUCTURAL_OK)goto done;
    initial.applied_work_j=initial.support_work_j=initial.full_dissipated_work_j=initial.support_quadrature_defect_j=initial.full_energy_balance_j=0;o->accepted=initial;o->full_initial_energy=initial.full_strain_energy_j+initial.full_kinetic_energy_j;
    core_structural_transient_destroy(*out);*out=o;o=NULL;
done:core_structural_transient_destroy(o);return s;
}
