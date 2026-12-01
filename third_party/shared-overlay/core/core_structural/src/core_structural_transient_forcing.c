#include "core_structural_transient_internal.h"
#include <math.h>
CoreStructuralStatus st_applied_force(const CoreStructuralTransient *o,double time,double load,double *out,CoreStructuralDiagnostic *d){
 const CoreStructuralDynamicView *w=core_structural_dynamic_view(o->system);size_t f=w->coordinates;double extra[CORE_STRUCTURAL_TRANSIENT_FULL]={0};
 if(o->forcing){CoreStructuralStatus s=o->forcing(o->forcing_context,time,extra,f,d);if(s!=CORE_STRUCTURAL_OK)return s;}
 for(size_t i=0;i<f;i++){out[i]=load*o->full_f[i]+extra[i];if(!isfinite(extra[i])||!isfinite(out[i]))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Nonfinite prescribed force");}return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_transient_create_forced(const CoreStructuralModel *model,const CoreStructuralFrameInertia *mass,const CoreStructuralTransientSettings *settings,CoreStructuralInitialKind kind,double time,double load,const double *u,const double *v,size_t count,CoreStructuralTransientForce force,const void *context,CoreStructuralTransient **out,CoreStructuralDiagnostic *d){
 if(!out||!force)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Forced transient requires owner and deterministic force callback");
 CoreStructuralTransient *o=NULL;CoreStructuralStatus status=core_structural_transient_create(model,mass,settings,CORE_STRUCTURAL_INITIAL_ZERO,time,load,NULL,NULL,0,&o,d);if(status!=CORE_STRUCTURAL_OK)return status;
 o->forcing=force;o->forcing_context=context;double reduced[CORE_STRUCTURAL_TRANSIENT_FREE];status=st_motion_force(o,time,load,reduced,d);
 if(status==CORE_STRUCTURAL_OK){const double *saved=o->system->view.force;o->system->view.force=reduced;status=core_structural_dynamic_initialize(o->system,kind,time,1,u,v,count,settings->alpha_m,settings->beta_k,&o->accepted.physical,d);o->system->view.force=saved;}
 if(status==CORE_STRUCTURAL_OK){o->initial_energy=o->full_initial_energy=o->accepted.physical.strain_energy_j+o->accepted.physical.kinetic_energy_j;o->accepted.full_strain_energy_j=o->accepted.physical.strain_energy_j;o->accepted.full_kinetic_energy_j=o->accepted.physical.kinetic_energy_j;CoreStructuralTransientForces check;status=core_structural_transient_forces(o,&check,d);}
 if(status==CORE_STRUCTURAL_OK){core_structural_transient_destroy(*out);*out=o;o=NULL;}core_structural_transient_destroy(o);return status;
}
