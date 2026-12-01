#include "core_structural_transient_internal.h"
#include "core_base.h"
#include <math.h>
#include <float.h>
#include <stdio.h>
#include <string.h>
/* Compensated products preserve cancellation across stiff joints/rotary terms. */
typedef struct StSum {double sum,error;} StSum;
static void add(StSum *s,double x){double t=s->sum+x;s->error+=fabs(s->sum)>=fabs(x)?(s->sum-t)+x:(x-t)+s->sum;s->sum=t;}
static void product(StSum *s,double a,double b,double scale){double p=a*b,q=p*scale;add(s,q);add(s,fma(p,scale,-q)+fma(a,b,-p)*scale);}
void core_structural_transient_destroy(CoreStructuralTransient *o){if(o){core_structural_dynamic_destroy(o->system);core_structural_frame_operators_destroy(o->frame);core_free(o->validation_context);core_free(o->storage);core_free(o->model);core_free(o);}}
const CoreStructuralDynamicView *core_structural_transient_operators(const CoreStructuralTransient *o){return o?core_structural_dynamic_view(o->system):NULL;}
const CoreStructuralTransientState *core_structural_transient_state(const CoreStructuralTransient *o){return o?&o->accepted:NULL;}
CoreStructuralStatus core_structural_transient_create(const CoreStructuralModel *model,const CoreStructuralFrameInertia *masses,const CoreStructuralTransientSettings *config,CoreStructuralInitialKind kind,double time,double load,const double *u,const double *v,size_t count,CoreStructuralTransient **out,CoreStructuralDiagnostic *d){
    if(!model||!out||!config||!isfinite(config->dt_s)||config->dt_s<=0||!config->maximum_steps||config->maximum_steps>CORE_STRUCTURAL_TRANSIENT_STEPS||!isfinite(time)||time<0||!isfinite(time+config->maximum_steps*config->dt_s)||config->maximum_steps*config->dt_s>1e6||time+config->dt_s<=time)
        return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid fixed timestep, origin or bounded step count/duration");
    CoreStructuralTransient *o=core_calloc(1,sizeof(*o));if(!o)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Transient owner allocation failed");o->settings=*config;o->origin=time;
    CoreStructuralStatus s=core_structural_dynamic_build(model,masses,&o->system,d);if(s!=CORE_STRUCTURAL_OK)goto done;
    const CoreStructuralDynamicView *w=core_structural_dynamic_view(o->system);size_t n=w->free_coordinates,f=w->coordinates;
    if(n>CORE_STRUCTURAL_TRANSIENT_FREE||f>CORE_STRUCTURAL_TRANSIENT_FULL){char text[128];snprintf(text,sizeof(text),"Transient admission exceeds%u free/%u full coordinates",CORE_STRUCTURAL_TRANSIENT_FREE,CORE_STRUCTURAL_TRANSIENT_FULL);s=cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,text);goto done;}
    size_t bytes=(3*n*n+2*f*f+f)*sizeof(double)+sizeof(*o)+sizeof(*model);
    if(bytes>128u*1024u*1024u-w->scratch_estimate_bytes){s=cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Combined transient peak exceeds128MiB");goto done;}
    o->model=core_calloc(1,sizeof(*o->model));o->storage=core_calloc(3*n*n+2*f*f+f+1,sizeof(double));
    if(!o->model||!o->storage){s=cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Transient operator allocation failed");goto done;}*o->model=*model;
    o->c=o->storage;o->factor=o->c+n*n;double *effective=o->factor+n*n;o->full_k=effective+n*n;o->full_m=o->full_k+f*f;o->full_f=o->full_m+f*f;
    s=core_structural_dynamic_rayleigh(o->system,config->alpha_m,config->beta_k,o->c,n*n,d);if(s!=CORE_STRUCTURAL_OK)goto done;
    s=core_structural_dynamic_initialize(o->system,kind,time,load,u,v,count,config->alpha_m,config->beta_k,&o->accepted.physical,d);if(s!=CORE_STRUCTURAL_OK)goto done;o->accepted.load_factor=load;o->initial_energy=o->accepted.physical.strain_energy_j+o->accepted.physical.kinetic_energy_j;
    for(size_t i=0;i<n*n;i++)effective[i]=w->mass[i]+.5*config->dt_s*o->c[i]+.25*config->dt_s*config->dt_s*w->stiffness[i];
    s=sd_factor(effective,n,o->factor,d);if(s!=CORE_STRUCTURAL_OK)goto done;
    if(model->profile==CORE_STRUCTURAL_FRAME_2D)s=core_structural_frame_operators_build(model,masses,&o->frame,d);
    if(s==CORE_STRUCTURAL_OK)s=st_full_operators(o,d);
    if(s==CORE_STRUCTURAL_OK){o->full_initial_energy=o->initial_energy;o->accepted.full_strain_energy_j=o->accepted.physical.strain_energy_j;o->accepted.full_kinetic_energy_j=o->accepted.physical.kinetic_energy_j;core_structural_transient_destroy(*out);*out=o;o=NULL;}
done:core_structural_transient_destroy(o);return s;
}
CoreStructuralStatus core_structural_transient_step_at(CoreStructuralTransient *o,uint64_t expected,double load,double authoritative_time,CoreStructuralDiagnostic *d){
    if(!o||expected!=o->accepted.tick||expected>=o->settings.maximum_steps||!isfinite(load))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Stale/exhausted transient tick or invalid load factor");
    const CoreStructuralDynamicView *w=core_structural_dynamic_view(o->system);size_t n=w->free_coordinates;double dt=o->settings.dt_s;
    CoreStructuralTransientState candidate=o->accepted;CoreStructuralInitialState *next=&candidate.physical;const CoreStructuralInitialState *old=&o->accepted.physical;
    candidate.tick=expected+1;double grid=o->origin+(double)candidate.tick*dt;
    if(!isfinite(authoritative_time)||fabs(authoritative_time-grid)>4*DBL_EPSILON*fmax(fabs(grid),DBL_MIN))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Authoritative time is off the fixed integration grid");next->time=authoritative_time;
    if(!isfinite(next->time)||next->time<=old->time)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Nonadvancing representable physical time");
    double up[CORE_STRUCTURAL_TRANSIENT_FREE],vp[CORE_STRUCTURAL_TRANSIENT_FREE],rhs[CORE_STRUCTURAL_TRANSIENT_FREE],average[CORE_STRUCTURAL_TRANSIENT_FREE],forcing[CORE_STRUCTURAL_TRANSIENT_FREE],previous_forcing[CORE_STRUCTURAL_TRANSIENT_FREE];
    CoreStructuralStatus forcing_status=st_motion_force(o,next->time,load,forcing,d);if(forcing_status!=CORE_STRUCTURAL_OK)return forcing_status;
    forcing_status=st_motion_force(o,old->time,o->accepted.load_factor,previous_forcing,d);if(forcing_status!=CORE_STRUCTURAL_OK)return forcing_status;
    for(size_t i=0;i<n;i++){up[i]=old->u[i]+dt*old->v[i]+.25*dt*dt*old->a[i];vp[i]=old->v[i]+.5*dt*old->a[i];}
    for(size_t i=0;i<n;i++){StSum sum={forcing[i],0};for(size_t j=0;j<n;j++){product(&sum,w->stiffness[i*n+j],up[j],-1);product(&sum,o->c[i*n+j],vp[j],-1);}rhs[i]=sum.sum+sum.error;}
    for(size_t i=0;i<n;i++){next->a[i]=rhs[i];for(size_t j=0;j<i;j++)next->a[i]-=o->factor[i*n+j]*next->a[j];next->a[i]/=o->factor[i*n+i];}
    for(size_t i=n;i-->0;){for(size_t j=i+1;j<n;j++)next->a[i]-=o->factor[j*n+i]*next->a[j];next->a[i]/=o->factor[i*n+i];}
    /* Residual refinement uses the unchanged effective matrix and cached factor;
     * important when plate rotary inertia and bending span many scales. */
    double dt2=dt*dt,dt2_error=fma(dt,dt,-dt2);
    for(unsigned iteration=0;iteration<3;iteration++){
        double correction[CORE_STRUCTURAL_TRANSIENT_FREE];
        for(size_t i=0;i<n;i++){StSum residual={rhs[i],0};for(size_t j=0;j<n;j++){product(&residual,w->mass[i*n+j],next->a[j],-1);product(&residual,o->c[i*n+j],next->a[j],-.5*dt);product(&residual,w->stiffness[i*n+j],next->a[j],-.25*dt2);product(&residual,w->stiffness[i*n+j],next->a[j],-.25*dt2_error);}correction[i]=residual.sum+residual.error;}
        for(size_t i=0;i<n;i++){for(size_t j=0;j<i;j++)correction[i]-=o->factor[i*n+j]*correction[j];correction[i]/=o->factor[i*n+i];}
        for(size_t i=n;i-->0;){for(size_t j=i+1;j<n;j++)correction[i]-=o->factor[j*n+i]*correction[j];correction[i]/=o->factor[i*n+i];next->a[i]+=correction[i];}
    }
    next->strain_energy_j=next->kinetic_energy_j=next->damping_power_w=0;
    for(size_t i=0;i<n;i++){
        next->u[i]=up[i]+.25*dt*dt*next->a[i];next->v[i]=vp[i]+.5*dt*next->a[i];average[i]=.5*(next->v[i]+old->v[i]);
        if(!isfinite(next->u[i])||!isfinite(next->v[i])||!isfinite(next->a[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Transient candidate overflow");
        candidate.external_work_j+=.5*(forcing[i]+previous_forcing[i])*(next->u[i]-old->u[i]);
    }
    double residual_norm=0,scale_norm=0;
    for(size_t i=0;i<n;i++){
        double residual=-forcing[i],scale=fabs(forcing[i]);
        for(size_t j=0;j<n;j++){
            double ma=w->mass[i*n+j]*next->a[j],cv=o->c[i*n+j]*next->v[j],ku=w->stiffness[i*n+j]*next->u[j];residual+=ma+cv+ku;scale+=fabs(ma)+fabs(cv)+fabs(ku);
            next->strain_energy_j+=.5*next->u[i]*w->stiffness[i*n+j]*next->u[j];next->kinetic_energy_j+=.5*next->v[i]*w->mass[i*n+j]*next->v[j];next->damping_power_w+=next->v[i]*o->c[i*n+j]*next->v[j];candidate.dissipated_work_j+=dt*average[i]*o->c[i*n+j]*average[j];
        }residual_norm=hypot(residual_norm,residual);scale_norm=hypot(scale_norm,scale);
    }
    next->relative_residual=residual_norm/fmax(scale_norm,1e-300);candidate.load_factor=load;
    double energy=next->strain_energy_j+next->kinetic_energy_j;
    candidate.energy_balance_j=energy-o->initial_energy+candidate.dissipated_work_j-candidate.external_work_j;
    double scale=fmax(fabs(energy)+fabs(o->initial_energy)+fabs(candidate.external_work_j)+fabs(candidate.dissipated_work_j),1e-30);
    if(!isfinite(next->relative_residual)||next->relative_residual>1e-10||!isfinite(energy)||!isfinite(next->damping_power_w)||!isfinite(candidate.energy_balance_j)||fabs(candidate.energy_balance_j)>1e-12+1e-8*scale||next->strain_energy_j<0||next->kinetic_energy_j<0||next->damping_power_w<0||candidate.dissipated_work_j<o->accepted.dissipated_work_j)
        return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Transient physical residual/energy acceptance failed");
    CoreStructuralTransientForces recovered;CoreStructuralStatus status=st_forces(o,&candidate,&recovered,d);if(status!=CORE_STRUCTURAL_OK)return status;
    status=st_motion_finish(o,&candidate,d);if(status!=CORE_STRUCTURAL_OK)return status;
    if(o->validate_candidate){status=o->validate_candidate(o,&candidate,d);if(status!=CORE_STRUCTURAL_OK)return status;}
    o->accepted=candidate;return CORE_STRUCTURAL_OK;
}

CoreStructuralStatus core_structural_transient_step(CoreStructuralTransient *o,uint64_t expected,double load,CoreStructuralDiagnostic *d){return core_structural_transient_step_at(o,expected,load,o?o->origin+(double)(expected+1)*o->settings.dt_s:0,d);}
