#include "core_structural_nonlinear_frame_internal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
/* Only unilateral owners use transition refinement. Each recursive trial is
 * private; callers observe one atomic macro tick. Forcing is linear between
 * authored macro endpoints. No inertia stabilization or fictitious stiffness. */
static CoreStructuralStatus trial(CoreStructuralNonlinearFrame *o,double dt,double target,CoreStructuralDiagnostic *d){
 o->trial_stage_crossing=false;
 return o->integrator==CORE_STRUCTURAL_NONLINEAR_DORMAND_PRINCE5?sn_rk5_once(o,dt,target,d):sn_step_once(o,dt,target,d);
}
static CoreStructuralStatus advance(CoreStructuralNonlinearFrame *o,double dt,double target,unsigned depth,size_t *budget,CoreStructuralDiagnostic *d){
 CoreStructuralNonlinearAccuracy accuracy=sn_accuracy(o);
 if(++*budget>accuracy.maximum_trials)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Brace transition subdivision budget reached; entire macro step retained");
 o->accuracy_report.trials++;
 CoreStructuralNonlinearState before=o->accepted;
 if(accuracy.maximum_substep_s&&dt>accuracy.maximum_substep_s){
  if(depth==accuracy.maximum_bisections)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Internal step ceiling exceeds subdivision depth; macro step retained");
  o->accuracy_report.ceiling_refinements++;
  CoreStructuralStatus ceiling=advance(o,.5*dt,.5*(before.load_factor+target),depth+1,budget,d);
  if(ceiling==CORE_STRUCTURAL_OK)ceiling=advance(o,.5*dt,target,depth+1,budget,d);
  if(ceiling!=CORE_STRUCTURAL_OK)o->accepted=before;
  return ceiling;
 }
 CoreStructuralStatus status=trial(o,dt,target,d);
 bool stage_crossing=o->trial_stage_crossing;
 bool switched=status==CORE_STRUCTURAL_OK&&(o->accepted.last_brace_switches||stage_crossing);
 /* Bounded bisections localize observed endpoint changes. Undetected even-number
  * crossings are screened separately by local work defect and time refinement. */
 bool work_error=false;double local_defect=0.,work_limit=0.;
 if(status==CORE_STRUCTURAL_OK){
  double defect=fabs(o->accepted.energy_defect_j-before.energy_defect_j);
  double motion=fabs(o->accepted.strain_energy_j-before.strain_energy_j)+o->accepted.kinetic_energy_j+before.kinetic_energy_j;
  local_defect=defect;work_limit=1e-8*fmax(1.,motion);work_error=defect>work_limit;
 }
 bool phase_error=false;double time_ratio=0.;
 if(status==CORE_STRUCTURAL_OK&&!switched&&!work_error){
  CoreStructuralNonlinearState full=o->accepted;o->accepted=before;
  *budget+=2;o->accuracy_report.trials+=2;if(*budget>accuracy.maximum_trials)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Brace temporal trial budget reached; entire macro step retained");
  status=trial(o,.5*dt,.5*(before.load_factor+target),d);stage_crossing=o->trial_stage_crossing;
  if(status==CORE_STRUCTURAL_OK){status=trial(o,.5*dt,target,d);stage_crossing=stage_crossing||o->trial_stage_crossing;}
  if(status==CORE_STRUCTURAL_OK){
   for(size_t i=0;i<before.coordinates;i++){
    bool rotation=o->work.view->order[o->work.view->free_full_indices[i]].component==2;
    double tolerance=((rotation?1e-9:1e-8)+1e-6*fmax(fabs(o->accepted.u[i]),fabs(full.u[i])))*accuracy.time_tolerance_scale;
    time_ratio=fmax(time_ratio,fabs(o->accepted.u[i]-full.u[i])/tolerance);
    time_ratio=fmax(time_ratio,dt*fabs(o->accepted.v[i]-full.v[i])/tolerance);
    /* A shrinking trial interval must not relax physical velocity accuracy.
     * Keep the legacy dt-weighted test and add a separate SI velocity norm
     * for the opt-in higher-order path. Newmark decisions remain unchanged. */
    if(o->integrator==CORE_STRUCTURAL_NONLINEAR_DORMAND_PRINCE5){
     double velocity_tolerance=((rotation?1e-8:1e-7)+1e-6*fmax(fabs(o->accepted.v[i]),fabs(full.v[i])))*accuracy.time_tolerance_scale;
     double velocity_ratio=fabs(o->accepted.v[i]-full.v[i])/velocity_tolerance;
     time_ratio=fmax(time_ratio,velocity_ratio);if(velocity_ratio>1.)phase_error=true;
    }
    if(fabs(o->accepted.u[i]-full.u[i])>tolerance||dt*fabs(o->accepted.v[i]-full.v[i])>tolerance)phase_error=true;
   }
   switched=o->accepted.brace_switches!=before.brace_switches||stage_crossing;
   if(!phase_error&&(!switched||depth==accuracy.maximum_bisections)){sn_accuracy_accepted(o,.5*dt,time_ratio);return CORE_STRUCTURAL_OK;} /* accept two half steps */
  }
  o->accepted=before;
 }
 if(depth==accuracy.maximum_bisections&&(work_error||phase_error)){
  char message[256];snprintf(message,sizeof(message),"Brace resolution exhausted: dt=%.9g s, work=%.9g/%.9g J, time ratio=%.9g; macro step retained",dt,local_defect,work_limit,time_ratio);
  o->accepted=before;return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,message);
 }
 if(depth<accuracy.maximum_bisections&&(status!=CORE_STRUCTURAL_OK||switched||work_error||phase_error)){
  if(work_error)o->accuracy_report.work_refinements++;
  if(phase_error)o->accuracy_report.time_refinements++;
  if(switched)o->accuracy_report.switch_refinements++;
  if(stage_crossing)o->accuracy_report.stage_switch_refinements++;
  o->accepted=before;
  status=advance(o,.5*dt,.5*(before.load_factor+target),depth+1,budget,d);
  if(status==CORE_STRUCTURAL_OK)status=advance(o,.5*dt,target,depth+1,budget,d);
 }else if(status==CORE_STRUCTURAL_OK){if(switched)o->accuracy_report.event_leaf_steps++;sn_accuracy_accepted(o,dt,0.);}
 if(status!=CORE_STRUCTURAL_OK)o->accepted=before;
 return status;
}
CoreStructuralStatus core_structural_nonlinear_frame_step(CoreStructuralNonlinearFrame *o,uint64_t tick,double factor,CoreStructuralDiagnostic *d){
 if(!o||!isfinite(factor))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing nonlinear owner or nonfinite factor");
 const CoreStructuralTransientSettings *settings=&o->loaded->motion->settings;
 if(tick!=o->accepted.tick)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Stale nonlinear tick");
 if(tick>=settings->maximum_steps)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Nonlinear step capacity reached");
 CoreStructuralNonlinearState before=o->accepted;bool unilateral=false;
 for(size_t e=0;e<o->work.model->member_count;e++)unilateral=unilateral||o->loaded->brace[e];
 CoreStructuralNonlinearAccuracyReport report=o->accuracy_report;
 size_t budget=0;CoreStructuralStatus status=o->integrator==CORE_STRUCTURAL_NONLINEAR_DORMAND_PRINCE5_EVENTS?sn_event_step(o,settings->dt_s,factor,&budget,d):unilateral?advance(o,settings->dt_s,factor,0,&budget,d):sn_step_once(o,settings->dt_s,factor,d);
 if(status!=CORE_STRUCTURAL_OK){o->accepted=before;o->accuracy_report=report;return status;}
 o->accepted.tick=tick+1;o->accepted.time_s=(double)(tick+1)*settings->dt_s;
 o->accepted.last_brace_switches=(size_t)(o->accepted.brace_switches-before.brace_switches);
 o->accepted.switching_steps=before.switching_steps+(o->accepted.last_brace_switches?1:0);
 o->accepted.last_substeps=(size_t)(o->accepted.substeps-before.substeps);
 if(d)memset(d,0,sizeof(*d));return CORE_STRUCTURAL_OK;
}
