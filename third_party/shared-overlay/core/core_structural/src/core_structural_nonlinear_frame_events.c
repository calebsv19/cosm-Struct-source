#include "core_structural_nonlinear_frame_internal.h"
#include <float.h>
#include <math.h>
#include <string.h>
/* Event-aware DP5: probe the numerical flow from the retained start, bracket an
 * observed branch change, reintegrate to its right endpoint, then restart from
 * that accepted position/velocity. No state projection, kick, or force reset.
 * Brackets concern the computed flow, not a continuous-event completeness proof. */
static CoreStructuralStatus charge(CoreStructuralNonlinearFrame *o,size_t *budget,size_t count,CoreStructuralDiagnostic *d){
 if(count>sn_accuracy(o).maximum_trials-*budget)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Event integration trial budget reached; macro step retained");
 *budget+=count;o->accuracy_report.trials+=count;return CORE_STRUCTURAL_OK;
}
static bool changed(CoreStructuralNonlinearFrame *o,const unsigned char *initial){
 unsigned char state[CORE_STRUCTURAL_LOADED_MEMBERS]={0};sn_brace_states(o,o->accepted.u,state);
 for(size_t e=0;e<o->work.model->member_count;e++)if(state[e]!=initial[e])return true;return false;
}
static CoreStructuralStatus flow(CoreStructuralNonlinearFrame *o,const CoreStructuralNonlinearState *start,double dt,double target,size_t *budget,CoreStructuralDiagnostic *d){
 CoreStructuralStatus status=charge(o,budget,2,d);if(status!=CORE_STRUCTURAL_OK)return status;
 o->accepted=*start;status=sn_rk5_once(o,dt/2,(start->load_factor+target)/2,d);
 if(status==CORE_STRUCTURAL_OK)status=sn_rk5_once(o,dt/2,target,d);return status;
}
static double ratio(CoreStructuralNonlinearFrame *o,const CoreStructuralNonlinearState *full,double dt){
 double worst=0,scale=sn_accuracy(o).time_tolerance_scale;
 for(size_t i=0;i<full->coordinates;i++){
  bool rot=o->work.view->order[o->work.view->free_full_indices[i]].component==2;
  double tolerance=((rot?1e-9:1e-8)+1e-6*fmax(fabs(o->accepted.u[i]),fabs(full->u[i])))*scale;
  double vt=((rot?1e-8:1e-7)+1e-6*fmax(fabs(o->accepted.v[i]),fabs(full->v[i])))*scale;
  worst=fmax(worst,fabs(o->accepted.u[i]-full->u[i])/tolerance);
  worst=fmax(worst,dt*fabs(o->accepted.v[i]-full->v[i])/tolerance);
  worst=fmax(worst,fabs(o->accepted.v[i]-full->v[i])/vt);
 }return worst;
}
static bool work_ok(const CoreStructuralNonlinearState *start,const CoreStructuralNonlinearState *end){
 double motion=fabs(end->strain_energy_j-start->strain_energy_j)+end->kinetic_energy_j+start->kinetic_energy_j;
 return fabs(end->energy_defect_j-start->energy_defect_j)<=1e-8*fmax(1.,motion);
}
/* Independently recomputed prefixes, not interpolation of internal RK stages.
 * Ordered probes include all distinct DP stage times plus a midpoint. Even
 * crossings between every probe can remain unobserved; stage evidence with no
 * verified bracket must refine, never silently become an accepted event. */
static CoreStructuralStatus locate(CoreStructuralNonlinearFrame *o,const CoreStructuralNonlinearState *start,double dt,double target,size_t *budget,double *left,double *right,bool *found,CoreStructuralDiagnostic *d){
 static const double probe[]={.2,.3,.5,.8,8./9,1};unsigned char initial[CORE_STRUCTURAL_LOADED_MEMBERS]={0};
 sn_brace_states(o,start->u,initial);*left=0;*right=dt;*found=false;
 for(size_t j=0;j<sizeof(probe)/sizeof(probe[0]);j++){
  double t=dt*probe[j],f=start->load_factor+probe[j]*(target-start->load_factor);
  CoreStructuralStatus status=flow(o,start,t,f,budget,d);o->accuracy_report.root_probes++;
  if(status!=CORE_STRUCTURAL_OK)return status;
  if(changed(o,initial)){*right=t;*found=true;break;}*left=t;
 }
 if(!*found)return CORE_STRUCTURAL_OK;
 double limit=fmax(ldexp(o->loaded->motion->settings.dt_s,-(int)sn_accuracy(o).maximum_bisections),64*DBL_EPSILON*fmax(1.,fabs(start->time_s)));
 for(unsigned j=0;*right-*left>limit&&j<64;j++){
  double t=(*left+*right)/2;if(t==*left||t==*right)break;
  double f=start->load_factor+(t/dt)*(target-start->load_factor);
  CoreStructuralStatus status=flow(o,start,t,f,budget,d);o->accuracy_report.root_probes++;
  if(status!=CORE_STRUCTURAL_OK)return status;
  if(changed(o,initial))*right=t;else *left=t;
 }
 if(*right-*left>limit)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Event root bracket precision exhausted; macro step retained");
 return CORE_STRUCTURAL_OK;
}
static CoreStructuralStatus advance(CoreStructuralNonlinearFrame *o,double dt,double target,unsigned depth,size_t *budget,CoreStructuralDiagnostic *d){
 CoreStructuralNonlinearAccuracy a=sn_accuracy(o);CoreStructuralNonlinearState start=o->accepted;
 CoreStructuralStatus status=CORE_STRUCTURAL_OK;bool need_split=a.maximum_substep_s&&dt>a.maximum_substep_s;
 if(need_split)o->accuracy_report.ceiling_refinements++;
 if(!need_split){
  status=charge(o,budget,1,d);if(status!=CORE_STRUCTURAL_OK)return status;
  o->trial_stage_crossing=false;status=sn_rk5_once(o,dt,target,d);bool stages=o->trial_stage_crossing;
  if(status==CORE_STRUCTURAL_OK){
   CoreStructuralNonlinearState full=o->accepted;o->trial_stage_crossing=false;
   status=flow(o,&start,dt,target,budget,d);stages=stages||o->trial_stage_crossing;
   if(status==CORE_STRUCTURAL_OK){
    double time_ratio=ratio(o,&full,dt);bool work=work_ok(&start,&full)&&work_ok(&start,&o->accepted);
    bool crossed=o->accepted.brace_switches!=start.brace_switches||stages;
    if(time_ratio>1.)o->accuracy_report.time_refinements++;
    if(!work)o->accuracy_report.work_refinements++;
    if(time_ratio<=1.&&work&&!crossed){sn_accuracy_accepted(o,dt/2,time_ratio);return CORE_STRUCTURAL_OK;}
    if(time_ratio<=1.&&work&&crossed){
     double left,right;bool found;status=locate(o,&start,dt,target,budget,&left,&right,&found,d);
     if(status==CORE_STRUCTURAL_OK&&found){
      double f=start.load_factor+(right/dt)*(target-start.load_factor);
      o->accepted=start;status=charge(o,budget,1,d);
      if(status==CORE_STRUCTURAL_OK)status=sn_rk5_once(o,right,f,d);
      CoreStructuralNonlinearState root_full=o->accepted;
      if(status==CORE_STRUCTURAL_OK)status=flow(o,&start,right,f,budget,d);
      if(status==CORE_STRUCTURAL_OK){
       double root_ratio=ratio(o,&root_full,right);
       unsigned char initial[CORE_STRUCTURAL_LOADED_MEMBERS]={0};sn_brace_states(o,start.u,initial);
       if(root_ratio<=1.&&work_ok(&start,&root_full)&&work_ok(&start,&o->accepted)&&changed(o,initial)){
        CoreStructuralNonlinearAccuracyReport *r=&o->accuracy_report;r->root_localizations++;
        r->maximum_root_width_s=fmax(r->maximum_root_width_s,right-left);r->last_root_lower_s=start.time_s+left;r->last_root_upper_s=start.time_s+right;
        sn_accuracy_accepted(o,right/2,root_ratio);
        if(right==dt)return CORE_STRUCTURAL_OK;
        if(depth==a.maximum_bisections){status=cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Event restart depth exhausted; macro step retained");}
        else status=advance(o,dt-right,target,depth+1,budget,d);
        if(status!=CORE_STRUCTURAL_OK)o->accepted=start;return status;
       }
      }
     }
     o->accuracy_report.switch_refinements++;if(stages)o->accuracy_report.stage_switch_refinements++;
    }
   }
  }
  need_split=true;
 }
 o->accepted=start;
 if(status==CORE_STRUCTURAL_CAPACITY)return status;
 if(depth==a.maximum_bisections)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Event time/work/switch resolution exhausted; macro step retained");
 status=advance(o,dt/2,(start.load_factor+target)/2,depth+1,budget,d);
 if(status==CORE_STRUCTURAL_OK)status=advance(o,dt/2,target,depth+1,budget,d);
 if(status!=CORE_STRUCTURAL_OK)o->accepted=start;return status;
}
CoreStructuralStatus sn_event_step(CoreStructuralNonlinearFrame *o,double dt,double target,size_t *budget,CoreStructuralDiagnostic *d){return advance(o,dt,target,0,budget,d);}
