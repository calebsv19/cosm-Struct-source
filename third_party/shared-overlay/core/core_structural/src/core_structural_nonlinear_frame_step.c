#include "core_structural_nonlinear_frame_internal.h"
#include <math.h>
#include <string.h>
/* Average acceleration with Newton equilibrium at the end of each step.
 * Effective inertia cannot admit a nonpositive physical tangent. */
static double residual(CoreStructuralNonlinearFrame *o,CoreStructuralNonlinearState *s,double *out){
 const CoreStructuralDynamicView *v=o->work.view;size_t n=v->free_coordinates;double *c=o->loaded->motion->c;
 memset(out,0,n*sizeof(double));
 for(size_t i=0;i<v->coordinates;i++)for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)out[v->map_columns[p]]+=v->map_values[p]*(o->work.g[i]-o->held[i]-s->load_factor*o->loaded->motion->full_f[i]);
 s->residual_n=s->residual_nm=0;double norm=0;
 for(size_t i=0;i<n;i++){
  for(size_t j=0;j<n;j++)out[i]+=v->mass[i*n+j]*s->a[j]+c[i*n+j]*s->v[j];
  if(!isfinite(out[i]))return INFINITY;
  double r=fabs(out[i]);norm=fmax(norm,r);
  if(v->order[v->free_full_indices[i]].component==2)s->residual_nm=fmax(s->residual_nm,r);else s->residual_n=fmax(s->residual_n,r);
 }
 return norm;
}
static void kinematics(const CoreStructuralNonlinearState *old,CoreStructuralNonlinearState *s,double dt){
 for(size_t i=0;i<s->coordinates;i++){s->a[i]=4*(s->u[i]-old->u[i]-dt*old->v[i])/(dt*dt)-old->a[i];s->v[i]=old->v[i]+.5*dt*(old->a[i]+s->a[i]);}
}
/* For unilateral transition substeps, acceleration is the Newton variable.
 * Recovering a from cancellation in (u_new-u_old-dt*v)/dt^2 loses precision
 * near a short event. This is algebraically the same average-acceleration rule. */
static void from_acceleration(const CoreStructuralNonlinearState *old,CoreStructuralNonlinearState *s,double dt){
 for(size_t i=0;i<s->coordinates;i++){s->u[i]=old->u[i]+dt*old->v[i]+.25*dt*dt*(old->a[i]+s->a[i]);s->v[i]=old->v[i]+.5*dt*(old->a[i]+s->a[i]);}
}
CoreStructuralStatus sn_step_once(CoreStructuralNonlinearFrame *o,double dt,double factor,CoreStructuralDiagnostic *d){
 if(!o||!isfinite(factor))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing nonlinear owner or nonfinite factor");

 CoreStructuralNonlinearState next=o->accepted;const CoreStructuralDynamicView *v=o->work.view;size_t n=v->free_coordinates;
 double *c=o->loaded->motion->c;next.tick++;next.time_s=o->accepted.time_s+dt;next.load_factor=factor;next.iterations=0;
 if(!isfinite(next.time_s))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Nonlinear time overflow");
 for(size_t i=0;i<n;i++)next.u[i]+=dt*next.v[i]+.5*dt*dt*next.a[i];
 bool unilateral=false;for(size_t e=0;e<o->work.model->member_count;e++)unilateral=unilateral||o->loaded->brace[e];
 bool converged=false;
 for(size_t iteration=0;iteration<30;iteration++){
  if(unilateral)from_acceleration(&o->accepted,&next,dt);else kinematics(&o->accepted,&next,dt);CoreStructuralStatus status=sn_evaluate(o,next.u,d);if(status!=CORE_STRUCTURAL_OK)return status;
  next.tangent_zero_directions=0;status=sd_factor(o->work.reduced,n,o->factor,d);
  if(status!=CORE_STRUCTURAL_OK&&o->loaded->distributed){CoreStructuralBraceStability stability;status=sl_tangent_psd(o->work.reduced,n,&stability,d);next.tangent_zero_directions=stability.zero_directions;}
  if(status!=CORE_STRUCTURAL_OK)return status;
  double norm=residual(o,&next,o->work.residual);next.iterations=iteration+1;
  if(!isfinite(norm))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Nonlinear residual overflow");
  if(norm<=1e-6){converged=true;break;}
  for(size_t i=0;i<n*n;i++)o->effective[i]=o->work.reduced[i]+4*v->mass[i]/(dt*dt)+2*c[i]/dt;
  for(size_t i=0;i<n;i++)o->work.residual[i]=-o->work.residual[i];
  #ifdef CORE_STRUCTURAL_SKYLINE
  status=sd_solve_scratch(o->effective,o->work.residual,n,o->work.step,o->factor,d);
#else
  status=sd_solve(o->effective,o->work.residual,n,o->work.step,d);
#endif
  if(status!=CORE_STRUCTURAL_OK)return status;
  bool found=false;double scale=1;
  for(size_t line=0;line<24;line++,scale*=.5){
   CoreStructuralNonlinearState trial=next;
   if(unilateral){for(size_t i=0;i<n;i++)trial.a[i]+=scale*4*o->work.step[i]/(dt*dt);from_acceleration(&o->accepted,&trial,dt);}
   else {for(size_t i=0;i<n;i++)trial.u[i]+=scale*o->work.step[i];kinematics(&o->accepted,&trial,dt);}
   status=sn_evaluate(o,trial.u,d);if(status!=CORE_STRUCTURAL_OK)continue;
   double r=residual(o,&trial,o->work.residual);
   if(isfinite(r)&&(r<norm*(1-1e-4*scale)||r<=1e-6)){next=trial;found=true;break;}
  }
  if(!found)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Nonlinear step line search failed");
 }
 if(!converged)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Nonlinear step Newton limit reached");
 if(next.tangent_zero_directions){next.mechanism_substeps++;if(next.tangent_zero_directions>next.maximum_tangent_zero_directions)next.maximum_tangent_zero_directions=next.tangent_zero_directions;}
 next.strain_energy_j=o->work.energy;next.kinetic_energy_j=0;double damping=0,work=0;
 for(size_t i=0;i<n;i++){
  double du=next.u[i]-o->accepted.u[i],vm=.5*(next.v[i]+o->accepted.v[i]);
  work+=.5*(factor+o->accepted.load_factor)*v->force[i]*du;
  for(size_t j=0;j<n;j++){next.kinetic_energy_j+=.5*next.v[i]*v->mass[i*n+j]*next.v[j];damping+=dt*vm*c[i*n+j]*.5*(next.v[j]+o->accepted.v[j]);}
 }
 double full_du[CORE_STRUCTURAL_LOADED_FULL];for(size_t i=0;i<n;i++)o->work.step[i]=next.u[i]-o->accepted.u[i];sn_expand(v,o->work.step,full_du);
 for(size_t i=0;i<v->coordinates;i++)work+=o->held[i]*full_du[i];
 next.external_work_j+=work;next.damping_work_j+=damping;
 next.energy_defect_j=next.strain_energy_j-o->loaded->equilibrium.energy_j+next.kinetic_energy_j+next.damping_work_j-next.external_work_j;
 if(!isfinite(next.energy_defect_j)||!isfinite(next.kinetic_energy_j)||!isfinite(next.damping_work_j))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Nonlinear energy overflow");
 next.maximum_energy_defect_j=fmax(next.maximum_energy_defect_j,fabs(next.energy_defect_j));
 sn_expand(v,next.u,full_du);
 for(size_t i=0;i<v->coordinates;i++)if(v->order[i].component<2&&fabs(full_du[i])>next.peak_incremental_translation_m){next.peak_incremental_translation_m=fabs(full_du[i]);next.peak_time_s=next.time_s;}
 next.last_brace_switches=0;
 unsigned char old_states[CORE_STRUCTURAL_LOADED_MEMBERS]={0},new_states[CORE_STRUCTURAL_LOADED_MEMBERS]={0};
 sn_brace_states(o,o->accepted.u,old_states);sn_brace_states(o,next.u,new_states);
 for(size_t e=0;e<o->work.model->member_count;e++)if(old_states[e]!=new_states[e])next.last_brace_switches++;
 next.brace_switches+=next.last_brace_switches;if(next.last_brace_switches)next.switching_steps++;
 next.last_substeps=1;next.substeps++;next.maximum_switch_step_s=next.last_brace_switches?fmax(next.maximum_switch_step_s,dt):next.maximum_switch_step_s;
 o->accepted=next;if(d)memset(d,0,sizeof(*d));return CORE_STRUCTURAL_OK;
}
