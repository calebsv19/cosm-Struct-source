#include "core_structural_nonlinear_frame_internal.h"
#include <math.h>
#include <string.h>
/* Dormand-Prince fifth-order tableau (Dormand/Prince1980). Independent C
 * implementation; no SciPy runtime. Existing full/two-half time comparison
 * controls subdivision. All force stages use the same linear macro forcing. */
static const double abscissa[6]={0,1./5,3./10,4./5,8./9,1};
static const double tableau[6][6]={
 {0},{1./5},{3./40,9./40},{44./45,-56./15,32./9},
 {19372./6561,-25360./2187,64448./6561,-212./729},
 {9017./3168,-355./33,46732./5247,49./176,-5103./18656}};
static const double weight[6]={35./384,0,500./1113,125./192,-2187./6784,11./84};
CoreStructuralStatus core_structural_nonlinear_frame_set_integrator(CoreStructuralNonlinearFrame *o,CoreStructuralNonlinearIntegrator method,CoreStructuralDiagnostic *d){
 if(!o||(method!=CORE_STRUCTURAL_NONLINEAR_NEWMARK&&method!=CORE_STRUCTURAL_NONLINEAR_DORMAND_PRINCE5&&method!=CORE_STRUCTURAL_NONLINEAR_DORMAND_PRINCE5_EVENTS))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid nonlinear integrator");
 if(o->accepted.tick||o->accepted.substeps)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Select nonlinear integrator before stepping");
 if(method==CORE_STRUCTURAL_NONLINEAR_NEWMARK&&o->accuracy.maximum_bisections>16)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Restore legacy bisection bound before selecting Newmark");
 if(method!=CORE_STRUCTURAL_NONLINEAR_NEWMARK){
  bool unilateral=false;for(size_t e=0;e<o->work.model->member_count;e++)unilateral=unilateral||o->loaded->brace[e];
  if(!unilateral)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"DP5 currently requires unilateral braces");
  size_t n=o->work.view->free_coordinates;CoreStructuralStatus status=sd_factor(o->work.view->mass,n,o->factor,d);
  if(status!=CORE_STRUCTURAL_OK)return status;
  /* The unused Newmark effective-matrix buffer owns immutable mass Cholesky.
   * Physical-tangent checks continue using the separate factor scratch. */
  memcpy(o->effective,o->factor,n*n*sizeof(double));
 }
 o->integrator=method;if(d)memset(d,0,sizeof(*d));return CORE_STRUCTURAL_OK;
}
static CoreStructuralStatus rhs(CoreStructuralNonlinearFrame *o,const double *q,const double *velocity,double factor,const double *held,double *acceleration,size_t *zeros,CoreStructuralDiagnostic *d){
 CoreStructuralStatus status=sn_evaluate(o,q,d);if(status!=CORE_STRUCTURAL_OK)return status;
 const CoreStructuralDynamicView *v=o->work.view;size_t n=v->free_coordinates;
 *zeros=0;status=sd_factor(o->work.reduced,n,o->factor,d);
 if(status!=CORE_STRUCTURAL_OK&&o->loaded->distributed){CoreStructuralBraceStability stability={0};status=sl_tangent_psd(o->work.reduced,n,&stability,d);*zeros=stability.zero_directions;}
 if(status!=CORE_STRUCTURAL_OK)return status;
 for(size_t i=0;i<n;i++){acceleration[i]=held[i]+factor*v->force[i];for(size_t j=0;j<n;j++)acceleration[i]-=o->loaded->motion->c[i*n+j]*velocity[j];}
 for(size_t i=0;i<v->coordinates;i++)for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)acceleration[v->map_columns[p]]-=v->map_values[p]*o->work.g[i];
 for(size_t i=0;i<n;i++){for(size_t j=0;j<i;j++)acceleration[i]-=o->effective[i*n+j]*acceleration[j];acceleration[i]/=o->effective[i*n+i];}
 for(size_t i=n;i-->0;){for(size_t j=i+1;j<n;j++)acceleration[i]-=o->effective[j*n+i]*acceleration[j];acceleration[i]/=o->effective[i*n+i];if(!isfinite(acceleration[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"DP5 acceleration overflow");}
 o->accuracy_report.rk_stage_evaluations++;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus sn_rk5_once(CoreStructuralNonlinearFrame *o,double dt,double target,CoreStructuralDiagnostic *d){
 const CoreStructuralDynamicView *v=o->work.view;size_t n=v->free_coordinates;
 CoreStructuralNonlinearState next=o->accepted;next.tick++;next.time_s+=dt;next.load_factor=target;next.iterations=0;
 double ku[6][CORE_STRUCTURAL_TRANSIENT_FREE],kv[6][CORE_STRUCTURAL_TRANSIENT_FREE];
 double q[CORE_STRUCTURAL_TRANSIENT_FREE],vel[CORE_STRUCTURAL_TRANSIENT_FREE],held[CORE_STRUCTURAL_TRANSIENT_FREE]={0};
 double work=0,damping=0;unsigned char initial[CORE_STRUCTURAL_LOADED_MEMBERS]={0},states[CORE_STRUCTURAL_LOADED_MEMBERS]={0};
 sn_brace_states(o,o->accepted.u,initial);
 for(size_t i=0;i<v->coordinates;i++)for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)held[v->map_columns[p]]+=v->map_values[p]*o->held[i];
 size_t zeros=0;
 for(size_t stage=0;stage<6;stage++){
  for(size_t i=0;i<n;i++){q[i]=o->accepted.u[i];vel[i]=o->accepted.v[i];for(size_t j=0;j<stage;j++){q[i]+=dt*tableau[stage][j]*ku[j][i];vel[i]+=dt*tableau[stage][j]*kv[j][i];}ku[stage][i]=vel[i];}
  double factor=o->accepted.load_factor+abscissa[stage]*(target-o->accepted.load_factor);
  CoreStructuralStatus status=rhs(o,q,vel,factor,held,kv[stage],&zeros,d);if(status!=CORE_STRUCTURAL_OK)return status;
  sn_brace_states(o,q,states);for(size_t e=0;e<o->work.model->member_count;e++)if(states[e]!=initial[e])o->trial_stage_crossing=true;
  double power=0,loss=0;for(size_t i=0;i<n;i++){power+=(held[i]+factor*v->force[i])*vel[i];for(size_t j=0;j<n;j++)loss+=vel[i]*o->loaded->motion->c[i*n+j]*vel[j];}
  work+=dt*weight[stage]*power;damping+=dt*weight[stage]*loss;
 }
 for(size_t i=0;i<n;i++){for(size_t j=0;j<6;j++){next.u[i]+=dt*weight[j]*ku[j][i];next.v[i]+=dt*weight[j]*kv[j][i];}if(!isfinite(next.u[i])||!isfinite(next.v[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"DP5 state overflow");}
 CoreStructuralStatus status=rhs(o,next.u,next.v,target,held,next.a,&zeros,d);if(status!=CORE_STRUCTURAL_OK)return status;
 next.tangent_zero_directions=zeros;if(zeros){next.mechanism_substeps++;if(zeros>next.maximum_tangent_zero_directions)next.maximum_tangent_zero_directions=zeros;}
 next.strain_energy_j=o->work.energy;next.kinetic_energy_j=0;next.residual_n=next.residual_nm=0;
 /* Verify endpoint equilibrium using original operators, not the cached factor. */
 double residual[CORE_STRUCTURAL_TRANSIENT_FREE]={0};
 for(size_t i=0;i<v->coordinates;i++)for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)residual[v->map_columns[p]]+=v->map_values[p]*o->work.g[i];
 for(size_t i=0;i<n;i++){
  residual[i]-=held[i]+target*v->force[i];for(size_t j=0;j<n;j++){next.kinetic_energy_j+=.5*next.v[i]*v->mass[i*n+j]*next.v[j];residual[i]+=v->mass[i*n+j]*next.a[j]+o->loaded->motion->c[i*n+j]*next.v[j];}
  double value=fabs(residual[i]);if(v->order[v->free_full_indices[i]].component==2)next.residual_nm=fmax(next.residual_nm,value);else next.residual_n=fmax(next.residual_n,value);
 }
 if(next.residual_n>1e-6||next.residual_nm>1e-6)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"DP5 endpoint equilibrium failed");
 if(!isfinite(damping)||damping< -1e-12)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"DP5 passive damping quadrature failed");
 next.external_work_j+=work;next.damping_work_j+=damping;
 next.energy_defect_j=next.strain_energy_j-o->loaded->equilibrium.energy_j+next.kinetic_energy_j+next.damping_work_j-next.external_work_j;
 if(!isfinite(next.energy_defect_j))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"DP5 energy overflow");
 next.maximum_energy_defect_j=fmax(next.maximum_energy_defect_j,fabs(next.energy_defect_j));
 double full[CORE_STRUCTURAL_LOADED_FULL];sn_expand(v,next.u,full);
 for(size_t i=0;i<v->coordinates;i++)if(v->order[i].component<2&&fabs(full[i])>next.peak_incremental_translation_m){next.peak_incremental_translation_m=fabs(full[i]);next.peak_time_s=next.time_s;}
 sn_brace_states(o,next.u,states);next.last_brace_switches=0;
 for(size_t e=0;e<o->work.model->member_count;e++)if(states[e]!=initial[e])next.last_brace_switches++;
 next.brace_switches+=next.last_brace_switches;if(next.last_brace_switches)next.switching_steps++;
 next.substeps++;next.last_substeps=1;if(next.last_brace_switches)next.maximum_switch_step_s=fmax(next.maximum_switch_step_s,dt);
 o->accepted=next;if(d)memset(d,0,sizeof(*d));return CORE_STRUCTURAL_OK;
}
