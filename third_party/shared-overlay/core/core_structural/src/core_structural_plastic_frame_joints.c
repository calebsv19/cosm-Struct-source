#include "core_structural_plastic_frame_internal.h"
#include <math.h>
size_t cs_pf_rotation(const CoreStructuralPlasticFrameModel *m,size_t member,size_t end){for(size_t j=0;j<m->joints;j++)if(m->joint[j].member==member&&m->joint[j].end==end)return 3*(m->nodes+j)+2;return 3*(end?m->member[member].node_b:m->member[member].node_a)+2;}
CoreStructuralStatus cs_pf_joint_law_create(const CoreStructuralPlasticFrameModel *m,size_t j,CoreStructuralUniaxial **out,CoreStructuralDiagnostic *d){
 double y=m->joint_law[j].yield_moment_nm,h=m->joint_law[j].hardening_nm_per_rad,k=m->joint[j].stiffness_nm_per_rad;
 if(!isfinite(y)||!isfinite(h)||y<0||h<0||(y==0&&h!=0)||(y>0&&(h<1||h>k||y>1e12)))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Joint yielding requires finite positive yield, 1<=H<=K; zero yield/H selects elastic");
 if(y==0)return CORE_STRUCTURAL_OK;
 CoreStructuralUniaxialMaterial law={5*k,y,5*h};return core_structural_uniaxial_create(&law,out,d);
}
CoreStructuralStatus cs_pf_joints(const CoreStructuralPlasticFrameModel *m,CsFiberWork *w,CoreStructuralDiagnostic *d){
 for(size_t j=0;j<m->joints;j++){
  const CoreStructuralPlasticFrameJoint *v=&m->joint[j];size_t node=v->end?m->member[v->member].node_b:m->member[v->member].node_a,a=3*node+2,b=3*(m->nodes+j)+2;
  double delta=w->result.displacement[b]-w->result.displacement[a],moment=v->stiffness_nm_per_rad*delta,k=v->stiffness_nm_per_rad,elastic=.5*moment*delta,hardening=0,dissipation=0,work=elastic;
  if(!isfinite(delta)||fabs(delta)>.05)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Rotational joint exceeds finite +/-0.05rad bound");
  if(m->joint_released[j]){
   if(w->joint_points[j]){CoreStructuralUniaxialSnapshot snap;CoreStructuralStatus status=core_structural_uniaxial_snapshot(w->joint_points[j],&snap,d);if(status!=CORE_STRUCTURAL_OK)return status;w->joint_trials[j].state=snap.state;w->result.hardening_energy_j+=5*snap.state.hardening_energy_j_m3;w->result.dissipation_j+=5*snap.state.dissipation_j_m3;w->result.internal_work_j+=5*(snap.state.hardening_energy_j_m3+snap.state.dissipation_j_m3);}continue;
  }
  if(m->joint_law[j].yield_moment_nm>0){
   CoreStructuralStatus status=core_structural_uniaxial_trial(w->joint_points[j],delta/5,&w->joint_trials[j],d);if(status!=CORE_STRUCTURAL_OK)return status;
   const CoreStructuralUniaxialState *s=&w->joint_trials[j].state;if(5*s->accumulated_plastic_strain>.2)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Joint accumulated plastic rotation exceeds0.2rad");
   moment=s->stress_pa;k=w->joint_trials[j].tangent_pa/5;elastic=5*s->elastic_energy_j_m3;hardening=5*s->hardening_energy_j_m3;dissipation=5*s->dissipation_j_m3;work=5*s->work_j_m3;
  }
  if(!isfinite(moment)||!isfinite(elastic)||!isfinite(k))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Joint moment/tangent/energy overflow");
  w->result.internal[a]-=moment;w->result.internal[b]+=moment;w->stiffness[a][a]+=k;w->stiffness[b][b]+=k;w->stiffness[a][b]-=k;w->stiffness[b][a]-=k;
  w->result.elastic_energy_j+=elastic;w->result.hardening_energy_j+=hardening;w->result.dissipation_j+=dissipation;w->result.internal_work_j+=work;
 }return CORE_STRUCTURAL_OK;
}
void cs_pf_joint_result(const CoreStructuralPlasticFrameModel *m,const CsFiberWork *w,CoreStructuralPlasticFrameResult *r){
 r->joints=m->joints;for(size_t e=0;e<m->members;e++)for(size_t end=0;end<2;end++)r->beam_end_rotation_rad[e][end]=r->state.displacement[cs_pf_rotation(m,e,end)];
 for(size_t j=0;j<m->joints;j++){
  const CoreStructuralPlasticFrameJoint *v=&m->joint[j];size_t node=v->end?m->member[v->member].node_b:m->member[v->member].node_a;double delta=r->state.displacement[3*(m->nodes+j)+2]-r->state.displacement[3*node+2];r->joint_rotation_rad[j]=delta;r->joint_failed[j]=m->joint_released[j];
  if(m->joint_law[j].yield_moment_nm>0){const CoreStructuralUniaxialState *s=&w->joint_trials[j].state;r->joint_moment_nm[j]=m->joint_released[j]?0:s->stress_pa;r->joint_plastic_rotation_rad[j]=5*s->plastic_strain;r->joint_accumulated_rotation_rad[j]=5*s->accumulated_plastic_strain;if(!m->joint_released[j])r->joint_elastic_energy_j+=5*s->elastic_energy_j_m3;r->joint_hardening_energy_j+=5*s->hardening_energy_j_m3;r->joint_dissipation_j+=5*s->dissipation_j_m3;}
  else{r->joint_moment_nm[j]=m->joint_released[j]?0:v->stiffness_nm_per_rad*delta;r->joint_elastic_energy_j+=.5*delta*r->joint_moment_nm[j];}
 }
}
