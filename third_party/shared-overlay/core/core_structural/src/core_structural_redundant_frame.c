#include "core_structural_redundant_frame_internal.h"
#include "core_structural_plastic_frame_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
struct CoreStructuralRedundantFrame {
 CoreStructuralRedundantFrameModel model;CoreStructuralPlasticFrame *active;
 CoreStructuralPlasticFrameResult accepted;bool busy;
};
static CoreStructuralStatus fail(CoreStructuralDiagnostic *d,CoreStructuralStatus status,const char *text){return cs_diagnostic(d,status,NULL,text);}
void core_structural_redundant_frame_destroy(CoreStructuralRedundantFrame *o){if(o){core_structural_plastic_frame_destroy(o->active);core_free(o);}}
CoreStructuralStatus core_structural_redundant_frame_create(const CoreStructuralRedundantFrameModel *m,CoreStructuralRedundantFrame **out,CoreStructuralDiagnostic *d){
 if(!m||!out||*out||m->frame.joints||m->frame.members<2||m->failed_member>=m->frame.members||!isfinite(m->failure_factor)||!isfinite(m->failure_plastic_strain)||m->failure_plastic_strain<0||m->failure_plastic_strain>.01||(m->failure_plastic_strain>0?m->failure_factor!=0:(m->failure_factor<=0||m->failure_factor>10)))return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"One member and exactly one positive criterion: factor(0,10] or plastic strain(0,0.01]");
 for(size_t i=0;i<27;i++)if(!isfinite(m->load[i])||fabs(m->load[i])>1e9||(i>=3*m->frame.nodes&&m->load[i]!=0))return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Invalid proportional load pattern");
 CoreStructuralRedundantFrame *o=core_calloc(1,sizeof(*o));if(!o)return fail(d,CORE_STRUCTURAL_ALLOCATION_FAILED,"Redundant frame allocation failed");o->model=*m;
 CoreStructuralStatus status=core_structural_plastic_frame_create(&m->frame,&o->active,d);if(status!=CORE_STRUCTURAL_OK){core_structural_redundant_frame_destroy(o);return status;}
 o->accepted=o->active->accepted;*out=o;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_redundant_frame_read(const CoreStructuralRedundantFrame *o,CoreStructuralPlasticFrameResult *r,CoreStructuralDiagnostic *d){if(!o||!r)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Missing redundant frame read owner/output");*r=o->accepted;return CORE_STRUCTURAL_OK;}
CoreStructuralStatus cs_rf_clone(const CoreStructuralPlasticFrame *source,CoreStructuralPlasticFrame **out,CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralDiagnostic *d){
 CoreStructuralStatus status=core_structural_plastic_frame_create(&source->model,out,d);if(status!=CORE_STRUCTURAL_OK)return status;
 for(size_t p=0;p<2*source->model.members*source->model.fibers;p++){if(cs_fiber_cancel(cb,ctx,d))return CORE_STRUCTURAL_CANCELLED;CoreStructuralUniaxialSnapshot s;status=core_structural_uniaxial_snapshot(source->points[p],&s,d);if(status!=CORE_STRUCTURAL_OK)return status;status=core_structural_uniaxial_restore((*out)->points[p],&s,d);if(status!=CORE_STRUCTURAL_OK)return status;}(*out)->accepted=source->accepted;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus cs_rf_load(CoreStructuralPlasticFrame *o,const double pattern[27],double factor,size_t it,CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralPlasticFrameResult *r,CoreStructuralDiagnostic *d){CoreStructuralPlasticFrameTarget t={0};for(size_t i=0;i<27;i++)t.load[i]=factor*pattern[i];return core_structural_plastic_frame_step(o,o->accepted.state.step,&t,it,cb,ctx,r,d);}
CoreStructuralStatus cs_rf_reduce(const CoreStructuralPlasticFrame *source,size_t cut,CoreStructuralPlasticFrame **out,CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralDiagnostic *d){
 CoreStructuralPlasticFrameModel m=source->model;for(size_t e=cut;e+1<m.members;e++)m.member[e]=m.member[e+1];m.members--;memset(&m.member[m.members],0,sizeof(m.member[m.members]));
 CoreStructuralStatus status=core_structural_plastic_frame_create(&m,out,d);if(status!=CORE_STRUCTURAL_OK)return status;
 (*out)->accepted=source->accepted;(*out)->accepted.state.elements=m.members;
 for(size_t e=0;e<m.members;e++){size_t old=e>=cut?e+1:e;for(size_t p=0;p<2*m.fibers;p++){if(cs_fiber_cancel(cb,ctx,d))return CORE_STRUCTURAL_CANCELLED;CoreStructuralUniaxialSnapshot s;status=core_structural_uniaxial_snapshot(source->points[2*old*m.fibers+p],&s,d);if(status!=CORE_STRUCTURAL_OK)return status;status=core_structural_uniaxial_restore((*out)->points[2*e*m.fibers+p],&s,d);if(status!=CORE_STRUCTURAL_OK)return status;}}
 return CORE_STRUCTURAL_OK;
}
/* Restore original member/point indexing after the compact active solve. */
void cs_rf_expand(const CoreStructuralRedundantFrameModel *model,const CoreStructuralPlasticFrameResult *active,CoreStructuralPlasticFrameResult *r){
 CoreStructuralPlasticFrameResult metadata=*r;*r=*active;for(size_t e=0;e<model->frame.members;e++){r->beam_end_rotation_rad[e][0]=r->state.displacement[3*model->frame.member[e].node_a+2];r->beam_end_rotation_rad[e][1]=r->state.displacement[3*model->frame.member[e].node_b+2];}r->state.elements=model->frame.members;
 r->accepted_factor=metadata.accepted_factor;r->failure_reached=metadata.failure_reached;r->failed_member=metadata.failed_member;r->failure_factor=metadata.failure_factor;r->failure_plastic_strain=metadata.failure_plastic_strain;r->failure_sampled_strain=metadata.failure_sampled_strain;r->failure_safe_factor=metadata.failure_safe_factor;r->failure_point=metadata.failure_point;r->failure_refinements=metadata.failure_refinements;r->event_external_work_j=metadata.event_external_work_j;r->event_dissipation_j=metadata.event_dissipation_j;r->retired_hardening_j=metadata.retired_hardening_j;r->retired_dissipation_j=metadata.retired_dissipation_j;
 memcpy(r->pre_failure_end,metadata.pre_failure_end,sizeof(r->pre_failure_end));memcpy(r->post_failure_end,metadata.post_failure_end,sizeof(r->post_failure_end));memcpy(r->pre_failure_reaction,metadata.pre_failure_reaction,sizeof(r->pre_failure_reaction));memcpy(r->post_failure_reaction,metadata.post_failure_reaction,sizeof(r->post_failure_reaction));
 if(!metadata.failure_reached)return;
 size_t cut=model->failed_member,n=model->frame.fibers;r->member_failed[cut]=true;
 for(size_t e=0;e<model->frame.members;e++){
  if(e==cut){memset(r->member_local_end[e],0,sizeof(r->member_local_end[e]));r->state.axial_force_n[2*e]=r->state.axial_force_n[2*e+1]=r->state.moment_nm[2*e]=r->state.moment_nm[2*e+1]=0;for(size_t g=0;g<2;g++){r->state.axial_strain[2*e+g]=metadata.state.axial_strain[2*e+g];r->state.curvature_per_m[2*e+g]=metadata.state.curvature_per_m[2*e+g];}for(size_t p=0;p<2*n;p++)r->state.material[2*e*n+p]=metadata.state.material[2*e*n+p];continue;}
  size_t j=e>cut?e-1:e;memcpy(r->member_local_end[e],active->member_local_end[j],sizeof(r->member_local_end[e]));for(size_t g=0;g<2;g++){r->state.axial_strain[2*e+g]=active->state.axial_strain[2*j+g];r->state.curvature_per_m[2*e+g]=active->state.curvature_per_m[2*j+g];r->state.axial_force_n[2*e+g]=active->state.axial_force_n[2*j+g];r->state.moment_nm[2*e+g]=active->state.moment_nm[2*j+g];}for(size_t p=0;p<2*n;p++)r->state.material[2*e*n+p]=active->state.material[2*j*n+p];
 }
 r->state.hardening_energy_j+=r->retired_hardening_j;r->state.dissipation_j+=r->retired_dissipation_j;r->state.internal_work_j+=r->retired_hardening_j+r->retired_dissipation_j+r->event_dissipation_j;
}
CoreStructuralStatus core_structural_redundant_frame_step(CoreStructuralRedundantFrame *o,uint64_t expected,double factor,size_t it,CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralPlasticFrameResult *out,CoreStructuralDiagnostic *d){
 if(!o||!out||o->busy||expected!=o->accepted.state.step||!isfinite(factor)||factor<0||factor>10||!it||it>64||expected>=CORE_STRUCTURAL_UNIAXIAL_MAX_STEPS)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Invalid/stale/reentrant redundant-frame increment");
 o->busy=true;CoreStructuralPlasticFrame *candidate=NULL,*reduced=NULL;CoreStructuralPlasticFrameResult r=o->accepted,active;CoreStructuralStatus status=cs_rf_clone(o->active,&candidate,cb,ctx,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 bool strain_mode=o->model.failure_plastic_strain>0,reached=false,already_loaded=false;double event_factor=o->model.failure_factor,safe_factor=event_factor;size_t point=0,refinements=0;
 if(!r.failure_reached&&strain_mode){status=cs_rf_locate(&candidate,o->model.load,o->accepted.accepted_factor,factor,o->model.failed_member,o->model.failure_plastic_strain,it,cb,ctx,&reached,&event_factor,&safe_factor,&point,&refinements,d);if(status!=CORE_STRUCTURAL_OK)goto done;already_loaded=!reached;}
 if(!r.failure_reached&&(strain_mode?reached:factor>=o->model.failure_factor)){
  CoreStructuralPlasticFrameResult pre,post;if(strain_mode)pre=candidate->accepted;else{status=cs_rf_load(candidate,o->model.load,event_factor,it,cb,ctx,&pre,d);if(status!=CORE_STRUCTURAL_OK)goto done;}
  status=cs_rf_reduce(candidate,o->model.failed_member,&reduced,cb,ctx,d);if(status!=CORE_STRUCTURAL_OK)goto done;status=cs_rf_load(reduced,o->model.load,event_factor,it,cb,ctx,&post,d);if(status!=CORE_STRUCTURAL_OK)goto done;
  double W=0,H=0,D=0;size_t e=o->model.failed_member,n=o->model.frame.fibers;const CoreStructuralPlasticFrameMember *member=&o->model.frame.member[e];double L=hypot(o->model.frame.x_m[member->node_b]-o->model.frame.x_m[member->node_a],o->model.frame.y_m[member->node_b]-o->model.frame.y_m[member->node_a]);
  for(size_t i=0;i<3*o->model.frame.nodes;i++)W+=pre.state.applied[i]*(post.state.displacement[i]-pre.state.displacement[i]);
  for(size_t p=0;p<2*n;p++){double volume=member->fiber_area_m2[p%n]*L/2;H+=volume*pre.state.material[2*e*n+p].hardening_energy_j_m3;D+=volume*pre.state.material[2*e*n+p].dissipation_j_m3;}
  double loss=pre.state.internal_work_j+W-post.state.internal_work_j-H-D;
  if(!isfinite(loss)||loss< -1e-8*fmax(1,fabs(pre.state.internal_work_j)+fabs(W))){status=fail(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,"Member-loss event violates dissipative energy balance");goto done;}
  r=pre;r.failure_reached=true;r.failed_member=e;r.failure_factor=event_factor;r.failure_safe_factor=safe_factor;r.failure_point=point;r.failure_refinements=refinements;r.failure_plastic_strain=o->model.failure_plastic_strain;if(strain_mode)r.failure_sampled_strain=pre.state.material[point].accumulated_plastic_strain;r.event_external_work_j=W;r.event_dissipation_j=fmax(0,loss);r.retired_hardening_j=H;r.retired_dissipation_j=D;memcpy(r.pre_failure_end,pre.member_local_end,sizeof(r.pre_failure_end));memcpy(r.pre_failure_reaction,pre.state.reaction,sizeof(r.pre_failure_reaction));
  /* Event post-solve forces are stored in original member order. */
  for(size_t j=0;j<o->model.frame.members;j++)if(j!=e)memcpy(r.post_failure_end[j],post.member_local_end[j>e?j-1:j],sizeof(r.post_failure_end[j]));else memset(r.post_failure_end[j],0,sizeof(r.post_failure_end[j]));memcpy(r.post_failure_reaction,post.state.reaction,sizeof(r.post_failure_reaction));
  core_structural_plastic_frame_destroy(candidate);candidate=reduced;reduced=NULL;
 }
 if(already_loaded)active=candidate->accepted;else{status=cs_rf_load(candidate,o->model.load,factor,it,cb,ctx,&active,d);if(status!=CORE_STRUCTURAL_OK)goto done;}cs_rf_expand(&o->model,&active,&r);r.accepted_factor=factor;r.state.step=expected+1;
 if(cs_fiber_cancel(cb,ctx,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}
 {CoreStructuralPlasticFrame *old=o->active;o->active=candidate;candidate=old;}o->accepted=r;*out=r;status=CORE_STRUCTURAL_OK;
 done:core_structural_plastic_frame_destroy(reduced);core_structural_plastic_frame_destroy(candidate);o->busy=false;return status;
}
