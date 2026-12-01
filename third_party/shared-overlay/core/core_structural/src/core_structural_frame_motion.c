#include "core_structural_frame_motion_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
static CoreStructuralStatus fail(CoreStructuralDiagnostic *d,const char *m){return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,m);}
void core_structural_frame_motion_destroy(CoreStructuralFrameMotion *o){if(o){core_structural_plastic_frame_destroy(o->active);core_free(o);}}
CoreStructuralStatus core_structural_frame_motion_create(const CoreStructuralRedundantFrameModel *m,const CoreStructuralFrameMotionSettings *s,CoreStructuralFrameMotion **out,CoreStructuralDiagnostic *d){
 if(!m||!s||!out||*out||!(m->failure_plastic_strain>0)||!isfinite(s->dt_s)||s->dt_s<.0001||s->dt_s>.002||!isfinite(s->alpha_m_per_s)||s->alpha_m_per_s<0||s->alpha_m_per_s>40||!s->maximum_ticks||s->maximum_ticks>8000||s->maximum_ticks*s->dt_s>8)return fail(d,"Motion requires strain failure, dt .0001.. .002, passive alpha0..40, <=8000 ticks/8 seconds");
 for(size_t e=0;e<8;e++)if(!isfinite(s->density_kg_m3[e])||(e<m->frame.members?(s->density_kg_m3[e]<=0||s->density_kg_m3[e]>1e5):s->density_kg_m3[e]!=0))return fail(d,"Positive bounded density per member required");
 for(size_t i=0;i<9;i++)if(!isfinite(s->added_mass_kg[i])||s->added_mass_kg[i]<0||s->added_mass_kg[i]>1e5||(i>=m->frame.nodes&&s->added_mass_kg[i]!=0))return fail(d,"Invalid added nodal mass");
 CoreStructuralRedundantFrame *check=NULL;CoreStructuralStatus status=core_structural_redundant_frame_create(m,&check,d);core_structural_redundant_frame_destroy(check);if(status!=CORE_STRUCTURAL_OK)return status;
 CoreStructuralFrameMotion *o=core_calloc(1,sizeof(*o));if(!o)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Motion allocation");o->model=*m;o->settings=*s;status=core_structural_plastic_frame_create(&m->frame,&o->active,d);if(status!=CORE_STRUCTURAL_OK){core_structural_frame_motion_destroy(o);return status;}o->accepted.frame=o->active->accepted;*out=o;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_frame_motion_read(const CoreStructuralFrameMotion *o,CoreStructuralFrameMotionState *r,CoreStructuralDiagnostic *d){if(!o||!r)return fail(d,"Missing motion owner/output");*r=o->accepted;return CORE_STRUCTURAL_OK;}
CoreStructuralStatus core_structural_frame_motion_load(CoreStructuralFrameMotion *o,uint64_t expected,double factor,CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralFrameMotionState *out,CoreStructuralDiagnostic *d){
 if(!o||!out||o->busy||o->accepted.frame.failure_reached||expected!=o->accepted.frame.state.step||expected>=CORE_STRUCTURAL_UNIAXIAL_MAX_STEPS||!isfinite(factor)||factor<0||factor>10)return fail(d,"Invalid/stale/after-cut motion load");
 o->busy=true;CoreStructuralFrameMotion *v=core_calloc(1,sizeof(*v));if(!v){o->busy=false;return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Motion candidate allocation");}*v=*o;v->active=NULL;CoreStructuralStatus status=cs_rf_clone(o->active,&v->active,cb,ctx,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 bool reached=false;double event=0,safe=0;size_t point=0,refinements=0;status=cs_rf_locate(&v->active,o->model.load,o->accepted.frame.accepted_factor,factor,o->model.failed_member,o->model.failure_plastic_strain,64,cb,ctx,&reached,&event,&safe,&point,&refinements,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 v->accepted.frame=v->active->accepted;v->accepted.frame.accepted_factor=factor;
 if(reached){
  CoreStructuralPlasticFrameResult *r=&v->accepted.frame;r->failure_reached=true;r->failed_member=o->model.failed_member;r->failure_factor=event;r->accepted_factor=event;r->failure_safe_factor=safe;r->failure_plastic_strain=o->model.failure_plastic_strain;r->failure_sampled_strain=r->state.material[point].accumulated_plastic_strain;r->failure_point=point;r->failure_refinements=refinements;memcpy(r->pre_failure_end,r->member_local_end,sizeof(r->pre_failure_end));memcpy(r->pre_failure_reaction,r->state.reaction,sizeof(r->pre_failure_reaction));
  size_t e=o->model.failed_member,n=o->model.frame.fibers;const CoreStructuralPlasticFrameMember *m=&o->model.frame.member[e];double L=hypot(o->model.frame.x_m[m->node_b]-o->model.frame.x_m[m->node_a],o->model.frame.y_m[m->node_b]-o->model.frame.y_m[m->node_a]);
  for(size_t p=0;p<2*n;p++){double volume=m->fiber_area_m2[p%n]*L/2;const CoreStructuralUniaxialState *q=&r->state.material[2*e*n+p];r->retired_hardening_j+=volume*q->hardening_energy_j_m3;r->retired_dissipation_j+=volume*q->dissipation_j_m3;v->accepted.removed_elastic_j+=volume*.5*q->stress_pa*q->stress_pa/m->material[p%n].youngs_modulus_pa;}
  r->event_dissipation_j=v->accepted.removed_elastic_j;
  CoreStructuralPlasticFrame *reduced=NULL;status=cs_rf_reduce(v->active,e,&reduced,cb,ctx,d);if(status!=CORE_STRUCTURAL_OK){core_structural_plastic_frame_destroy(reduced);goto done;}core_structural_plastic_frame_destroy(v->active);v->active=reduced;
  status=cs_motion_initialize(v,cb,ctx,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 }
 v->accepted.frame.state.step=expected+1;
 if(cs_fiber_cancel(cb,ctx,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}
 {CoreStructuralPlasticFrame *old=o->active;*o=*v;o->active=v->active;v->active=old;o->busy=false;}*out=o->accepted;
 done:core_structural_frame_motion_destroy(v);o->busy=false;return status;
}
CoreStructuralStatus core_structural_frame_motion_step(CoreStructuralFrameMotion *o,uint64_t tick,CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralFrameMotionState *out,CoreStructuralDiagnostic *d){
 if(!o||!out||o->busy||!o->accepted.frame.failure_reached||tick!=o->accepted.tick||tick>=o->settings.maximum_ticks)return fail(d,"Invalid/stale/exhausted post-break tick");o->busy=true;
 CoreStructuralFrameMotion *v=core_calloc(1,sizeof(*v));if(!v){o->busy=false;return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Motion candidate allocation");}*v=*o;v->active=NULL;CoreStructuralStatus status=cs_rf_clone(o->active,&v->active,cb,ctx,d);if(status==CORE_STRUCTURAL_OK)status=cs_motion_integrate(v,cb,ctx,d);if(status==CORE_STRUCTURAL_OK&&cs_fiber_cancel(cb,ctx,d))status=CORE_STRUCTURAL_CANCELLED;
 if(status==CORE_STRUCTURAL_OK){CoreStructuralPlasticFrame *old=o->active;*o=*v;v->active=old;o->busy=false;*out=o->accepted;}core_structural_frame_motion_destroy(v);o->busy=false;return status;
}
