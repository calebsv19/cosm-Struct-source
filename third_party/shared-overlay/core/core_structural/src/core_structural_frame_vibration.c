/* Intact elastic pull/release adapter. Numerical stepping and inertia remain
 * in the existing finite-rotation motion owner; no artificial release event. */
#include "core_structural_frame_motion_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
static CoreStructuralStatus invalid(CoreStructuralDiagnostic *d,const char *text){return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,text);}
static bool elastic(const CoreStructuralFrameMotion *m){
 for(size_t p=0;p<2*m->active->model.members*m->active->model.fibers;p++)if(m->accepted.frame.state.material[p].accumulated_plastic_strain!=0)return false;
 return true;
}
void core_structural_frame_vibration_destroy(CoreStructuralFrameVibration *o){if(o){core_structural_plastic_frame_destroy(o->motion.active);core_free(o);}}
CoreStructuralStatus core_structural_frame_vibration_create_preloaded(const CoreStructuralPlasticFrameModel *m,const CoreStructuralFrameMotionSettings *s,const double held_load[27],const double released_load[27],CoreStructuralFrameVibration **out,CoreStructuralDiagnostic *d){
 if(!m||!s||!held_load||!released_load||!out||*out||!m->corotational||m->joints||!isfinite(s->dt_s)||s->dt_s<.0001||s->dt_s>.002||!isfinite(s->alpha_m_per_s)||s->alpha_m_per_s<0||s->alpha_m_per_s>40||!s->maximum_ticks||s->maximum_ticks>8000||s->maximum_ticks*s->dt_s>8)return invalid(d,"Elastic intact corotational pull/release requires no joints, dt .0001.. .002, passive alpha0..40 and <=8000 ticks/8s");
 for(size_t e=0;e<8;e++)if(!isfinite(s->density_kg_m3[e])||(e<m->members?(s->density_kg_m3[e]<=0||s->density_kg_m3[e]>1e5):s->density_kg_m3[e]!=0))return invalid(d,"Positive bounded density per active member required");
 for(size_t i=0;i<9;i++)if(!isfinite(s->added_mass_kg[i])||s->added_mass_kg[i]<0||s->added_mass_kg[i]>1e5||(i>=m->nodes&&s->added_mass_kg[i]!=0))return invalid(d,"Invalid vibration added nodal mass");
 CoreStructuralFrameVibration *o=core_calloc(1,sizeof(*o));if(!o)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Vibration allocation");o->motion.model.frame=*m;o->motion.settings=*s;o->motion.direct_frame=true;
 CoreStructuralStatus status=core_structural_plastic_frame_create(m,&o->motion.active,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 bool held=false,released=false;for(size_t i=0;i<27;i++){
  if(!isfinite(held_load[i])||!isfinite(released_load[i])||!isfinite(held_load[i]+released_load[i])||(i>=3*m->nodes&&(held_load[i]!=0||released_load[i]!=0))){status=invalid(d,"Finite held/released loads on model nodes required");goto done;}
  held=held||held_load[i]!=0;released=released||released_load[i]!=0;
 }
 CoreStructuralPlasticFrameTarget seed={0};
 if(held){
  memcpy(seed.load,held_load,sizeof(seed.load));status=core_structural_plastic_frame_step(o->motion.active,0,&seed,64,NULL,NULL,&o->motion.accepted.frame,d);if(status!=CORE_STRUCTURAL_OK)goto done;
  if(!elastic(&o->motion)){status=invalid(d,"Vibration held equilibrium must remain elastic");goto done;}
 }
 if(!held||released){
  /* Preserve the original zero-preload command and its signed zeros exactly. */
  if(!held)memcpy(seed.load,released_load,sizeof(seed.load));else for(size_t i=0;i<27;i++)seed.load[i]=held_load[i]+released_load[i];
  status=core_structural_plastic_frame_step(o->motion.active,o->motion.accepted.frame.state.step,&seed,64,NULL,NULL,&o->motion.accepted.frame,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 }
 if(!elastic(&o->motion)){status=invalid(d,"Vibration pull/release seed must remain elastic");goto done;}
 /* The integrator consumes model.load * accepted_factor. Only the fixed dead
  * load survives initialization and every tick; the seed perturbation is gone. */
 if(held)memcpy(o->motion.model.load,held_load,sizeof(o->motion.model.load));o->motion.accepted.frame.accepted_factor=held?1:0;
 status=cs_motion_initialize(&o->motion,NULL,NULL,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 *out=o;o=NULL;
 done:core_structural_frame_vibration_destroy(o);return status;
}
CoreStructuralStatus core_structural_frame_vibration_create(const CoreStructuralPlasticFrameModel *m,const CoreStructuralFrameMotionSettings *s,const double initial_load[27],CoreStructuralFrameVibration **out,CoreStructuralDiagnostic *d){
 const double held[27]={0};return core_structural_frame_vibration_create_preloaded(m,s,held,initial_load,out,d);
}
CoreStructuralStatus core_structural_frame_vibration_read(const CoreStructuralFrameVibration *o,CoreStructuralFrameMotionState *out,CoreStructuralDiagnostic *d){if(!o||!out)return invalid(d,"Missing vibration owner/output");*out=o->motion.accepted;return CORE_STRUCTURAL_OK;}
static CoreStructuralStatus step(CoreStructuralFrameVibration *o,uint64_t tick,const double *additional,CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralFrameMotionState *out,CoreStructuralDiagnostic *d){
 if(!o||!out||o->busy||tick!=o->motion.accepted.tick||tick>=o->motion.settings.maximum_ticks)return invalid(d,"Invalid/stale/exhausted/reentrant vibration tick");
 if(!additional)for(size_t i=0;i<27;i++)if(o->motion.accepted.frame.state.applied[i]!=o->motion.model.load[i]*o->motion.accepted.frame.accepted_factor)return invalid(d,"Use forced endpoint stepping while an additional force is active");
 double total[27]={0};if(additional)for(size_t i=0;i<27;i++){
  if(!isfinite(additional[i])||(i>=3*o->motion.active->model.nodes&&additional[i]!=0))return invalid(d,"Finite additional endpoint loads on active nodes required");
  total[i]=o->motion.model.load[i]*o->motion.accepted.frame.accepted_factor+additional[i];
  if(!isfinite(total[i]))return invalid(d,"Combined endpoint load overflow");
 }
 o->busy=true;CoreStructuralFrameVibration *v=core_calloc(1,sizeof(*v));CoreStructuralStatus status=CORE_STRUCTURAL_OK;
 if(!v){status=cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Vibration candidate allocation");goto done;}*v=*o;v->motion.active=NULL;
 status=core_structural_plastic_frame_clone(o->motion.active,&v->motion.active,cb,ctx,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 status=additional?cs_motion_integrate_forced(&v->motion,total,cb,ctx,d):cs_motion_integrate(&v->motion,cb,ctx,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 if(!elastic(&v->motion)){status=invalid(d,"Vibration candidate yielded; elastic pull/release scope exceeded");goto done;}
 if(cs_fiber_cancel(cb,ctx,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}
 {CoreStructuralPlasticFrame *old=o->motion.active;*o=*v;v->motion.active=old;o->busy=false;*out=o->motion.accepted;}
 done:core_structural_frame_vibration_destroy(v);o->busy=false;return status;
}

CoreStructuralStatus core_structural_frame_vibration_step(CoreStructuralFrameVibration *o,uint64_t tick,CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralFrameMotionState *out,CoreStructuralDiagnostic *d){return step(o,tick,NULL,cb,ctx,out,d);}
CoreStructuralStatus core_structural_frame_vibration_step_forced(CoreStructuralFrameVibration *o,uint64_t tick,const double additional[27],CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralFrameMotionState *out,CoreStructuralDiagnostic *d){
 if(!additional)return invalid(d,"Additional endpoint force vector required");return step(o,tick,additional,cb,ctx,out,d);
}
