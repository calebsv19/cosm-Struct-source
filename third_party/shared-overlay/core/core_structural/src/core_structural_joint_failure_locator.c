#include "core_structural_joint_failure_internal.h"
#include <math.h>
CoreStructuralStatus cs_jf_load(CoreStructuralPlasticFrame *o,const double pattern[27],double factor,size_t it,CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralPlasticFrameResult *r,CoreStructuralDiagnostic *d){CoreStructuralPlasticFrameTarget t={0};for(size_t i=0;i<27;i++)t.load[i]=pattern[i]*factor;return core_structural_plastic_frame_step(o,o->accepted.state.step,&t,it,cb,ctx,r,d);}
CoreStructuralStatus cs_jf_locate(CoreStructuralPlasticFrame **owner,const CoreStructuralJointFailureModel *m,double start,double target,size_t it,CoreStructuralFiberBeamCancel cb,void *ctx,bool *reached,double *event,double *safe,size_t *refinements,CoreStructuralDiagnostic *d){
 *reached=false;*refinements=0;size_t j=m->failed_joint;if((*owner)->accepted.joint_accumulated_rotation_rad[j]>=m->accumulated_rotation_rad)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Joint already at failure threshold");
 size_t steps=(size_t)fmax(1,ceil(fabs(target-start)*64));if(steps>640)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Joint event path exceeds640 intervals");double previous=start;
 for(size_t step=1;step<=steps;step++){
  double next=start+(target-start)*(double)step/steps;CoreStructuralPlasticFrame *probe=NULL;CoreStructuralPlasticFrameResult r;CoreStructuralStatus status=core_structural_plastic_frame_clone(*owner,&probe,cb,ctx,d);if(status==CORE_STRUCTURAL_OK)status=cs_jf_load(probe,m->load,next,it,cb,ctx,&r,d);if(status!=CORE_STRUCTURAL_OK){core_structural_plastic_frame_destroy(probe);return status;}
  if(r.joint_accumulated_rotation_rad[j]<m->accumulated_rotation_rad){core_structural_plastic_frame_destroy(*owner);*owner=probe;previous=next;continue;}
  CoreStructuralPlasticFrame *winner=probe;double lo=0,hi=1;
  while(fabs(next-previous)*(hi-lo)>1e-7&&*refinements<24){double mid=(lo+hi)/2;probe=NULL;status=core_structural_plastic_frame_clone(*owner,&probe,cb,ctx,d);if(status==CORE_STRUCTURAL_OK)status=cs_jf_load(probe,m->load,previous+(next-previous)*mid,it,cb,ctx,&r,d);if(status!=CORE_STRUCTURAL_OK){core_structural_plastic_frame_destroy(probe);core_structural_plastic_frame_destroy(winner);return status;}if(r.joint_accumulated_rotation_rad[j]>=m->accumulated_rotation_rad){hi=mid;core_structural_plastic_frame_destroy(winner);winner=probe;}else{lo=mid;core_structural_plastic_frame_destroy(probe);}(*refinements)++;}
  *event=previous+(next-previous)*hi;*safe=previous+(next-previous)*lo;core_structural_plastic_frame_destroy(*owner);*owner=winner;*reached=true;return CORE_STRUCTURAL_OK;
 }return CORE_STRUCTURAL_OK;
}
