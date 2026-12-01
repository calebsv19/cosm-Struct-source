#include "core_structural_damage_onset.h"
#include "core_structural_plastic_frame_internal.h"
#include <math.h>
#include <string.h>
static double peak(const CoreStructuralPlasticFrameResult *r,size_t *at){double q=0;*at=0;for(size_t p=0;p<2*r->state.elements*r->state.fibers;p++)if(r->state.material[p].accumulated_plastic_strain>q){q=r->state.material[p].accumulated_plastic_strain;*at=p;}return q;}
static CoreStructuralStatus clone(const CoreStructuralPlasticFrame *o,CoreStructuralPlasticFrame **out,CoreStructuralFiberBeamCancel cancel,void *context,CoreStructuralDiagnostic *d){
 CoreStructuralStatus status=core_structural_plastic_frame_create(&o->model,out,d);if(status!=CORE_STRUCTURAL_OK)return status;
 for(size_t p=0;p<2*o->model.members*o->model.fibers;p++){
  if(cs_fiber_cancel(cancel,context,d)){status=CORE_STRUCTURAL_CANCELLED;break;}CoreStructuralUniaxialSnapshot snapshot;status=core_structural_uniaxial_snapshot(o->points[p],&snapshot,d);if(status!=CORE_STRUCTURAL_OK)break;status=core_structural_uniaxial_restore((*out)->points[p],&snapshot,d);if(status!=CORE_STRUCTURAL_OK)break;
 }
 if(status!=CORE_STRUCTURAL_OK){core_structural_plastic_frame_destroy(*out);*out=NULL;}else (*out)->accepted=o->accepted;return status;
}
CoreStructuralStatus core_structural_plastic_frame_step_onset(CoreStructuralPlasticFrame *o,uint64_t expected,const CoreStructuralPlasticFrameTarget *target,double threshold,size_t iterations,CoreStructuralFiberBeamCancel cancel,void *context,CoreStructuralPlasticFrameResult *out,CoreStructuralDamageOnset *event,CoreStructuralDiagnostic *d){
 if(!o||!target||!out||!event||o->busy||expected!=o->accepted.state.step||!isfinite(threshold)||threshold<=0||threshold>.01||!iterations||iterations>64)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid sampled onset step/threshold");
 /* This locator is deliberately restricted to monotonic tip loading of a
  * horizontal cantilever chain. It does not claim first-event localization
  * for arbitrary redistribution or nonproportional histories. */
 bool admissible=o->model.nodes==o->model.members+1;size_t tip=3*(o->model.nodes-1)+1;
 for(size_t i=0;i<o->model.nodes;i++){admissible=admissible&&o->model.y_m[i]==o->model.y_m[0]&&(!i||o->model.x_m[i]>o->model.x_m[i-1]);for(unsigned k=0;k<3;k++)admissible=admissible&&(o->model.fixed[3*i+k]==(i==0));}
 for(size_t e=0;e<o->model.members;e++)admissible=admissible&&o->model.member[e].node_a==e&&o->model.member[e].node_b==e+1;
 for(size_t i=0;i<27;i++)admissible=admissible&&target->displacement[i]==0&&(i==tip||(target->load[i]==0&&o->accepted.state.applied[i]==0));
 admissible=admissible&&target->load[tip]<=o->accepted.state.applied[tip]&&target->load[tip]<=0;
 if(!admissible)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Onset locator requires monotonic downward tip loading of a horizontal fixed-base cantilever chain");
 size_t at;double old=peak(&o->accepted,&at);if(old>=threshold)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Initiation already reached; reset required");
 CoreStructuralPlasticFrame *winner=NULL,*probe=NULL;CoreStructuralPlasticFrameResult accepted;CoreStructuralDamageOnset result;memset(&result,0,sizeof(result));result.threshold=threshold;result.safe_fraction=result.event_fraction=1;o->busy=true;
 CoreStructuralStatus status=clone(o,&winner,cancel,context,d);if(status!=CORE_STRUCTURAL_OK)goto done;status=core_structural_plastic_frame_step(winner,expected,target,iterations,cancel,context,&accepted,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 double q=peak(&accepted,&at);if(q>=threshold){
  double lo=0,hi=1;result.reached=true;
  while(hi-lo>1e-7&&result.refinements<24){
   double t=(lo+hi)/2;CoreStructuralPlasticFrameTarget part={0};for(size_t i=0;i<3*o->model.nodes;i++){part.load[i]=o->accepted.state.applied[i]+t*(target->load[i]-o->accepted.state.applied[i]);if(o->model.fixed[i])part.displacement[i]=o->accepted.state.displacement[i]+t*(target->displacement[i]-o->accepted.state.displacement[i]);}
   status=clone(o,&probe,cancel,context,d);if(status!=CORE_STRUCTURAL_OK)goto done;CoreStructuralPlasticFrameResult frame;status=core_structural_plastic_frame_step(probe,expected,&part,iterations,cancel,context,&frame,d);if(status!=CORE_STRUCTURAL_OK)goto done;size_t point;double value=peak(&frame,&point);if(value>=threshold){hi=t;core_structural_plastic_frame_destroy(winner);winner=probe;probe=NULL;accepted=frame;q=value;at=point;}else{lo=t;core_structural_plastic_frame_destroy(probe);probe=NULL;}result.refinements++;
  }
  result.safe_fraction=lo;result.event_fraction=hi;
 }
 result.point=at;result.accumulated_plastic_strain=q;if(cs_fiber_cancel(cancel,context,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}
 /* Swap only after all private global solves/probes succeed. */
 for(size_t p=0;p<2*o->model.members*o->model.fibers;p++){CoreStructuralUniaxial *oldpoint=o->points[p];o->points[p]=winner->points[p];winner->points[p]=oldpoint;}o->accepted=accepted;*out=accepted;*event=result;status=cs_diagnostic(d,CORE_STRUCTURAL_OK,NULL,result.reached?"Stopped at sampled damage initiation bracket":"Accepted below sampled initiation");
 done:core_structural_plastic_frame_destroy(probe);core_structural_plastic_frame_destroy(winner);o->busy=false;return status;
}
