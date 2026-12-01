#include "core_structural_redundant_frame_internal.h"
#include "core_structural_plastic_frame_internal.h"
#include <math.h>
static double peak(const CoreStructuralPlasticFrameResult *r,size_t member,size_t *point){double q=0;*point=2*member*r->state.fibers;for(size_t i=0;i<2*r->state.fibers;i++){size_t p=2*member*r->state.fibers+i;double v=r->state.material[p].accumulated_plastic_strain;if(v>q){q=v;*point=p;}}return q;}
CoreStructuralStatus cs_rf_locate(CoreStructuralPlasticFrame **owner,const double pattern[27],double start,double target,size_t member,double threshold,size_t iterations,CoreStructuralFiberBeamCancel cb,void *ctx,bool *reached,double *event,double *safe,size_t *point,size_t *refinements,CoreStructuralDiagnostic *d){
 *reached=false;*refinements=0;size_t ignored;if(peak(&(*owner)->accepted,member,&ignored)>=threshold)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Connected state already at plastic-strain failure threshold");
 size_t steps=(size_t)fmax(1,ceil(fabs(target-start)*64));if(steps>640)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Plastic event path exceeds640 resolved intervals");double previous=start;
 for(size_t step=1;step<=steps;step++){
  double next=start+(target-start)*(double)step/steps;CoreStructuralPlasticFrame *probe=NULL;CoreStructuralStatus status=cs_rf_clone(*owner,&probe,cb,ctx,d);if(status!=CORE_STRUCTURAL_OK){core_structural_plastic_frame_destroy(probe);return status;}CoreStructuralPlasticFrameResult r;status=cs_rf_load(probe,pattern,next,iterations,cb,ctx,&r,d);if(status!=CORE_STRUCTURAL_OK){core_structural_plastic_frame_destroy(probe);return status;}
  if(peak(&r,member,point)<threshold){core_structural_plastic_frame_destroy(*owner);*owner=probe;previous=next;continue;}
  /* Every bracket probe starts from the SAME committed interval start. */
  CoreStructuralPlasticFrame *winner=probe;double lo=0,hi=1;
  while(fabs(next-previous)*(hi-lo)>1e-7&&*refinements<24){
   double mid=(lo+hi)/2;probe=NULL;status=cs_rf_clone(*owner,&probe,cb,ctx,d);if(status==CORE_STRUCTURAL_OK)status=cs_rf_load(probe,pattern,previous+(next-previous)*mid,iterations,cb,ctx,&r,d);
   if(status!=CORE_STRUCTURAL_OK){core_structural_plastic_frame_destroy(probe);core_structural_plastic_frame_destroy(winner);return status;}
   size_t at;if(peak(&r,member,&at)>=threshold){hi=mid;core_structural_plastic_frame_destroy(winner);winner=probe;}else{lo=mid;core_structural_plastic_frame_destroy(probe);}(*refinements)++;
  }
  *event=previous+(next-previous)*hi;*safe=previous+(next-previous)*lo;peak(&winner->accepted,member,point);core_structural_plastic_frame_destroy(*owner);*owner=winner;*reached=true;return CORE_STRUCTURAL_OK;
 }
 return CORE_STRUCTURAL_OK;
}
