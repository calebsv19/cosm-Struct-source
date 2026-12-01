#include "core_structural_plastic_frame_internal.h"
CoreStructuralStatus core_structural_plastic_frame_clone(const CoreStructuralPlasticFrame *source,CoreStructuralPlasticFrame **out,CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralDiagnostic *d){
 if(!source||source->busy||!out||*out)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Clone needs nonbusy source and empty destination");CoreStructuralPlasticFrame *v=NULL;CoreStructuralStatus status=core_structural_plastic_frame_create(&source->model,&v,d);if(status!=CORE_STRUCTURAL_OK)return status;
 for(size_t p=0;p<2*source->model.members*source->model.fibers;p++){if(cs_fiber_cancel(cb,ctx,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}CoreStructuralUniaxialSnapshot s;status=core_structural_uniaxial_snapshot(source->points[p],&s,d);if(status==CORE_STRUCTURAL_OK)status=core_structural_uniaxial_restore(v->points[p],&s,d);if(status!=CORE_STRUCTURAL_OK)goto done;}
 for(size_t j=0;j<source->model.joints;j++)if(source->joint_points[j]){if(cs_fiber_cancel(cb,ctx,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}CoreStructuralUniaxialSnapshot s;status=core_structural_uniaxial_snapshot(source->joint_points[j],&s,d);if(status==CORE_STRUCTURAL_OK)status=core_structural_uniaxial_restore(v->joint_points[j],&s,d);if(status!=CORE_STRUCTURAL_OK)goto done;}
 if(cs_fiber_cancel(cb,ctx,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}v->accepted=source->accepted;*out=v;v=NULL;
 done:core_structural_plastic_frame_destroy(v);return status;
}
