#ifndef CS_JOINT_FAILURE_INTERNAL_H
#define CS_JOINT_FAILURE_INTERNAL_H
#include "core_structural_joint_failure.h"
#include "core_structural_plastic_frame_internal.h"
CoreStructuralStatus cs_jf_load(CoreStructuralPlasticFrame *,const double [27],double,size_t,CoreStructuralFiberBeamCancel,void *,CoreStructuralPlasticFrameResult *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_jf_locate(CoreStructuralPlasticFrame **,const CoreStructuralJointFailureModel *,double,double,size_t,CoreStructuralFiberBeamCancel,void *,bool *,double *,double *,size_t *,CoreStructuralDiagnostic *);
#endif
