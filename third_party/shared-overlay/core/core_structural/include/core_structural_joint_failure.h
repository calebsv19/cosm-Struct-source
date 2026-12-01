#ifndef CORE_STRUCTURAL_JOINT_FAILURE_H
#define CORE_STRUCTURAL_JOINT_FAILURE_H
#include "core_structural_plastic_frame.h"
#ifdef __cplusplus
extern "C" {
#endif
/* One designated yielding rotational joint: accumulated rotation trigger,
 * moment-only release, unchanged translations and same-load static equilibrium.
 * No cascading events, contact, time integration or full joint separation. */
typedef struct CoreStructuralJointFailureModel {
 CoreStructuralPlasticFrameModel frame;double load[27];size_t failed_joint;
 double accumulated_rotation_rad;
} CoreStructuralJointFailureModel;
typedef struct CoreStructuralJointFailure CoreStructuralJointFailure;
CoreStructuralStatus core_structural_joint_failure_create(const CoreStructuralJointFailureModel *,CoreStructuralJointFailure **,CoreStructuralDiagnostic *);
void core_structural_joint_failure_destroy(CoreStructuralJointFailure *);
CoreStructuralStatus core_structural_joint_failure_read(const CoreStructuralJointFailure *,CoreStructuralPlasticFrameResult *,CoreStructuralDiagnostic *);
/* Atomic command incl path/event location, release and survivor continuation.
 * Factor0..10; intervals<=1/64, <=640; first crossing refined to1e-7 factor.
 * Refusal/cancel preserves owner and caller output. Failed history archived. */
CoreStructuralStatus core_structural_joint_failure_step(CoreStructuralJointFailure *,uint64_t,double,size_t,CoreStructuralFiberBeamCancel,void *,CoreStructuralPlasticFrameResult *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
