#ifndef CORE_STRUCTURAL_PROGRESSIVE_FRAME_H
#define CORE_STRUCTURAL_PROGRESSIVE_FRAME_H
#include "core_structural_frame_motion.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Bounded small-displacement dynamic frame: one quasi-static primary joint
 * release and at most one designated secondary joint release during motion.
 * Rotational releases retain translations; no arbitrary cascade/contact. */
typedef struct CoreStructuralProgressiveFrameModel {
 CoreStructuralPlasticFrameModel frame;double load[27];
 size_t primary_joint;double primary_rotation_rad;
 bool secondary_enabled;size_t secondary_joint;double secondary_rotation_rad;
} CoreStructuralProgressiveFrameModel;
typedef struct CoreStructuralProgressiveEvent {
 size_t joint;uint64_t tick;double time_s,load_factor;
 double threshold_rad,sampled_rotation_rad,removed_elastic_j;
 double pre_moment_nm[8],post_moment_nm[8];
} CoreStructuralProgressiveEvent;
typedef struct CoreStructuralProgressiveFrameState {
 CoreStructuralFrameMotionState motion;
 size_t events;CoreStructuralProgressiveEvent event[2];
} CoreStructuralProgressiveFrameState;
typedef struct CoreStructuralProgressiveFrame CoreStructuralProgressiveFrame;
CoreStructuralStatus core_structural_progressive_frame_create(const CoreStructuralProgressiveFrameModel *,const CoreStructuralFrameMotionSettings *,CoreStructuralProgressiveFrame **,CoreStructuralDiagnostic *);
void core_structural_progressive_frame_destroy(CoreStructuralProgressiveFrame *);
CoreStructuralStatus core_structural_progressive_frame_read(const CoreStructuralProgressiveFrame *,CoreStructuralProgressiveFrameState *,CoreStructuralDiagnostic *);
/* Before primary release only. Freeze actual crossing load and discard overshoot.
 * Pose stays unchanged; first release starts with zero velocity. */
CoreStructuralStatus core_structural_progressive_frame_load(CoreStructuralProgressiveFrame *,uint64_t,double,CoreStructuralFiberBeamCancel,void *,CoreStructuralProgressiveFrameState *,CoreStructuralDiagnostic *);
/* Fixed dt, secondary event at first resolved crossing tick; pose/velocity
 * continuous, acceleration re-equilibrated. All history/topology/energy state
 * and caller output survive cancellation/refusal unchanged. External sync. */
CoreStructuralStatus core_structural_progressive_frame_step(CoreStructuralProgressiveFrame *,uint64_t,CoreStructuralFiberBeamCancel,void *,CoreStructuralProgressiveFrameState *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
