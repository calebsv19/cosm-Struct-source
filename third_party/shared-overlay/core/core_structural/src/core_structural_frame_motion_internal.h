#ifndef CS_FRAME_MOTION_INTERNAL_H
#define CS_FRAME_MOTION_INTERNAL_H
#include "core_structural_frame_motion.h"
#include "core_structural_plastic_frame_internal.h"
#include "core_structural_redundant_frame_internal.h"
struct CoreStructuralFrameMotion {
 CoreStructuralRedundantFrameModel model;CoreStructuralFrameMotionSettings settings;
 CoreStructuralPlasticFrame *active;CoreStructuralFrameMotionState accepted;
 double mass[27][27];bool busy,direct_frame;
};
struct CoreStructuralFrameVibration {CoreStructuralFrameMotion motion;bool busy;};
CoreStructuralStatus cs_motion_initialize(CoreStructuralFrameMotion *,CoreStructuralFiberBeamCancel,void *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_motion_integrate(CoreStructuralFrameMotion *,CoreStructuralFiberBeamCancel,void *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_motion_integrate_forced(CoreStructuralFrameMotion *,const double [27],CoreStructuralFiberBeamCancel,void *,CoreStructuralDiagnostic *);
#endif
