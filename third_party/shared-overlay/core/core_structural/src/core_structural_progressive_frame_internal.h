#ifndef CS_PROGRESSIVE_FRAME_INTERNAL_H
#define CS_PROGRESSIVE_FRAME_INTERNAL_H
#include "core_structural_progressive_frame.h"
#include "core_structural_frame_motion_internal.h"
struct CoreStructuralProgressiveFrame {
 CoreStructuralProgressiveFrameModel model;
 CoreStructuralFrameMotion response;
 CoreStructuralProgressiveFrameState accepted;bool busy;
};
CoreStructuralStatus cs_pg_release(CoreStructuralProgressiveFrame *,size_t,double,CoreStructuralFiberBeamCancel,void *,CoreStructuralDiagnostic *);
void cs_pg_publish(CoreStructuralProgressiveFrame *);
#endif
