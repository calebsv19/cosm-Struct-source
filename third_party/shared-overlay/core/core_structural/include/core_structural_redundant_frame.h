#ifndef CORE_STRUCTURAL_REDUNDANT_FRAME_H
#define CORE_STRUCTURAL_REDUNDANT_FRAME_H
#include "core_structural_plastic_frame.h"
#ifdef __cplusplus
extern "C" {
#endif
/* One authored member-loss event under proportional dead loads. No fracture
 * calibration, softening, motion, thermal loading or cascading failures. */
typedef struct CoreStructuralRedundantFrameModel {
 CoreStructuralPlasticFrameModel frame;
 double load[27],failure_factor;size_t failed_member;
 /* >0 selects accumulated plastic strain; factor must then be0. */
 double failure_plastic_strain;
} CoreStructuralRedundantFrameModel;
typedef struct CoreStructuralRedundantFrame CoreStructuralRedundantFrame;
CoreStructuralStatus core_structural_redundant_frame_create(const CoreStructuralRedundantFrameModel *,CoreStructuralRedundantFrame **,CoreStructuralDiagnostic *);
void core_structural_redundant_frame_destroy(CoreStructuralRedundantFrame *);
CoreStructuralStatus core_structural_redundant_frame_read(const CoreStructuralRedundantFrame *,CoreStructuralPlasticFrameResult *,CoreStructuralDiagnostic *);
/* 0<=factor<=10. Strain criterion follows the command path in bounded
 * factor intervals <=1/64 (at most640), then brackets the first resolved
 * crossing to <=1e-7 factor width (24 refinements). Not a guarantee against
 * sub-grid nonmonotone excursions in arbitrary graphs.
 * Privately locate the selected event, remove that member,
 * retain every survivor point history, solve at the SAME load, then advance to
 * requested factor. No partial publication if any solve/cancel fails. Active
 * topology must remain connected, supported and positive definite. Original
 * member IDs/point slots remain stable; failed material fields are archived
 * pre-removal history, excluded from force/stiffness. Reset via a new owner. */
CoreStructuralStatus core_structural_redundant_frame_step(CoreStructuralRedundantFrame *,uint64_t,double,size_t,CoreStructuralFiberBeamCancel,void *,CoreStructuralPlasticFrameResult *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
