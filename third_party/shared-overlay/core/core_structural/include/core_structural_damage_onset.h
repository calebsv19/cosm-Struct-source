#ifndef CORE_STRUCTURAL_DAMAGE_ONSET_H
#define CORE_STRUCTURAL_DAMAGE_ONSET_H
#include "core_structural_plastic_frame.h"
#ifdef __cplusplus
extern "C" {
#endif
/* A prescribed uniaxial accumulated-plastic-strain initiation indicator.
 * No stiffness degradation, fracture, element removal or multiaxial calibration.
 * Event localization is qualified for proportional monotonic cantilever loading.
 * fraction brackets the first sampled crossing along this increment to1e-7;
 * every probe starts from the same committed history. Returned frame is the
 * upper crossing bracket; its material history and event publish atomically. */
typedef struct CoreStructuralDamageOnset {
 bool reached;size_t point,refinements;
 double safe_fraction,event_fraction,accumulated_plastic_strain,threshold;
} CoreStructuralDamageOnset;
CoreStructuralStatus core_structural_plastic_frame_step_onset(
 CoreStructuralPlasticFrame *,uint64_t,const CoreStructuralPlasticFrameTarget *,
 double,size_t,CoreStructuralFiberBeamCancel,void *,
 CoreStructuralPlasticFrameResult *,CoreStructuralDamageOnset *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
