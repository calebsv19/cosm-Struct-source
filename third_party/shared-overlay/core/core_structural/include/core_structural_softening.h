#ifndef CORE_STRUCTURAL_SOFTENING_H
#define CORE_STRUCTURAL_SOFTENING_H
#include "core_structural.h"
#ifdef __cplusplus
extern "C" {
#endif
#define CORE_STRUCTURAL_SOFTENING_CHECKPOINT_BYTES 152u
/* Separate tension-only, strain-controlled material law. Not wired into frame
 * equilibrium. Positive monotonic plastic history to q0, then frozen plastic
 * strain and irreversible scalar damage with secant unload/reload. */
typedef struct CoreStructuralSoftening CoreStructuralSoftening;
typedef struct CoreStructuralSofteningMaterial {
    double youngs_modulus_pa, yield_stress_pa, hardening_modulus_pa;
    double initiation_plastic_strain, fracture_energy_j_m2, band_length_m;
} CoreStructuralSofteningMaterial;
typedef struct CoreStructuralSofteningState {
    uint64_t step;
    double strain, maximum_strain, plastic_strain, damage, stress_pa;
    double elastic_energy_j_m3, hardening_energy_j_m3;
    double plastic_dissipation_j_m3, damage_dissipation_j_m3, work_j_m3;
} CoreStructuralSofteningState;
typedef struct CoreStructuralSofteningSnapshot {
    uint32_t schema, law; /* schema1; law1 tensile coupon, law2 oriented bending unload */
    CoreStructuralSofteningMaterial material;
    CoreStructuralSofteningState state;
} CoreStructuralSofteningSnapshot;
typedef struct CoreStructuralSofteningTrial {
    const CoreStructuralSoftening *owner;
    uint64_t generation;
    CoreStructuralSofteningState state;
    double tangent_pa;
} CoreStructuralSofteningTrial;
/* ef=q0+2G/(h*s0) must exceed e0=q0+s0/E and be <=0.01.
 * Refuses local snap-back, unsupported compression/closure and overshoot of ef.
 * All refusals preserve caller outputs and owner. No thermal/rate/fatigue law. */
CoreStructuralStatus core_structural_softening_create(const CoreStructuralSofteningMaterial *,CoreStructuralSoftening **,CoreStructuralDiagnostic *);
/* Law2 adds elastic signed unloading up to reverse effective yield, with no
 * reverse plasticity or healing. Separate law identity; law1 is unchanged. */
CoreStructuralStatus core_structural_softening_create_bending(const CoreStructuralSofteningMaterial *,CoreStructuralSoftening **,CoreStructuralDiagnostic *);
void core_structural_softening_destroy(CoreStructuralSoftening *);
CoreStructuralStatus core_structural_softening_trial(const CoreStructuralSoftening *,double,CoreStructuralSofteningTrial *,CoreStructuralDiagnostic *);
CoreStructuralStatus core_structural_softening_commit(CoreStructuralSoftening *,const CoreStructuralSofteningTrial *,CoreStructuralDiagnostic *);
CoreStructuralStatus core_structural_softening_snapshot(const CoreStructuralSoftening *,CoreStructuralSofteningSnapshot *,CoreStructuralDiagnostic *);
CoreStructuralStatus core_structural_softening_restore(CoreStructuralSoftening *,const CoreStructuralSofteningSnapshot *,CoreStructuralDiagnostic *);
CoreStructuralStatus core_structural_softening_encode(const CoreStructuralSofteningSnapshot *,unsigned char *,size_t,CoreStructuralDiagnostic *);
CoreStructuralStatus core_structural_softening_decode(const unsigned char *,size_t,CoreStructuralSofteningSnapshot *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
