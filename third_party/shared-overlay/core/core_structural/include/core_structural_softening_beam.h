#ifndef CORE_STRUCTURAL_SOFTENING_BEAM_H
#define CORE_STRUCTURAL_SOFTENING_BEAM_H
#include "core_structural_softening.h"
#ifdef __cplusplus
extern "C" {
#endif
/* One uniform Euler-Bernoulli bending band, two Gauss sections, <=16 fibers.
 * End v=0, rotations +/-4*sag/L imposed; base ux=0, tip ux free (N=0).
 * Whole length is the physical damage band, not a freely chosen mesh length. */
typedef struct CoreStructuralSofteningBeamModel {
    double length_m;
    /* Optional symmetric section cut at first-fiber damage (0 disables).
     * Trigger is located analytically, before any overshoot is evaluated. */
    double separation_damage;
    size_t fibers;
    double y_m[16],area_m2[16];
    CoreStructuralSofteningMaterial material[16];
} CoreStructuralSofteningBeamModel;
typedef struct CoreStructuralSofteningBeamResult {
    uint64_t step;
    size_t fibers,iterations;
    double sag_m,axial_strain,curvature_per_m,displacement[6],reaction[6];
    double moment_nm,axial_force_n,residual_n,axial_tangent_n;
    double elastic_energy_j,hardening_energy_j,plastic_dissipation_j,damage_dissipation_j,work_j;
    double peak_damage,peak_moment_nm;
    bool separated; /* terminal, disconnected halves; reset requires new owner */
    double separation_sag_m,separation_moment_nm,separation_dissipation_j;
    CoreStructuralSofteningState material[32]; /* oriented strains/stresses */
} CoreStructuralSofteningBeamResult;
typedef struct CoreStructuralSofteningBeam CoreStructuralSofteningBeam;
typedef bool (*CoreStructuralSofteningBeamCancel)(void *);
CoreStructuralStatus core_structural_softening_beam_create(const CoreStructuralSofteningBeamModel *,CoreStructuralSofteningBeam **,CoreStructuralDiagnostic *);
void core_structural_softening_beam_destroy(CoreStructuralSofteningBeam *);
CoreStructuralStatus core_structural_softening_beam_read(const CoreStructuralSofteningBeam *,CoreStructuralSofteningBeamResult *,CoreStructuralDiagnostic *);
/* All point trials share accepted increment start. Positive free axial tangent
 * and converged N=0 required even on the descending controlled-moment branch.
 * Private clone commits and result publish together. 1..32 Newton evaluations,
 * <=16 backtracks; no hidden substeps. Every refusal/cancel preserves all state
 * and caller output. Callback may read, never mutate/destroy owner. */
CoreStructuralStatus core_structural_softening_beam_step(CoreStructuralSofteningBeam *,uint64_t,double sag_m,size_t,CoreStructuralSofteningBeamCancel,void *,CoreStructuralSofteningBeamResult *,CoreStructuralDiagnostic *);
/* Find zero-moment unloading equilibrium without healing (release rotations).
 * Refuses if the unloading leg hits reverse yield or loses axial stiffness. */
CoreStructuralStatus core_structural_softening_beam_unload(CoreStructuralSofteningBeam *,uint64_t,CoreStructuralSofteningBeamCancel,void *,CoreStructuralSofteningBeamResult *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
