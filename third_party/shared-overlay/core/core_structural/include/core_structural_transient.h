#ifndef CORE_STRUCTURAL_TRANSIENT_H
#define CORE_STRUCTURAL_TRANSIENT_H
#include "core_structural_dynamic_system.h"
#ifdef __cplusplus
extern "C" {
#endif
#ifndef CORE_STRUCTURAL_TRANSIENT_FREE
#define CORE_STRUCTURAL_TRANSIENT_FREE 256u
#endif
#ifndef CORE_STRUCTURAL_TRANSIENT_FULL
#define CORE_STRUCTURAL_TRANSIENT_FULL 512u
#endif
#define CORE_STRUCTURAL_TRANSIENT_STEPS 1000000u
typedef struct CoreStructuralTransient CoreStructuralTransient;
typedef struct CoreStructuralTransientSettings {
    double dt_s,alpha_m,beta_k;
    uint64_t maximum_steps;
} CoreStructuralTransientSettings;
typedef struct CoreStructuralTransientState {
    uint64_t tick;
    CoreStructuralInitialState physical;
    double load_factor,external_work_j,dissipated_work_j,energy_balance_j;
    /* Above work/energy is the reduced effective-force problem. Physical full
     * energy/work below includes prescribed supports; identical for fixed base. */
    double full_strain_energy_j,full_kinetic_energy_j,applied_work_j,support_work_j;
    double full_dissipated_work_j,support_quadrature_defect_j,full_energy_balance_j;
} CoreStructuralTransientState;
/* Owns an immutable copy of model/operators. Zero fixed supports only. Initial
 * time is origin; time=origin+tick*dt, not accumulated. No wall clock or sampling.
 * Build/replacement failure preserves *owner. Authored u/v use dynamic free order. */
CoreStructuralStatus core_structural_transient_create(const CoreStructuralModel *,const CoreStructuralFrameInertia *,const CoreStructuralTransientSettings *,CoreStructuralInitialKind,double initial_time,double initial_factor,const double *u,const double *v,size_t count,CoreStructuralTransient **owner,CoreStructuralDiagnostic *);
/* Deterministic renderer-free additional force, in dynamic full_order with
 * work-conjugate units. Core zeroes the buffer before each call. Callback must
 * depend only on immutable context/time, fill at most count entries and return
 * finite values. It may be evaluated repeatedly/out of time order. Context must
 * outlive owner; caller binds it to restored checkpoints. No moving supports.
 * Existing authored loads remain multiplied by initial/step load_factor. */
typedef CoreStructuralStatus (*CoreStructuralTransientForce)(const void *context,
    double time_s,double *additional_full_force,size_t count,CoreStructuralDiagnostic *);
CoreStructuralStatus core_structural_transient_create_forced(const CoreStructuralModel *,
    const CoreStructuralFrameInertia *,const CoreStructuralTransientSettings *,
    CoreStructuralInitialKind,double initial_time,double initial_factor,
    const double *u,const double *v,size_t count,CoreStructuralTransientForce,
    const void *context,CoreStructuralTransient **owner,CoreStructuralDiagnostic *);
void core_structural_transient_destroy(CoreStructuralTransient *);
const CoreStructuralDynamicView *core_structural_transient_operators(const CoreStructuralTransient *);
const CoreStructuralTransientState *core_structural_transient_state(const CoreStructuralTransient *);
/* Constant beta=.25,gamma=.5. One attempt only; stale tick, invalid forcing,
 * overflow, exhausted capacity or failed physics leaves every accepted field
 * unchanged. No allocation/iteration-dependent publication during a step. */
CoreStructuralStatus core_structural_transient_step(CoreStructuralTransient *,uint64_t expected_tick,double next_load_factor,CoreStructuralDiagnostic *);
/* Full basis forces: K*u, M*a, C*v, applied f, and their residual. Residual is
 * force of constraints on structure (including exact internal ties); it is NOT
 * an independent per-authored-support decomposition. Homogeneous supports do no
 * work. Arrays use dynamic full_order; joint moments have work-conjugate units. */
typedef struct CoreStructuralTransientForces {
    size_t count;double u[CORE_STRUCTURAL_TRANSIENT_FULL],v[CORE_STRUCTURAL_TRANSIENT_FULL],a[CORE_STRUCTURAL_TRANSIENT_FULL],elastic[CORE_STRUCTURAL_TRANSIENT_FULL],inertial[CORE_STRUCTURAL_TRANSIENT_FULL],damping[CORE_STRUCTURAL_TRANSIENT_FULL],applied[CORE_STRUCTURAL_TRANSIENT_FULL],constraint[CORE_STRUCTURAL_TRANSIENT_FULL];
    double projected_relative_residual;
} CoreStructuralTransientForces;
CoreStructuralStatus core_structural_transient_forces(const CoreStructuralTransient *,CoreStructuralTransientForces *,CoreStructuralDiagnostic *);
/* Raw, unaveraged 2x2 points. Membrane strain/stress; plate curvature/moment and
 * transverse shear strain/resultant. Frame returns elastic local end forces. */
typedef struct CoreStructuralTransientFields {
    size_t count;
    char id[512][96];
    double strain[512][4][3],stress[512][4][3];
    double shear_strain[512][4][2],shear_resultant[512][4][2];
    double frame_local_u[512][6],frame_end_force[512][6];
} CoreStructuralTransientFields;
CoreStructuralStatus core_structural_transient_fields(const CoreStructuralTransient *,CoreStructuralTransientFields *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
