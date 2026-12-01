#ifndef CORE_STRUCTURAL_FRAME_MOTION_H
#define CORE_STRUCTURAL_FRAME_MOTION_H
#include "core_structural_redundant_frame.h"
#ifdef __cplusplus
extern "C" {
#endif
/* One strain-triggered cut, then constant event load. Bounded corotational or small-displacement
 * nonlinear Newmark beta=.25,gamma=.5 with surviving trial/commit plasticity.
 * Zero velocity at cut; removed mass/elastic energy leave without an impulse.
 * Small-displacement uses consistent Euler-Bernoulli mass; corotational uses
 * reference-diagonal end translation/Hermite+section rotational inertia.
 * Optional nodal translation masses;
 * C=alpha*M. No other member can fail. No detached-body/collapse dynamics. */
typedef struct CoreStructuralFrameMotionSettings {
 double dt_s,alpha_m_per_s,density_kg_m3[8],added_mass_kg[9];
 uint64_t maximum_ticks;
} CoreStructuralFrameMotionSettings;
typedef struct CoreStructuralFrameMotionState {
 CoreStructuralPlasticFrameResult frame;
 uint64_t tick;
 double time_s,velocity[27],acceleration[27],inertial[27],damping[27];
 double kinetic_j,damping_work_j,external_work_j,energy_balance_j;
 double removed_elastic_j,initial_internal_work_j;
} CoreStructuralFrameMotionState;
typedef struct CoreStructuralFrameMotion CoreStructuralFrameMotion;
CoreStructuralStatus core_structural_frame_motion_create(const CoreStructuralRedundantFrameModel *,const CoreStructuralFrameMotionSettings *,CoreStructuralFrameMotion **,CoreStructuralDiagnostic *);
void core_structural_frame_motion_destroy(CoreStructuralFrameMotion *);
CoreStructuralStatus core_structural_frame_motion_read(const CoreStructuralFrameMotion *,CoreStructuralFrameMotionState *,CoreStructuralDiagnostic *);
/* Before cut only. Follow proportional static path to first resolved q crossing;
 * freeze at actual event factor, discard target overshoot. One atomic publish. */
CoreStructuralStatus core_structural_frame_motion_load(CoreStructuralFrameMotion *,uint64_t,double,CoreStructuralFiberBeamCancel,void *,CoreStructuralFrameMotionState *,CoreStructuralDiagnostic *);
/* After cut only. One fixed physical timestep. Stale/cancel/invalid/solve/energy
 * refusal leaves all topology, kinematics, histories and caller output intact.
 * External synchronization; callback may read but must not mutate owner. */
CoreStructuralStatus core_structural_frame_motion_step(CoreStructuralFrameMotion *,uint64_t,CoreStructuralFiberBeamCancel,void *,CoreStructuralFrameMotionState *,CoreStructuralDiagnostic *);
/* Intact elastic corotational static pull followed by unforced vibration.
 * No joints or initial velocity. Uses the existing reference-diagonal inertia,
 * C=alpha*M and average-acceleration Newmark. Initial load is removed at tick0;
 * create solves its static seed first. Any seed/candidate plasticity refuses.
 * The legacy path has no forcing; the additive endpoint interface below is
 * elastic only. No plastic vibration or collapse dynamics. */
typedef struct CoreStructuralFrameVibration CoreStructuralFrameVibration;
CoreStructuralStatus core_structural_frame_vibration_create(const CoreStructuralPlasticFrameModel *,const CoreStructuralFrameMotionSettings *,const double initial_load[27],CoreStructuralFrameVibration **,CoreStructuralDiagnostic *);
/* Establish held equilibrium, then held+released elastic static seed. At tick0
 * release only the second vector. Held global dead loads are copied, remain
 * constant and contribute work/energy accounting throughout motion. Initial
 * velocity stays zero. Construction is atomic, including unstable held loads.
 * Zero held load retains the original constructor's state/history semantics. */
CoreStructuralStatus core_structural_frame_vibration_create_preloaded(const CoreStructuralPlasticFrameModel *,const CoreStructuralFrameMotionSettings *,const double held_load[27],const double released_load[27],CoreStructuralFrameVibration **,CoreStructuralDiagnostic *);
void core_structural_frame_vibration_destroy(CoreStructuralFrameVibration *);
CoreStructuralStatus core_structural_frame_vibration_read(const CoreStructuralFrameVibration *,CoreStructuralFrameMotionState *,CoreStructuralDiagnostic *);
/* Atomic accepted-state/point-history publication, stale/cancel/refusal safe. */
CoreStructuralStatus core_structural_frame_vibration_step(CoreStructuralFrameVibration *,uint64_t,CoreStructuralFiberBeamCancel,void *,CoreStructuralFrameMotionState *,CoreStructuralDiagnostic *);
/* Additional global force at the next tick endpoint, added to immutable held
 * dead load. Initial additional force is zero; subsequent force history is
 * caller-owned. Work uses previous/next accepted force endpoints. No follower
 * forces, independent preload update or arbitrary initial-state import.
 * Validation/cancel/yield/solve refusal leaves state, material and output intact.
 * Use this entry throughout a forced history, including zero-force ring-down;
 * legacy step remains the constant-held-load path. */
CoreStructuralStatus core_structural_frame_vibration_step_forced(CoreStructuralFrameVibration *,uint64_t,const double [27],CoreStructuralFiberBeamCancel,void *,CoreStructuralFrameMotionState *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
