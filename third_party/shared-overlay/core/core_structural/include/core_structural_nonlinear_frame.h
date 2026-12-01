#ifndef CORE_STRUCTURAL_NONLINEAR_FRAME_H
#define CORE_STRUCTURAL_NONLINEAR_FRAME_H
#include "core_structural_loaded_frame.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct CoreStructuralNonlinearFrame CoreStructuralNonlinearFrame;
/* Opt-in controls only tighten the existing local time test. Zero maximum step
 * leaves the legacy adaptive policy intact. Trial budget controls work, not
 * force/pivot/energy tolerances. Defaults: {1,0,1023,12}. A zero depth selects12. */
typedef struct CoreStructuralNonlinearAccuracy {
 double time_tolerance_scale,maximum_substep_s;
 size_t maximum_trials;
 unsigned maximum_bisections;
} CoreStructuralNonlinearAccuracy;
typedef struct CoreStructuralNonlinearAccuracyReport {
 uint64_t trials,time_refinements,work_refinements,switch_refinements,ceiling_refinements,event_leaf_steps;
 double minimum_accepted_step_s,maximum_accepted_step_s,maximum_accepted_time_ratio;
 uint64_t rk_stage_evaluations,stage_switch_refinements; /* appended diagnostics */
 uint64_t root_localizations,root_probes;
 double maximum_root_width_s,last_root_lower_s,last_root_upper_s;
} CoreStructuralNonlinearAccuracyReport;
typedef enum CoreStructuralNonlinearIntegrator {
 CORE_STRUCTURAL_NONLINEAR_NEWMARK=0,
 CORE_STRUCTURAL_NONLINEAR_DORMAND_PRINCE5=1,
 CORE_STRUCTURAL_NONLINEAR_DORMAND_PRINCE5_EVENTS=2
} CoreStructuralNonlinearIntegrator;
/* Select before stepping; opt-in DP5 requires unilateral braces and positive
 * reference mass. It preserves force interpolation and physical tangent gates. */
CoreStructuralStatus core_structural_nonlinear_frame_set_integrator(CoreStructuralNonlinearFrame *,CoreStructuralNonlinearIntegrator,CoreStructuralDiagnostic *);
typedef struct CoreStructuralNonlinearState {
 uint64_t tick;
 size_t coordinates,iterations;
 double time_s,load_factor,u[CORE_STRUCTURAL_TRANSIENT_FREE],v[CORE_STRUCTURAL_TRANSIENT_FREE],a[CORE_STRUCTURAL_TRANSIENT_FREE]; /* reduced increment from held equilibrium */
 double strain_energy_j,kinetic_energy_j,external_work_j,damping_work_j,energy_defect_j;
 double residual_n,residual_nm;
 uint64_t mechanism_substeps;size_t tangent_zero_directions,maximum_tangent_zero_directions; /* opt-in distributed path, accepted internal endpoints */
 uint64_t brace_switches,switching_steps;size_t last_brace_switches; /* accepted internal endpoint changes, not exact event locations */
 uint64_t substeps;size_t last_substeps;double maximum_switch_step_s;
 double maximum_energy_defect_j,peak_incremental_translation_m,peak_time_s; /* all accepted internal endpoints */
} CoreStructuralNonlinearState;
typedef struct CoreStructuralNonlinearFields {
 CoreStructuralTransientForces forces; /* TOTAL full-basis displacement and forces */
 size_t members,connections;
 char member_id[CORE_STRUCTURAL_LOADED_MEMBERS][96],connection_id[CORE_STRUCTURAL_LOADED_MEMBERS][96];
 unsigned char brace_state[CORE_STRUCTURAL_LOADED_MEMBERS]; /* 0 bilateral, 1 slack, 2 taut */
 double brace_margin_m[CORE_STRUCTURAL_LOADED_MEMBERS];
 double extension_m[CORE_STRUCTURAL_LOADED_MEMBERS],chord_rotation_rad[CORE_STRUCTURAL_LOADED_MEMBERS],axial_force_n[CORE_STRUCTURAL_LOADED_MEMBERS];
 double end_rotation_rad[CORE_STRUCTURAL_LOADED_MEMBERS][2],end_moment_nm[CORE_STRUCTURAL_LOADED_MEMBERS][2],member_energy_j[CORE_STRUCTURAL_LOADED_MEMBERS],max_end_stress_pa[CORE_STRUCTURAL_LOADED_MEMBERS];
 /* joint_force/energy are ELASTIC springs only. Exact-tie resultants are in
  * forces.constraint, without an ambiguous per-authored-tie decomposition. */
 double joint_delta[CORE_STRUCTURAL_LOADED_MEMBERS][3],joint_force[CORE_STRUCTURAL_LOADED_MEMBERS][3],joint_energy_j[CORE_STRUCTURAL_LOADED_MEMBERS];
} CoreStructuralNonlinearFields;
/* Elastic corotational energy, fixed reference consistent mass, fixed initial
 * loaded-tangent Rayleigh damping; homogeneous supports and exact linear ties.
 * Same local-strain/chord bounds as loaded_frame. Requires positive structural
 * tangent at every accepted state; no postbuckling, plasticity or rotating mass.
 * Initialization is held equilibrium at rest, pulse factor zero. Replacement
 * and stepping are atomic. Work defect is reported, never recast as damping. */
CoreStructuralStatus core_structural_nonlinear_frame_create(const CoreStructuralModel *,const CoreStructuralFrameInertia *,const CoreStructuralTransientSettings *,const double *excitation,size_t count,CoreStructuralNonlinearFrame **,CoreStructuralDiagnostic *);
CoreStructuralStatus core_structural_nonlinear_frame_create_braces(const CoreStructuralModel *,const CoreStructuralFrameInertia *,const CoreStructuralTransientSettings *,const double *,size_t,const CoreStructuralBraceLaw *,size_t,CoreStructuralNonlinearFrame **,CoreStructuralDiagnostic *);
/* Opt-in pin-jointed distributed axial chains. Zero-stiffness directions are
 * permitted with positive mass, never negative stiffness; fixed reference mass.
 * Every selected member must use axial translational inertia. Algebraic rotations
 * must be constrained explicitly. Static initialization uses energy globalization
 * and original unshifted residual/tangent acceptance; no residual spring added. */
CoreStructuralStatus core_structural_nonlinear_frame_create_distributed_braces(const CoreStructuralModel *,const CoreStructuralFrameInertia *,const CoreStructuralTransientSettings *,const double *,size_t,const CoreStructuralBraceLaw *,size_t,CoreStructuralNonlinearFrame **,CoreStructuralDiagnostic *);
/* Current reduced physical tangent, scaled pivoted PSD test (tolerance 1e-10).
 * Zero directions describe a numerical tangent rank, not continuous-time events. */
CoreStructuralStatus core_structural_nonlinear_frame_brace_stability(CoreStructuralNonlinearFrame *,CoreStructuralBraceStability *,CoreStructuralDiagnostic *);
void core_structural_nonlinear_frame_destroy(CoreStructuralNonlinearFrame *);
const CoreStructuralNonlinearState *core_structural_nonlinear_frame_state(const CoreStructuralNonlinearFrame *);
const CoreStructuralLoadedEquilibrium *core_structural_nonlinear_frame_equilibrium(const CoreStructuralNonlinearFrame *);
const CoreStructuralDynamicView *core_structural_nonlinear_frame_operators(const CoreStructuralNonlinearFrame *);
CoreStructuralStatus core_structural_nonlinear_frame_step(CoreStructuralNonlinearFrame *,uint64_t expected_tick,double factor,CoreStructuralDiagnostic *);
/* Configure before the first accepted step. Failed configuration leaves both
 * policy and accepted state unchanged. Failed macro steps restore report/state. */
CoreStructuralStatus core_structural_nonlinear_frame_set_accuracy(CoreStructuralNonlinearFrame *,const CoreStructuralNonlinearAccuracy *,CoreStructuralDiagnostic *);
const CoreStructuralNonlinearAccuracyReport *core_structural_nonlinear_frame_accuracy_report(const CoreStructuralNonlinearFrame *);
CoreStructuralStatus core_structural_nonlinear_frame_fields(CoreStructuralNonlinearFrame *,CoreStructuralNonlinearFields *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
