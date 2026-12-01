#ifndef CORE_STRUCTURAL_PLASTIC_FRAME_H
#define CORE_STRUCTURAL_PLASTIC_FRAME_H
#include "core_structural_fiber_beam.h"
#ifdef __cplusplus
extern "C" {
#endif
#define CORE_STRUCTURAL_PLASTIC_FRAME_NODES 9u
#define CORE_STRUCTURAL_PLASTIC_FRAME_MEMBERS 8u
/* Small-displacement planar graph with optional elastic rotational joints. Uniform fiber count; each member
 * has its own explicit fiber geometry and material. No temperature or damage. */
typedef struct CoreStructuralPlasticFrameMember {
 size_t node_a,node_b;
 double fiber_y_m[16],fiber_area_m2[16];
 CoreStructuralUniaxialMaterial material[16];
} CoreStructuralPlasticFrameMember;
/* Independent member-end rotation, translations remain exactly shared.
 * end=0(a) or1(b); stiffness1..1e12 Nm/rad. Omit for an exact rigid joint.
 * Linear reversible spring, no slip, damage, capacity or joint failure. */
typedef struct CoreStructuralPlasticFrameJoint {size_t member,end;double stiffness_nm_per_rad;} CoreStructuralPlasticFrameJoint;
typedef struct CoreStructuralPlasticFrameModel {
 size_t nodes,members,fibers;
 double x_m[9],y_m[9];bool fixed[27];
 CoreStructuralPlasticFrameMember member[8];
 /* Opt-in finite chord rotations; local Hermite slope/strain bounds remain.
  * Zero formulation preserves the existing small-displacement contract. */
 bool corotational;double maximum_chord_rotation_rad;
 size_t joints;CoreStructuralPlasticFrameJoint joint[8];
 /* Optional isotropic joint yielding. Zero yield/H preserves elastic law.
  * Positive yield and H retain rotation; no damage or loss of connectivity. */
 struct {double yield_moment_nm,hardening_nm_per_rad;} joint_law[8];
 /* Explicit moment releases retain exact shared translations. */
 bool joint_released[8];
} CoreStructuralPlasticFrameModel;
typedef CoreStructuralFiberBeamTarget CoreStructuralPlasticFrameTarget;
/* Reuses the bounded fiber-result carrier: elements means members, displacement
 * is global [ux,uy,rz] per node; section=2*member+Gauss. Unused entries are zero.
 * With joints, nodes+joints<=9; virtual slot3*(nodes+j)+2 stores the
 * independent end rotation; its translation slots are fixed zero. Loads and
 * prescribed displacements are admitted only at physical nodes.
 * Local member end forces use [Na,Va,Ma,Nb,Vb,Mb] (N,N,Nm). */
typedef struct CoreStructuralFrameStability {
 size_t free_dofs,zero_modes,negative_modes;
 double minimum_scaled_eigenvalue,mode[27];
} CoreStructuralFrameStability;
typedef struct CoreStructuralPlasticFrameResult {
 CoreStructuralFrameStability stability;
 CoreStructuralFiberBeamResult state;
 double member_local_end[8][6];
 size_t joints;double joint_rotation_rad[8],joint_moment_nm[8],joint_elastic_energy_j;
 double beam_end_rotation_rad[8][2];
 double joint_plastic_rotation_rad[8],joint_accumulated_rotation_rad[8];
 double joint_hardening_energy_j,joint_dissipation_j;
 bool joint_failed[8];size_t failed_joint;
 double joint_failure_threshold_rad,joint_failure_sampled_rad;
 double pre_joint_moment_nm[8],post_joint_moment_nm[8];
 /* Redundant-frame wrapper event metadata; ordinary frame API leaves zero. */
 bool member_failed[8];double accepted_factor;
 bool failure_reached;size_t failed_member;double failure_factor;
 double failure_plastic_strain,failure_sampled_strain,failure_safe_factor;
 size_t failure_point,failure_refinements;
 double event_external_work_j,event_dissipation_j,retired_hardening_j,retired_dissipation_j;
 double pre_failure_end[8][6],post_failure_end[8][6];
 double pre_failure_reaction[27],post_failure_reaction[27];
} CoreStructuralPlasticFrameResult;
typedef struct CoreStructuralPlasticFrame CoreStructuralPlasticFrame;
CoreStructuralStatus core_structural_plastic_frame_create(const CoreStructuralPlasticFrameModel *,CoreStructuralPlasticFrame **,CoreStructuralDiagnostic *);
/* Deep independent owner with identical accepted point states; no publication on
 * refusal. Requires nonbusy source and *out==NULL. Cancellation is read-only. */
CoreStructuralStatus core_structural_plastic_frame_clone(const CoreStructuralPlasticFrame *,CoreStructuralPlasticFrame **,CoreStructuralFiberBeamCancel,void *,CoreStructuralDiagnostic *);
void core_structural_plastic_frame_destroy(CoreStructuralPlasticFrame *);
CoreStructuralStatus core_structural_plastic_frame_read(const CoreStructuralPlasticFrame *,CoreStructuralPlasticFrameResult *,CoreStructuralDiagnostic *);
/* Read-only tangent assessment at the accepted configuration, including
 * mechanisms. No history/topology mutation; mode is in global coordinates. */
CoreStructuralStatus core_structural_plastic_frame_stability(const CoreStructuralPlasticFrame *,CoreStructuralFrameStability *,CoreStructuralDiagnostic *);
/* Atomic, externally synchronized, no automatic substeps. Same convergence,
 * positive-definite tangent, strain/slope and trial/commit contract as P3.
 * A refusal preserves owner and output. Callback may read, never mutate owner. */
CoreStructuralStatus core_structural_plastic_frame_step(CoreStructuralPlasticFrame *,uint64_t,const CoreStructuralPlasticFrameTarget *,size_t,CoreStructuralFiberBeamCancel,void *,CoreStructuralPlasticFrameResult *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
