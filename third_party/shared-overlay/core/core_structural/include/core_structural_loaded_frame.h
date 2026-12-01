#ifndef CORE_STRUCTURAL_LOADED_FRAME_H
#define CORE_STRUCTURAL_LOADED_FRAME_H
#include "core_structural_transient.h"
#include "core_structural_brace.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Elastic corotational held equilibrium, then SMALL linear perturbations about
 * its immutable tangent. Reference consistent mass, exact coincident ties and
 * elastic springs. Nodal dead loads only; no releases, plasticity or followers.
 * 128 nodes/members, 256 free DOFs. Incremental energies exclude held energy. */
#ifndef CORE_STRUCTURAL_LOADED_MEMBERS
#define CORE_STRUCTURAL_LOADED_MEMBERS 128u
#endif
#define CORE_STRUCTURAL_LOADED_FULL (3u * CORE_STRUCTURAL_NODE_CAPACITY)
typedef struct CoreStructuralLoadedFrame CoreStructuralLoadedFrame;
typedef struct CoreStructuralLoadedEquilibrium {
 size_t coordinates,iterations,load_steps;
 double displacement[CORE_STRUCTURAL_LOADED_FULL],internal[CORE_STRUCTURAL_LOADED_FULL],reaction[CORE_STRUCTURAL_LOADED_FULL];
 double energy_j,residual_n,residual_nm;
} CoreStructuralLoadedEquilibrium;
/* Excitation in AUTHORED node order [Fx,Fy,Mz], exactly3*node_count. Replaces
 * neither held load nor physical mass. Failure preserves *owner. */
CoreStructuralStatus core_structural_loaded_frame_create(const CoreStructuralModel *,
 const CoreStructuralFrameInertia *,const CoreStructuralTransientSettings *,
 const double *excitation,size_t count,CoreStructuralLoadedFrame **,CoreStructuralDiagnostic *);
const CoreStructuralLoadedEquilibrium *core_structural_loaded_frame_equilibrium(const CoreStructuralLoadedFrame *);
const CoreStructuralDynamicView *core_structural_loaded_frame_operators(const CoreStructuralLoadedFrame *);
const CoreStructuralTransientState *core_structural_loaded_frame_state(const CoreStructuralLoadedFrame *);
CoreStructuralStatus core_structural_loaded_frame_modes(const CoreStructuralLoadedFrame *,size_t,CoreStructuralModalResult *,CoreStructuralDiagnostic *);
CoreStructuralStatus core_structural_loaded_frame_step(CoreStructuralLoadedFrame *,uint64_t expected_tick,double factor,CoreStructuralDiagnostic *);
/* Incremental TANGENT forces, not finite-amplitude stress recovery. */
CoreStructuralStatus core_structural_loaded_frame_forces(const CoreStructuralLoadedFrame *,CoreStructuralTransientForces *,CoreStructuralDiagnostic *);
void core_structural_loaded_frame_destroy(CoreStructuralLoadedFrame *);
#ifdef __cplusplus
}
#endif
#endif
