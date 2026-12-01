#ifndef CORE_STRUCTURAL_DYNAMIC_H
#define CORE_STRUCTURAL_DYNAMIC_H
#include "core_structural.h"
#ifdef __cplusplus
extern "C" {
#endif
#define CORE_STRUCTURAL_FRAME_DYNAMIC_COORDINATES (3u * CORE_STRUCTURAL_NODE_CAPACITY + 2u * CORE_STRUCTURAL_MEMBER_CAPACITY)
#define CORE_STRUCTURAL_FRAME_DYNAMIC_BYTES (128u * 1024u * 1024u)
#define CORE_STRUCTURAL_ATTACHED_MASS_CAPACITY 128u
typedef struct CoreStructuralAttachedMass {
    char id[CORE_STRUCTURAL_ID_CAPACITY], node[CORE_STRUCTURAL_ID_CAPACITY];
    double mass_kg, inertia_kg_m2;
} CoreStructuralAttachedMass;
typedef struct CoreStructuralFrameInertia {
    size_t count;
    CoreStructuralAttachedMass masses[CORE_STRUCTURAL_ATTACHED_MASS_CAPACITY];
    /* Optional member-ID selection: reference-linear translational consistent
     * inertia, m/6 [2I I; I 2I], with zero rotational rows. Unselected members
     * retain Hermite beam inertia. Zero-initialize the entire descriptor.
     * This changes inertia only, not the member force law. Unsupported free
     * algebraic coordinates refuse; constrain/condense them explicitly. */
    size_t axial_member_count;
    char axial_members[CORE_STRUCTURAL_MEMBER_CAPACITY][CORE_STRUCTURAL_ID_CAPACITY];
} CoreStructuralFrameInertia;
/* Node ux/uy/rz first in sorted node order; released-end rotations follow
 * in sorted member/end order. free_index: -1 supported, -2 inactive. */
typedef struct CoreStructuralDynamicCoordinate {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    unsigned component, member_end; /* end 0=node, 1=member A, 2=member B */
    int free_index;
} CoreStructuralDynamicCoordinate;
typedef struct CoreStructuralFrameOperators CoreStructuralFrameOperators;
typedef struct CoreStructuralFrameOperatorView {
    size_t coordinates, free_coordinates, released_coordinates, allocated_bytes;
    double member_mass_kg, attached_mass_kg, stiffness_pivot, mass_pivot;
    const CoreStructuralDynamicCoordinate *order;
    /* Row major, full matrices use coordinates; reduced use free_coordinates.
     * M entries have kg, kg*m or kg*m^2 according to their coordinate pair.
     * Zero-support constraint pullback is applied to BOTH operators and force. */
    const double *stiffness, *mass, *force;
    const double *reduced_stiffness, *reduced_mass, *reduced_force;
} CoreStructuralFrameOperatorView;
/* *owner must be NULL or an owned valid handle. On failure it is unchanged.
 * View storage belongs to owner, until its replacement/destruction. No stepping. */
CoreStructuralStatus core_structural_frame_operators_build(const CoreStructuralModel *,
    const CoreStructuralFrameInertia *, CoreStructuralFrameOperators **owner,
    CoreStructuralDiagnostic *);
const CoreStructuralFrameOperatorView *core_structural_frame_operators_view(const CoreStructuralFrameOperators *);
void core_structural_frame_operators_destroy(CoreStructuralFrameOperators *);
/* Expansion input/output arrays must not overlap; invalid input leaves output unchanged. */
CoreStructuralStatus core_structural_frame_operators_expand(const CoreStructuralFrameOperators *,
    const double *reduced, size_t count, double *full, size_t capacity);
/* Local end displacements and elastic end force K_local*u - f_local.
 * These are elastic forces, not total dynamic reactions including inertia. */
CoreStructuralStatus core_structural_frame_operators_member(const CoreStructuralFrameOperators *,
    const char *member, const double *full, size_t count, double local_u[6], double end_force[6]);
#ifdef __cplusplus
}
#endif
#endif
