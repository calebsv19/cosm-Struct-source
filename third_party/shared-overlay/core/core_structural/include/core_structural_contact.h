#ifndef CORE_STRUCTURAL_CONTACT_H
#define CORE_STRUCTURAL_CONTACT_H
#include "core_structural.h"
#ifdef __cplusplus
extern "C" {
#endif
#define CORE_STRUCTURAL_CONTACT_LIMIT 16u
#define CORE_STRUCTURAL_CONTACT_DOF 48u
/* q = free_relative_motion - compliance * traction_on_A. Local X opens;
 * Y/Z are tangential. Compliance is an SPD, row-major 3*count square matrix.
 * A stable open-contact elastic base is required. No geometric update. */
typedef struct CoreStructuralContactModel {
    size_t count;
    double compliance[CORE_STRUCTURAL_CONTACT_DOF*CORE_STRUCTURAL_CONTACT_DOF];
    double normal_stiffness[CORE_STRUCTURAL_CONTACT_LIMIT];
    double shear_stiffness[CORE_STRUCTURAL_CONTACT_LIMIT];
    double gap_m[CORE_STRUCTURAL_CONTACT_LIMIT];
    double friction[CORE_STRUCTURAL_CONTACT_LIMIT];
    unsigned tension_bypass_count[CORE_STRUCTURAL_CONTACT_LIMIT];
    double tension_bypass_stiffness[CORE_STRUCTURAL_CONTACT_LIMIT][4];
    double tension_bypass_rest_shift_m[CORE_STRUCTURAL_CONTACT_LIMIT][4];
} CoreStructuralContactModel;
typedef struct CoreStructuralContactState {
    bool initialized; size_t count;
    double slip_m[CORE_STRUCTURAL_CONTACT_LIMIT][2];
    double traction[CORE_STRUCTURAL_CONTACT_DOF];
    double relative_m[CORE_STRUCTURAL_CONTACT_DOF];
    double accumulated_dissipation_j;
} CoreStructuralContactState;
typedef struct CoreStructuralContactResult {
    CoreStructuralContactState state;
    unsigned iterations, mode[CORE_STRUCTURAL_CONTACT_LIMIT]; /*0 open,1 stick,2 slip*/
    double residual_n, normal_energy_j, shear_energy_j, dissipation_increment_j;
    double pad_traction[CORE_STRUCTURAL_CONTACT_DOF];
} CoreStructuralContactResult;
/* Pure candidate evaluation; on any refusal output remains byte-identical.
 * Slip history commits only through the returned state. Caller owns atomic
 * reconstruction/acceptance of a complete physical assembly. */
CoreStructuralStatus core_structural_contact_step(const CoreStructuralContactModel *,
    const CoreStructuralContactState *, const double *free_relative_m,
    unsigned maximum_iterations, CoreStructuralContactResult *, CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
