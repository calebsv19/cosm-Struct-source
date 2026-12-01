#ifndef CORE_STRUCTURAL_BRACE_H
#define CORE_STRUCTURAL_BRACE_H
#include "core_structural.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Separate, axial-only, rate-independent unilateral member law. No bending,
 * artificial residual stiffness, compression, damage, impact or buckling.
 * The existing fixed reference frame mass remains unchanged by law selection. */
typedef struct CoreStructuralBraceStability {size_t rank,zero_directions;bool negative;} CoreStructuralBraceStability;
typedef struct CoreStructuralBraceLaw {char member[96];double slack_m;} CoreStructuralBraceLaw;
typedef struct CoreStructuralBraceResponse {double force_n,tangent_n_m,energy_j,margin_m;bool taut;} CoreStructuralBraceResponse;
/* At exactly zero margin choose the slack-side generalized derivative (zero).
 * Invalid arguments leave output untouched. extension is chord length minus L. */
CoreStructuralStatus core_structural_brace_response(double stiffness_n_m,double extension_m,double slack_m,CoreStructuralBraceResponse *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
