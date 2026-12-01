#ifndef CORE_STRUCTURAL_SECTION_RECOVERY_H
#define CORE_STRUCTURAL_SECTION_RECOVERY_H
#include "core_structural.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Fixed reference consistent mass, represented on the current straight chord.
 * Coordinates are world ux/uy/rz at A then B. Gravity is world acceleration;
 * attached payloads and nodal forcing are NOT distributed member loads. */
typedef struct CoreStructuralSectionMotion {
 double reference_length_m,length_m,reference_angle_rad,angle_rad;
 double mass_per_reference_length_kg_m,alpha_m,gravity_m_s2[2];
 double velocity[6],acceleration[6];
 bool linear_inertia;
} CoreStructuralSectionMotion;
typedef struct CoreStructuralSectionLoad {
 double axial_n_m[4],transverse_n_m[4]; /* normalized station powers s^j */
 double equivalent[6]; /* consistent effective body loads, current local frame */
} CoreStructuralSectionLoad;
typedef struct CoreStructuralSectionInput {
 double length_m,area_m2,section_modulus_m3;
 double normal_a_n,shear_a_n,moment_a_nm;
 double axial_n_m[4],transverse_n_m[4];
 bool axial_only; /* no V/M/fiber-stress availability; signed axial estimate only */
} CoreStructuralSectionInput;
typedef struct CoreStructuralSectionResult {
 double normal_n[5],shear_n[5],moment_nm[6]; /* normalized station polynomials */
 double maximum_normal_n,normal_station,minimum_normal_n;
 double maximum_shear_n,shear_station,maximum_moment_nm,moment_station;
 double maximum_stress_pa,stress_station;int stress_face;
 double minimum_stress_pa,maximum_signed_stress_pa;
 bool bending_available;
} CoreStructuralSectionResult;
/* Outputs are unchanged on invalid/overflow input. No solve or state mutation.
 * N'=-qx, V'=qy, M'=V on the chosen straight chord. Endpoint consistency with
 * the OTHER recovered traction is a separate diagnostic, especially with
 * fixed-reference inertia in deformed geometry. No constitutive/capacity claim. */
CoreStructuralStatus core_structural_section_effective_load(const CoreStructuralSectionMotion *,CoreStructuralSectionLoad *,CoreStructuralDiagnostic *);
CoreStructuralStatus core_structural_section_recover(const CoreStructuralSectionInput *,CoreStructuralSectionResult *,CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
