#ifndef CORE_STRUCTURAL_PLATE_H
#define CORE_STRUCTURAL_PLATE_H
#include "core_structural_membrane.h" /* shared deterministic mesh record */
#ifdef __cplusplus
extern "C" {
#endif
typedef struct CoreStructuralPlateNodeResult {
    double w_m, rx_rad, ry_rad;
} CoreStructuralPlateNodeResult;
typedef enum CoreStructuralPlateLimitMode {CORE_STRUCTURAL_PLATE_LIMIT_NORMAL=0,CORE_STRUCTURAL_PLATE_LIMIT_MATERIAL_X,CORE_STRUCTURAL_PLATE_LIMIT_MATERIAL_Y,CORE_STRUCTURAL_PLATE_LIMIT_IN_PLANE_SHEAR,CORE_STRUCTURAL_PLATE_LIMIT_AVERAGE_TRANSVERSE_SHEAR} CoreStructuralPlateLimitMode;
typedef struct CoreStructuralPlatePoint {
    CoreStructuralPlateLimitMode governing_limit;
    double x_m, y_m, curvature_per_m[3], moment_nm_per_m[3], shear_n_per_m[2];
    double top_stress_pa[3], bottom_stress_pa[3], material_top_stress_pa[3];
    double average_transverse_shear_pa[2], utilization;
} CoreStructuralPlatePoint;
typedef struct CoreStructuralPlateCellResult {
    CoreStructuralPlatePoint points[4];
} CoreStructuralPlateCellResult;
typedef struct CoreStructuralPlateReaction {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    double fz_n, mx_origin_nm, my_origin_nm;
} CoreStructuralPlateReaction;
typedef struct CoreStructuralPlateResult {
    uint64_t solve_sequence;
    CoreStructuralMembraneMesh mesh;
    CoreStructuralPlateNodeResult nodes[CORE_STRUCTURAL_MESH_NODE_CAPACITY];
    CoreStructuralPlateCellResult cells[CORE_STRUCTURAL_MESH_CELL_CAPACITY];
    size_t panel_count, reaction_count, attachment_count, free_coordinates, geometric_rank,
        redundant_constraints, scratch_bytes;
    CoreStructuralMembranePanelResult panels[CORE_STRUCTURAL_PANEL_CAPACITY];
    CoreStructuralPlateReaction reactions[CORE_STRUCTURAL_MEMBRANE_REACTION_CAPACITY];
    /* Each attachment array is [w,rx,ry], [Fz,Mx,My]. Exact forces remain unassessed. */
    CoreStructuralMembraneAttachmentResult
        attachments[CORE_STRUCTURAL_MEMBRANE_ATTACHMENT_CAPACITY];
    double relative_residual, minimum_scaled_pivot, force_balance_n, moment_balance_nm;
    double strain_energy_j, external_work_j, attachment_energy_j, total_mass_kg;
    bool limits_exceeded;
} CoreStructuralPlateResult;
CoreStructuralStatus core_structural_plate_mesh(const CoreStructuralModel *,
                                                CoreStructuralMembraneMesh *,
                                                CoreStructuralDiagnostic *);
CoreStructuralStatus core_structural_plate_stiffness(const CoreStructuralModel *, const char *,
                                                     double out[144], CoreStructuralDiagnostic *);
CoreStructuralStatus core_structural_analysis_read_plate_result(const CoreStructuralAnalysis *,
                                                                CoreStructuralPlateResult *,
                                                                CoreStructuralDiagnostic *);
#ifdef __cplusplus
}
#endif
#endif
