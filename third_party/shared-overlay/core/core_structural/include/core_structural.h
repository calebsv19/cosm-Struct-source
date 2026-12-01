#ifndef CORE_STRUCTURAL_H
#define CORE_STRUCTURAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORE_STRUCTURAL_ID_CAPACITY 48u
#ifndef CORE_STRUCTURAL_NODE_CAPACITY
#define CORE_STRUCTURAL_NODE_CAPACITY 128u
#endif
#define CORE_STRUCTURAL_MATERIAL_CAPACITY 32u
#define CORE_STRUCTURAL_SECTION_CAPACITY 64u
#ifndef CORE_STRUCTURAL_MEMBER_CAPACITY
#define CORE_STRUCTURAL_MEMBER_CAPACITY 256u
#endif
#define CORE_STRUCTURAL_PANEL_CAPACITY 64u
#ifndef CORE_STRUCTURAL_SUPPORT_CAPACITY
#define CORE_STRUCTURAL_SUPPORT_CAPACITY 128u
#endif
#define CORE_STRUCTURAL_CONNECTION_CAPACITY 128u
#ifndef CORE_STRUCTURAL_LOAD_CAPACITY
#define CORE_STRUCTURAL_LOAD_CAPACITY 256u
#endif
#define CORE_STRUCTURAL_REGION_CAPACITY 128u
#define CORE_STRUCTURAL_REGION_SUPPORT_CAPACITY 128u
#define CORE_STRUCTURAL_ATTACHMENT_CAPACITY 128u

typedef enum CoreStructuralProfile {
    CORE_STRUCTURAL_FRAME_2D = 0,
    CORE_STRUCTURAL_MEMBRANE_2D = 1,
    CORE_STRUCTURAL_PLATE_2D = 2
} CoreStructuralProfile;

typedef enum CoreStructuralStatus {
    CORE_STRUCTURAL_OK = 0,
    CORE_STRUCTURAL_INVALID_ARGUMENT,
    CORE_STRUCTURAL_CAPACITY,
    CORE_STRUCTURAL_INVALID_MODEL,
    CORE_STRUCTURAL_UNSUPPORTED,
    CORE_STRUCTURAL_ALLOCATION_FAILED,
    CORE_STRUCTURAL_UNDERCONSTRAINED,
    CORE_STRUCTURAL_ILL_CONDITIONED,
    CORE_STRUCTURAL_NUMERICAL_FAILURE,
    CORE_STRUCTURAL_RESULT_UNAVAILABLE,
    CORE_STRUCTURAL_NONCONVERGENCE,
    CORE_STRUCTURAL_CANCELLED
} CoreStructuralStatus;

/* Generalized coordinates in order: ux, uy, rz, w, rx, ry.
 * ux/uy/w in m; rotations in rad. Work-conjugate loads in N / N*m.
 * Each profile is in its own right-handed local basis. */
enum {
    CORE_STRUCTURAL_UX = 1u, CORE_STRUCTURAL_UY = 2u,
    CORE_STRUCTURAL_RZ = 4u, CORE_STRUCTURAL_W = 8u,
    CORE_STRUCTURAL_RX = 16u, CORE_STRUCTURAL_RY = 32u
};

typedef struct CoreStructuralDiagnostic {
    CoreStructuralStatus status;
    char entity_id[CORE_STRUCTURAL_ID_CAPACITY];
    char message[160];
    bool has_attempt_metrics;
    size_t attempt_free_coordinates, attempt_geometric_rank;
    double attempt_minimum_scaled_pivot, attempt_relative_residual;
    double attempt_force_balance_n, attempt_moment_balance_nm;
} CoreStructuralDiagnostic;

typedef struct CoreStructuralNode {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    double x_m, y_m;
} CoreStructuralNode;

typedef enum CoreStructuralMaterialKind { CORE_STRUCTURAL_ISOTROPIC=0, CORE_STRUCTURAL_ORTHOTROPIC } CoreStructuralMaterialKind;
typedef struct CoreStructuralMaterial {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    double youngs_modulus_pa, poisson_ratio, density_kg_m3;
    double allowable_tension_pa, allowable_compression_pa, allowable_shear_pa;
    CoreStructuralMaterialKind kind;
    double ex_pa, ey_pa, gxy_pa, nu_xy, allowable_y_tension_pa, allowable_y_compression_pa;
    double gxz_pa, gyz_pa; /* orthotropic plate transverse shear, required for plate use */
} CoreStructuralMaterial;

typedef struct CoreStructuralSection {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    double width_m, height_m;
} CoreStructuralSection;

typedef struct CoreStructuralMember {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    char node_a[CORE_STRUCTURAL_ID_CAPACITY], node_b[CORE_STRUCTURAL_ID_CAPACITY];
    char material[CORE_STRUCTURAL_ID_CAPACITY], section[CORE_STRUCTURAL_ID_CAPACITY];
    bool release_a, release_b;
    /* Optional maximum transverse deflection relative to endpoint chord; 0 disables. */
    double deflection_limit_m;
} CoreStructuralMember;

typedef struct CoreStructuralPanel {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    char nodes[4][CORE_STRUCTURAL_ID_CAPACITY];
    char material[CORE_STRUCTURAL_ID_CAPACITY];
    double thickness_m;
    size_t divisions_x, divisions_y; /* 0 defaults to 1 */
    double material_angle_rad, displacement_limit_m;
    char displacement_reference_region[CORE_STRUCTURAL_ID_CAPACITY];
} CoreStructuralPanel;

typedef struct CoreStructuralSupport {
    char id[CORE_STRUCTURAL_ID_CAPACITY], node[CORE_STRUCTURAL_ID_CAPACITY];
    uint32_t dof_mask;
} CoreStructuralSupport;

typedef enum CoreStructuralConnectionKind {
    CORE_STRUCTURAL_RIGID = 0, CORE_STRUCTURAL_PINNED,
    CORE_STRUCTURAL_RELEASED, CORE_STRUCTURAL_ELASTIC
} CoreStructuralConnectionKind;

typedef struct CoreStructuralConnection {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    char node_a[CORE_STRUCTURAL_ID_CAPACITY], node_b[CORE_STRUCTURAL_ID_CAPACITY];
    CoreStructuralConnectionKind kind;
    uint32_t dof_mask;
    /* N/m for translational coordinates, N*m/rad for rotations. */
    double stiffness[6];
    /* Optional absolute elastic force limits Fx/Fy/Mz for frames/membranes, Fz/Mx/My for plates; zero disables each. */
    double force_limits[3];
} CoreStructuralConnection;

typedef enum CoreStructuralLoadKind {
    CORE_STRUCTURAL_NODAL = 0, CORE_STRUCTURAL_PRESSURE,
    CORE_STRUCTURAL_UNIFORM_GLOBAL, CORE_STRUCTURAL_UNIFORM_LOCAL,
    CORE_STRUCTURAL_EDGE_LINE, CORE_STRUCTURAL_EDGE_TRACTION, CORE_STRUCTURAL_REGION_RESULTANT
} CoreStructuralLoadKind;

typedef struct CoreStructuralLoad {
    char id[CORE_STRUCTURAL_ID_CAPACITY], target[CORE_STRUCTURAL_ID_CAPACITY];
    CoreStructuralLoadKind kind;
    /* Same generalized coordinate order. Inactive components must be zero. */
    double components[6];
    double pressure_pa;
    bool edge_basis; /* edge loads: normal/tangent instead of model x/y */
    bool has_patch; /* pressure patch in panel parametric u/v fractions */
    double patch[4]; /* u0,v0,u1,v1; finite area within [0,1]^2 */
} CoreStructuralLoad;

typedef struct CoreStructuralRegion {
    char id[CORE_STRUCTURAL_ID_CAPACITY], panel[CORE_STRUCTURAL_ID_CAPACITY];
    unsigned edge;
    double start, end;
    bool rigid;
} CoreStructuralRegion;
typedef struct CoreStructuralRegionSupport {
    char id[CORE_STRUCTURAL_ID_CAPACITY], region[CORE_STRUCTURAL_ID_CAPACITY];
    uint32_t dof_mask;
    bool edge_basis;
    bool reference; /* supports centroid ux/uy/rz (membrane) or w/rx/ry (plate) */
} CoreStructuralRegionSupport;
typedef struct CoreStructuralAttachment {
    char id[CORE_STRUCTURAL_ID_CAPACITY], region_a[CORE_STRUCTURAL_ID_CAPACITY], region_b[CORE_STRUCTURAL_ID_CAPACITY];
    CoreStructuralConnectionKind kind; /* rigid or elastic */
    uint32_t dof_mask;
    double stiffness[3], force_limits[3];
    bool per_length; /* distributed stiffness: translation N/m^2, rotation N*m/rad/m */
} CoreStructuralAttachment;
typedef struct CoreStructuralModel {
    CoreStructuralProfile profile;
    /* Acceleration along local x, y, normal. Inactive components must be zero. */
    double gravity_m_s2[3];
    size_t node_count, material_count, section_count, member_count;
    size_t panel_count, support_count, connection_count, load_count;
    CoreStructuralNode nodes[CORE_STRUCTURAL_NODE_CAPACITY];
    CoreStructuralMaterial materials[CORE_STRUCTURAL_MATERIAL_CAPACITY];
    CoreStructuralSection sections[CORE_STRUCTURAL_SECTION_CAPACITY];
    CoreStructuralMember members[CORE_STRUCTURAL_MEMBER_CAPACITY];
    CoreStructuralPanel panels[CORE_STRUCTURAL_PANEL_CAPACITY];
    CoreStructuralSupport supports[CORE_STRUCTURAL_SUPPORT_CAPACITY];
    CoreStructuralConnection connections[CORE_STRUCTURAL_CONNECTION_CAPACITY];
    CoreStructuralLoad loads[CORE_STRUCTURAL_LOAD_CAPACITY];
    size_t region_count, region_support_count, attachment_count;
    CoreStructuralRegion regions[CORE_STRUCTURAL_REGION_CAPACITY];
    CoreStructuralRegionSupport region_supports[CORE_STRUCTURAL_REGION_SUPPORT_CAPACITY];
    CoreStructuralAttachment attachments[CORE_STRUCTURAL_ATTACHMENT_CAPACITY];
} CoreStructuralModel;

typedef struct CoreStructuralSummary {
    CoreStructuralProfile profile;
    size_t nodes, materials, sections, members, panels, supports, connections, loads;
    size_t regions, region_supports, attachments;
    size_t authored_coordinate_count;
    uint32_t active_dof_mask;
    double min_x_m, min_y_m, max_x_m, max_y_m;
    bool static_solve_available;
} CoreStructuralSummary;

typedef struct CoreStructuralAnalysis CoreStructuralAnalysis;

typedef struct CoreStructuralNodeResult {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    double ux_m, uy_m, rz_rad;
    uint32_t active_dof_mask;
} CoreStructuralNodeResult;
typedef struct CoreStructuralSupportResult {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    double fx_n, fy_n, mz_nm;
} CoreStructuralSupportResult;
typedef struct CoreStructuralMemberResult {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    /* Local resisting end forces [FxA,FyA,MzA,FxB,FyB,MzB]. */
    double end_forces[6], end_rotations_rad[2];
    /* Ascending coefficients in normalized t=x/L, for interior field readback. */
    double axial_force_coefficients_n[2], shear_force_coefficients_n[2];
    double bending_moment_coefficients_nm[3];
    double axial_displacement_coefficients_m[3], transverse_displacement_coefficients_m[5];
    double max_tension_pa, max_compression_pa, max_shear_pa;
    double tension_utilization, compression_utilization, shear_utilization;
    double max_chord_deflection_m, deflection_location_m, deflection_utilization;
    bool deflection_limit_assessed, limits_exceeded;
} CoreStructuralMemberResult;
typedef struct CoreStructuralConnectionResult {
    char id[CORE_STRUCTURAL_ID_CAPACITY];
    double relative_displacement[3], force_on_a[3], utilization[3];
    uint32_t force_limit_mask;
    bool force_assessed, limits_exceeded;
} CoreStructuralConnectionResult;
typedef struct CoreStructuralFrameResult {
    uint64_t solve_sequence;
    size_t node_count, support_count, free_coordinates, geometric_rank;
    size_t redundant_ties, inactive_rotations;
    double relative_residual, load_relative_residual, minimum_scaled_pivot;
    double force_balance_n, moment_balance_nm;
    double strain_energy_j, external_work_j;
    CoreStructuralNodeResult nodes[CORE_STRUCTURAL_NODE_CAPACITY];
    CoreStructuralSupportResult supports[CORE_STRUCTURAL_SUPPORT_CAPACITY];
    size_t member_count, connection_count;
    CoreStructuralMemberResult members[CORE_STRUCTURAL_MEMBER_CAPACITY];
    CoreStructuralConnectionResult connections[CORE_STRUCTURAL_CONNECTION_CAPACITY];
    double algebraic_strain_energy_j, algebraic_external_work_j;
    double member_strain_energy_j, connection_strain_energy_j, max_nodal_translation_m;
    bool limits_exceeded;
} CoreStructuralFrameResult;

const char *core_structural_version(void);
const char *core_structural_status_name(CoreStructuralStatus status);
const char *core_structural_profile_name(CoreStructuralProfile profile);
uint32_t core_structural_profile_dof_mask(CoreStructuralProfile profile);
void core_structural_model_init(CoreStructuralModel *model);
/* First-error diagnostics; output is initialized on every invocation. */
CoreStructuralStatus core_structural_validate(const CoreStructuralModel *model,
                                              CoreStructuralDiagnostic *diagnostic);
/* Validates/copies into a new opaque owner. Failure leaves *out unchanged. */
CoreStructuralStatus core_structural_analysis_create(const CoreStructuralModel *model,
    CoreStructuralAnalysis **out, CoreStructuralDiagnostic *diagnostic);
void core_structural_analysis_destroy(CoreStructuralAnalysis *analysis);
/* Copies a value summary, with no borrowed model pointers. Failure preserves out. */
CoreStructuralStatus core_structural_analysis_inspect(const CoreStructuralAnalysis *analysis,
                                                     CoreStructuralSummary *out);
/* Linear frames, coincident exact/elastic joints, nodal/uniform loads and gravity.
 * Failed attempts preserve the last accepted result. Profile-specific frame, membrane and plate readback APIs preserve caller output.
 * Allowable/deflection checks describe the authored linear model only. Serialized. */
CoreStructuralStatus core_structural_analysis_solve_static(CoreStructuralAnalysis *analysis,
                                                          CoreStructuralDiagnostic *diagnostic);
CoreStructuralStatus core_structural_analysis_read_result(const CoreStructuralAnalysis *analysis,
    CoreStructuralFrameResult *out, CoreStructuralDiagnostic *diagnostic);
/* Row-major 6x6 model-space stiffness, ux/uy/rz at A then B. Output preserved
 * on failure. Supports/load/connection meaning does not enter this element API. */
CoreStructuralStatus core_structural_frame_stiffness(const CoreStructuralModel *model,
    const char *member_id, double out[36], CoreStructuralDiagnostic *diagnostic);

#ifdef __cplusplus
}
#endif
#endif
