#include "command_internal.h"
#include <inttypes.h>
static void number(cJSON *o, const char *key, double value) {
    cJSON_AddNumberToObject(o, key, value);
}
static void vector(cJSON *o, const char *key, const double *v, int n) {
    cJSON_AddItemToObject(o, key, cJSON_CreateDoubleArray(v, n));
}
cJSON *ss_plate_result_json(const CoreStructuralPlateResult *r, uint64_t revision,
                            uint64_t fingerprint) {
    cJSON *o = cJSON_CreateObject();
    if (!o)
        return NULL;
    char hash[24];
    (void)snprintf(hash, sizeof(hash), "%016" PRIx64, fingerprint);
    cJSON_AddStringToObject(o, "schema", "structural_sim_plate_result_v1");
    cJSON_AddStringToObject(o, "status", "ok");
    cJSON_AddStringToObject(o, "profile", "plate_2d");
    cJSON_AddStringToObject(o, "checkpoint", "SS3");
    cJSON_AddBoolToObject(o, "full_qualification", true);
    cJSON_AddStringToObject(o, "qualification_profile", "SS3_linear_mindlin_rectangular_v1");
    cJSON_AddBoolToObject(o, "mesh_accuracy_verified", false);
    cJSON_AddStringToObject(o, "field_scope", "raw_2x2_integration_points_sampled_extrema");
    cJSON_AddStringToObject(o, "core_version", core_structural_version());
    cJSON_AddStringToObject(o, "input_fingerprint_fnv1a64", hash);
    number(o, "revision", (double)revision);
    number(o, "solve_sequence", (double)r->solve_sequence);
    cJSON_AddBoolToObject(o, "limits_exceeded", r->limits_exceeded);
    cJSON_AddStringToObject(o, "element", "MITC4_rectangular_Mindlin");
    cJSON_AddStringToObject(o, "transverse_shear_scope", "average_Q_over_t_not_peak");
    number(o, "free_coordinates", (double)r->free_coordinates);
    number(o, "geometric_rank", (double)r->geometric_rank);
    number(o, "redundant_constraints", (double)r->redundant_constraints);
    number(o, "scratch_bytes", (double)r->scratch_bytes);
    number(o, "relative_residual", r->relative_residual);
    number(o, "minimum_scaled_pivot", r->minimum_scaled_pivot);
    number(o, "force_balance_n", r->force_balance_n);
    number(o, "moment_balance_nm", r->moment_balance_nm);
    number(o, "strain_energy_j", r->strain_energy_j);
    number(o, "external_work_j", r->external_work_j);
    number(o, "attachment_energy_j", r->attachment_energy_j);
    number(o, "total_mass_kg", r->total_mass_kg);
    cJSON *mesh = ss_membrane_mesh_json(&r->mesh);
    if (mesh)
        cJSON_ReplaceItemInObjectCaseSensitive(mesh, "schema",
                                               cJSON_CreateString("structural_sim_plate_mesh_v1"));
    cJSON_AddItemToObject(o, "mesh", mesh);
    cJSON *nodes = cJSON_AddArrayToObject(o, "nodes"), *cells = cJSON_AddArrayToObject(o, "cells"),
          *panels = cJSON_AddArrayToObject(o, "panels"),
          *reactions = cJSON_AddArrayToObject(o, "reactions"),
          *attachments = cJSON_AddArrayToObject(o, "attachments");
    for (size_t i = 0; i < r->mesh.node_count; ++i) {
        cJSON *v = cJSON_CreateObject();
        cJSON_AddStringToObject(v, "id", r->mesh.nodes[i].id);
        number(v, "w_m", r->nodes[i].w_m);
        number(v, "rx_rad", r->nodes[i].rx_rad);
        number(v, "ry_rad", r->nodes[i].ry_rad);
        cJSON_AddItemToArray(nodes, v);
    }
    for (size_t i = 0; i < r->mesh.cell_count; ++i) {
        cJSON *v = cJSON_CreateObject();
        cJSON_AddStringToObject(v, "id", r->mesh.cells[i].id);
        cJSON *points = cJSON_AddArrayToObject(v, "points");
        for (size_t j = 0; j < 4; ++j) {
            const CoreStructuralPlatePoint *p = &r->cells[i].points[j];
            cJSON *q = cJSON_CreateObject();
            number(q, "index", (double)j);
            number(q, "x_m", p->x_m);
            number(q, "y_m", p->y_m);
            vector(q, "curvature_per_m", p->curvature_per_m, 3);
            vector(q, "moment_nm_per_m", p->moment_nm_per_m, 3);
            vector(q, "shear_n_per_m", p->shear_n_per_m, 2);
            vector(q, "top_stress_pa", p->top_stress_pa, 3);
            vector(q, "bottom_stress_pa", p->bottom_stress_pa, 3);
            vector(q, "material_top_stress_pa", p->material_top_stress_pa, 3);
            vector(q, "average_transverse_shear_pa", p->average_transverse_shear_pa, 2);
            number(q, "utilization", p->utilization);
            cJSON_AddItemToArray(points, q);
        }
        cJSON_AddItemToArray(cells, v);
    }
    for (size_t i = 0; i < r->panel_count; ++i) {
        const CoreStructuralMembranePanelResult *p = &r->panels[i];
        cJSON *v = cJSON_CreateObject();
        cJSON_AddStringToObject(v, "id", p->id);
        number(v, "mass_kg", p->mass_kg);
        number(v, "max_displacement_m", p->max_displacement_m);
        number(v, "max_relative_displacement_m", p->max_relative_displacement_m);
        number(v, "displacement_utilization", p->displacement_utilization);
        number(v, "max_utilization", p->max_utilization);
        cJSON_AddBoolToObject(v, "relative_reference", p->relative_reference);
        cJSON_AddBoolToObject(v, "limits_exceeded", p->limits_exceeded);
        cJSON_AddItemToArray(panels, v);
    }
    for (size_t i = 0; i < r->reaction_count; ++i) {
        const CoreStructuralPlateReaction *p = &r->reactions[i];
        cJSON *v = cJSON_CreateObject();
        cJSON_AddStringToObject(v, "id", p->id);
        number(v, "fz_n", p->fz_n);
        number(v, "mx_origin_nm", p->mx_origin_nm);
        number(v, "my_origin_nm", p->my_origin_nm);
        cJSON_AddItemToArray(reactions, v);
    }
    for (size_t i = 0; i < r->attachment_count; ++i) {
        const CoreStructuralMembraneAttachmentResult *p = &r->attachments[i];
        cJSON *v = cJSON_CreateObject();
        cJSON_AddStringToObject(v, "id", p->id);
        vector(v, "relative_displacement_w_rx_ry", p->relative_displacement, 3);
        vector(v, "force_on_a_fz_mx_my", p->force_on_a, 3);
        vector(v, "utilization", p->utilization, 3);
        cJSON_AddBoolToObject(v, "force_assessed", p->force_assessed);
        cJSON_AddBoolToObject(v, "rotation_assessed", p->rotation_assessed);
        cJSON_AddBoolToObject(v, "limits_exceeded", p->limits_exceeded);
        cJSON_AddItemToArray(attachments, v);
    }
    return o;
}
