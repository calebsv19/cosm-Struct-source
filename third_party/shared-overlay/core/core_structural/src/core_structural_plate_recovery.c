#include "core_base.h"
#include "core_structural_plate_internal.h"
#include <math.h>
#include <string.h>
static void region_motion(const CmWork *w, const CmRegion *r, double motion[3]) {
    motion[0] = motion[1] = motion[2] = 0;
    if (r->rigid) {
        for (size_t c = 0; c < 3; ++c)
            motion[c] = w->displacement[r->reference + c];
        return;
    }
    for (size_t i = 0; i < r->count; ++i)
        for (size_t c = 0; c < 3; ++c)
            motion[c] += r->weights[i] * w->displacement[r->nodes[i] * 3 + c] / r->length;
}
static double utilization(const CoreStructuralMaterial *m, CoreStructuralPlatePoint *p,
                          double angle) {
    double x = p->top_stress_pa[0], y = p->top_stress_pa[1], z = p->top_stress_pa[2],
           c = cos(angle), s = sin(angle);
    p->material_top_stress_pa[0] = c * c * x + s * s * y + 2 * c * s * z;
    p->material_top_stress_pa[1] = s * s * x + c * c * y - 2 * c * s * z;
    p->material_top_stress_pa[2] = c * s * (y - x) + (c * c - s * s) * z;
    double ratio = 0;p->governing_limit=CORE_STRUCTURAL_PLATE_LIMIT_NORMAL;
    if (m->kind == CORE_STRUCTURAL_ISOTROPIC) {
        double a = (x + y) / 2 + hypot((x - y) / 2, z), b = (x + y) / 2 - hypot((x - y) / 2, z),
               maximum = fmax(fabs(a), fabs(b));
        ratio = fmax(maximum / m->allowable_tension_pa, maximum / m->allowable_compression_pa);
        if((fmax(a,0)-fmin(b,0))/2/m->allowable_shear_pa>ratio)p->governing_limit=CORE_STRUCTURAL_PLATE_LIMIT_IN_PLANE_SHEAR;
        ratio = fmax(ratio, (fmax(a, 0) - fmin(b, 0)) / 2 / m->allowable_shear_pa);
    } else {
        ratio = fmax(fabs(p->material_top_stress_pa[0]) /
                         fmin(m->allowable_tension_pa, m->allowable_compression_pa),
                     fabs(p->material_top_stress_pa[1]) /
                         fmin(m->allowable_y_tension_pa, m->allowable_y_compression_pa));
        double ux=fabs(p->material_top_stress_pa[0])/fmin(m->allowable_tension_pa,m->allowable_compression_pa),uy=fabs(p->material_top_stress_pa[1])/fmin(m->allowable_y_tension_pa,m->allowable_y_compression_pa);p->governing_limit=uy>ux?CORE_STRUCTURAL_PLATE_LIMIT_MATERIAL_Y:CORE_STRUCTURAL_PLATE_LIMIT_MATERIAL_X;
        if(fabs(p->material_top_stress_pa[2])/m->allowable_shear_pa>ratio)p->governing_limit=CORE_STRUCTURAL_PLATE_LIMIT_IN_PLANE_SHEAR;
        ratio = fmax(ratio, fabs(p->material_top_stress_pa[2]) / m->allowable_shear_pa);
    }
    /* Average transverse shear ratio, not a reconstructed peak through thickness. */
    if(hypot(p->average_transverse_shear_pa[0],p->average_transverse_shear_pa[1])/m->allowable_shear_pa>ratio)p->governing_limit=CORE_STRUCTURAL_PLATE_LIMIT_AVERAGE_TRANSVERSE_SHEAR;
    return fmax(ratio, hypot(p->average_transverse_shear_pa[0], p->average_transverse_shear_pa[1]) /
                           m->allowable_shear_pa);
}
static CoreStructuralStatus fields(CmWork *w, CoreStructuralPlateResult *r, double *residual,
                                   CoreStructuralDiagnostic *d) {
    const CoreStructuralModel *m = w->model;
    r->mesh = w->result->mesh;
    r->panel_count = m->panel_count;
    for (size_t i = 0; i < m->panel_count; ++i)
        memcpy(r->panels[i].id, m->panels[w->panel_order[i]].id, CORE_STRUCTURAL_ID_CAPACITY);
    for (size_t i = 0; i < r->mesh.node_count; ++i) {
        r->nodes[i].w_m = w->displacement[i * 3];
        r->nodes[i].rx_rad = w->displacement[i * 3 + 1];
        r->nodes[i].ry_rad = w->displacement[i * 3 + 2];
    }
    for (size_t i = 0; i < r->mesh.cell_count; ++i) {
        const CoreStructuralMeshCell *cell = &r->mesh.cells[i];
        size_t source =
                   (size_t)cs_find(m->panels, m->panel_count, sizeof(m->panels[0]), cell->panel_id),
               panel = w->panel_inverse[source];
        const CoreStructuralPanel *p = &m->panels[source];
        const CoreStructuralMaterial *mat = &m->materials[cs_find(
            m->materials, m->material_count, sizeof(m->materials[0]), p->material)];
        double xy[8], u[12], k[144], bend[9], shear[4];
        CoreStructuralStatus status =
            cp_law(mat, p->material_angle_rad, p->thickness_m, bend, shear, d);
        if (status != CORE_STRUCTURAL_OK)
            return status;
        status = cp_element(w, i, k, d);
        if (status != CORE_STRUCTURAL_OK)
            return status;
        for (size_t a = 0; a < 4; ++a) {
            const CoreStructuralMeshNode *n = &r->mesh.nodes[cell->nodes[a]];
            xy[2 * a] = n->x_m;
            xy[2 * a + 1] = n->y_m;
            for (size_t c = 0; c < 3; ++c)
                u[a * 3 + c] = w->displacement[cell->nodes[a] * 3 + c];
        }
        for (size_t a = 0; a < 12; ++a)
            for (size_t b = 0; b < 12; ++b)
                residual[cell->nodes[a / 3] * 3 + a % 3] += k[a * 12 + b] * u[b];
        for (size_t point = 0; point < 4; ++point) {
            CoreStructuralPlatePoint *v = &r->cells[i].points[point];
            double n[4], b[36], sh[24], jac, g = 1 / sqrt(3.0), gamma[2] = {0};
            status = cp_operators(xy, point & 1 ? g : -g, point & 2 ? g : -g, n, b, sh, &jac, d);
            if (status != CORE_STRUCTURAL_OK)
                return status;
            for (size_t a = 0; a < 4; ++a) {
                v->x_m += n[a] * xy[2 * a];
                v->y_m += n[a] * xy[2 * a + 1];
            }
            for (size_t a = 0; a < 3; ++a)
                for (size_t j = 0; j < 12; ++j)
                    v->curvature_per_m[a] += b[a * 12 + j] * u[j];
            for (size_t a = 0; a < 2; ++a)
                for (size_t j = 0; j < 12; ++j)
                    gamma[a] += sh[a * 12 + j] * u[j];
            for (size_t a = 0; a < 3; ++a)
                for (size_t j = 0; j < 3; ++j)
                    v->moment_nm_per_m[a] += bend[a * 3 + j] * v->curvature_per_m[j];
            for (size_t a = 0; a < 2; ++a)
                for (size_t j = 0; j < 2; ++j)
                    v->shear_n_per_m[a] += shear[a * 2 + j] * gamma[j];
            double energy = 0;
            for (size_t a = 0; a < 3; ++a) {
                v->top_stress_pa[a] =
                    -6 * v->moment_nm_per_m[a] / (p->thickness_m * p->thickness_m);
                v->bottom_stress_pa[a] = -v->top_stress_pa[a];
                energy += .5 * v->moment_nm_per_m[a] * v->curvature_per_m[a] * jac;
            }
            for (size_t a = 0; a < 2; ++a) {
                v->average_transverse_shear_pa[a] = v->shear_n_per_m[a] / p->thickness_m;
                energy += .5 * v->shear_n_per_m[a] * gamma[a] * jac;
            }
            v->utilization = utilization(mat, v, p->material_angle_rad);
            r->strain_energy_j += energy;
            r->panels[panel].mass_kg += mat->density_kg_m3 * p->thickness_m * jac;
            r->panels[panel].max_utilization =
                fmax(r->panels[panel].max_utilization, v->utilization);
            if (!isfinite(energy) || !isfinite(v->utilization))
                return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, p->id,
                                     "Plate field/energy overflow");
            const double *arrays[] = {v->curvature_per_m, v->moment_nm_per_m, v->top_stress_pa,
                                      v->bottom_stress_pa, v->material_top_stress_pa};
            for (size_t a = 0; a < 5; ++a)
                for (size_t j = 0; j < 3; ++j)
                    if (!isfinite(arrays[a][j]))
                        return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, p->id,
                                             "Nonfinite plate field");
        }
    }
    for (size_t i = 0; i < m->panel_count; ++i) {
        const CoreStructuralPanel *p = &m->panels[w->panel_order[i]];
        CoreStructuralMembranePanelResult *v = &r->panels[i];
        double motion[3] = {0}, x = 0, y = 0;
        if (p->displacement_reference_region[0]) {
            const CmRegion *ref = &w->regions[w->region_inverse[cs_find(
                m->regions, m->region_count, sizeof(m->regions[0]),
                p->displacement_reference_region)]];
            region_motion(w, ref, motion);
            x = ref->x;
            y = ref->y;
            v->relative_reference = true;
        }
        for (size_t a = w->offsets[i];
             a < r->mesh.node_count && !strcmp(r->mesh.nodes[a].panel_id, p->id); ++a) {
            double z = w->displacement[a * 3];
            v->max_displacement_m = fmax(v->max_displacement_m, fabs(z));
            v->max_relative_displacement_m =
                fmax(v->max_relative_displacement_m,
                     fabs(z - motion[0] - motion[1] * (r->mesh.nodes[a].y_m - y) +
                          motion[2] * (r->mesh.nodes[a].x_m - x)));
        }
        v->displacement_utilization = p->displacement_limit_m > 0
                                          ? v->max_relative_displacement_m / p->displacement_limit_m
                                          : 0;
        v->limits_exceeded = v->displacement_utilization > 1 || v->max_utilization > 1;
        r->limits_exceeded |= v->limits_exceeded;
        r->total_mass_kg += v->mass_kg;
        if (!isfinite(v->displacement_utilization) || !isfinite(v->max_relative_displacement_m))
            return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, p->id,
                                 "Plate displacement limit overflow");
    }
    return CORE_STRUCTURAL_OK;
}
static CoreStructuralStatus connections(CmWork *w, CoreStructuralPlateResult *r, double *residual,
                                        CoreStructuralDiagnostic *d) {
    const CoreStructuralModel *m = w->model;
    r->attachment_count = m->attachment_count + m->connection_count;
    for (size_t i = 0; i < m->attachment_count; ++i) {
        const CoreStructuralAttachment *v = &m->attachments[w->attachment_order[i]];
        CoreStructuralMembraneAttachmentResult *out = &r->attachments[i];
        memcpy(out->id, v->id, sizeof(v->id));
        CmRegion *a = &w->regions[w->region_inverse[cs_find(m->regions, m->region_count,
                                                            sizeof(m->regions[0]), v->region_a)]],
                 *b = &w->regions[w->region_inverse[cs_find(m->regions, m->region_count,
                                                            sizeof(m->regions[0]), v->region_b)]];
        double am[3], bm[3];
        region_motion(w, a, am);
        region_motion(w, b, bm);
        out->force_assessed = v->kind == CORE_STRUCTURAL_ELASTIC;
        out->rotation_assessed = true;
        for (size_t j = 0; j < 3u; ++j)
            out->relative_displacement[j] = bm[j] - am[j];
    }
    size_t order[CORE_STRUCTURAL_CONNECTION_CAPACITY];
    cs_order(m->connections, m->connection_count, sizeof(m->connections[0]), order);
    for (size_t i = 0; i < m->connection_count; ++i) {
        const CoreStructuralConnection *v = &m->connections[order[i]];
        CoreStructuralMembraneAttachmentResult *out = &r->attachments[m->attachment_count + i];
        memcpy(out->id, v->id, sizeof(v->id));
        out->force_assessed = v->kind == CORE_STRUCTURAL_ELASTIC;
        size_t a = (size_t)cp_corner(w, v->node_a), b = (size_t)cp_corner(w, v->node_b);
        for (size_t j = 0; j < 3; ++j)
            out->relative_displacement[j] = w->displacement[b * 3 + j] - w->displacement[a * 3 + j];
    }
    for (size_t i = 0; i < w->spring_count; ++i) {
        const CmSpring *s = &w->springs[i];
        double relative = 0;
        for (size_t j = 0; j < s->row.count; ++j)
            relative += s->row.coefficients[j] * w->displacement[s->row.dofs[j]];
        double force = s->k * relative;
        for (size_t j = 0; j < s->row.count; ++j)
            residual[s->row.dofs[j]] += s->row.coefficients[j] * force;
        for (size_t j = 0; j < 3; ++j)
            r->attachments[s->attachment].force_on_a[j] += force * s->resultant_a[j];
        r->attachment_energy_j += .5 * force * relative;
        if (!isfinite(force) || !isfinite(r->attachment_energy_j))
            return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE,
                                 r->attachments[s->attachment].id,
                                 "Attachment force/energy overflow");
    }
    for (size_t i = 0; i < r->attachment_count; ++i) {
        CoreStructuralMembraneAttachmentResult *out = &r->attachments[i];
        const double *limits = i < m->attachment_count
                                   ? m->attachments[w->attachment_order[i]].force_limits
                                   : m->connections[order[i - m->attachment_count]].force_limits;
        for (size_t j = 0; j < 3; ++j) {
            if (limits[j] > 0 && out->force_assessed)
                out->utilization[j] = fabs(out->force_on_a[j]) / limits[j];
            out->limits_exceeded |= out->utilization[j] > 1;
            if (!isfinite(out->force_on_a[j]) || !isfinite(out->relative_displacement[j]) ||
                !isfinite(out->utilization[j]))
                return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, out->id,
                                     "Attachment recovered result overflow");
        }
        r->limits_exceeded |= out->limits_exceeded;
    }
    r->strain_energy_j += r->attachment_energy_j;
    return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus cp_recover(CmWork *w, CoreStructuralPlateResult *r,
                                CoreStructuralDiagnostic *d) {
    r->reaction_count = w->result->reaction_count;
    r->minimum_scaled_pivot = w->result->minimum_scaled_pivot;
    r->free_coordinates = w->free_count;
    r->geometric_rank = w->result->geometric_rank;
    r->redundant_constraints = w->result->redundant_constraints;
    for (size_t i = 0; i < r->reaction_count; ++i)
        memcpy(r->reactions[i].id, w->result->reactions[i].id, CORE_STRUCTURAL_ID_CAPACITY);
    size_t count = w->coordinates, n = w->free_count;
    double *residual = core_calloc(count, sizeof(double)),
           *projected = core_calloc(n ? n : 1, sizeof(double)),
           *load = core_calloc(n ? n : 1, sizeof(double));
    if (!residual || !projected || !load) {
        core_free(residual);
        core_free(projected);
        core_free(load);
        return cs_diagnostic(d, CORE_STRUCTURAL_ALLOCATION_FAILED, NULL,
                             "Plate recovery allocation failed");
    }
    for (size_t i = 0; i < count; ++i)
        residual[i] = -w->force[i];
    CoreStructuralStatus status = fields(w, r, residual, d);
    if (status == CORE_STRUCTURAL_OK)
        status = connections(w, r, residual, d);
    if (status != CORE_STRUCTURAL_OK) {
        core_free(residual);
        core_free(projected);
        core_free(load);
        return status;
    }
    for (size_t i = 0; i < count; ++i)
        if (!isfinite(residual[i]) || !isfinite(w->displacement[i])) {
            core_free(residual);
            core_free(projected);
            core_free(load);
            return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, NULL,
                                 "Nonfinite physical residual/displacement");
        }
    double fx = 0, fy = 0, moment = 0, force_scale = 0, moment_scale = 0;
    for (size_t i = 0; i < count; ++i) {
        r->external_work_j += w->displacement[i] * w->force[i];
        for (size_t j = w->map_offsets[i]; j < w->map_offsets[i + 1]; ++j) {
            projected[w->map_columns[j]] += w->map_values[j] * residual[i];
            load[w->map_columns[j]] += w->map_values[j] * w->force[i];
        }
    }
    for (size_t i = 0; i < r->mesh.node_count; ++i) {
        double z = w->force[i * 3], mx = w->force[i * 3 + 1] + r->mesh.nodes[i].y_m * z,
               my = w->force[i * 3 + 2] - r->mesh.nodes[i].x_m * z;
        fx += z;
        fy += mx;
        moment += my;
        force_scale += fabs(z);
        moment_scale += fabs(mx) + fabs(my);
    }
    for (size_t i = 0; i < w->model->region_count; ++i) {
        const CmRegion *reg = &w->regions[i];
        if (!reg->rigid)
            continue;
        double z = w->force[reg->reference], mx = w->force[reg->reference + 1] + reg->y * z,
               my = w->force[reg->reference + 2] - reg->x * z;
        fx += z;
        fy += mx;
        moment += my;
        force_scale += fabs(z);
        moment_scale += fabs(mx) + fabs(my);
    }
    for (size_t k = 0; k < w->rank; ++k) {
        double multiplier = residual[w->pivots[k]];
        for (size_t owner = 0; owner < r->reaction_count; ++owner) {
            const double *q = w->reactions + (k * r->reaction_count + owner) * 3;
            r->reactions[owner].fz_n += q[0] * multiplier;
            r->reactions[owner].mx_origin_nm += q[1] * multiplier;
            r->reactions[owner].my_origin_nm += q[2] * multiplier;
        }
    }
    for (size_t i = 0; i < r->reaction_count; ++i) {
        const CoreStructuralPlateReaction *reaction = &r->reactions[i];
        fx += reaction->fz_n;
        fy += reaction->mx_origin_nm;
        moment += reaction->my_origin_nm;
        force_scale += fabs(reaction->fz_n);
        moment_scale += fabs(reaction->mx_origin_nm) + fabs(reaction->my_origin_nm);
    }
    double residual_norm = 0, load_norm = 0, solution_norm = 0;
    for (size_t i = 0; i < n; ++i) {
        if (!isfinite(projected[i]) || !isfinite(load[i])) {
            core_free(residual);
            core_free(projected);
            core_free(load);
            return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, NULL,
                                 "Nonfinite projected residual/load");
        }
        residual_norm = fmax(residual_norm, fabs(projected[i] / w->scale[i]));
        load_norm = fmax(load_norm, fabs(load[i] / w->scale[i]));
        solution_norm = fmax(solution_norm, fabs(w->rhs[i] * w->scale[i]));
    }
    r->relative_residual =
        residual_norm / fmax(w->scaled_stiffness_norm * solution_norm + load_norm, 1e-30);
    r->force_balance_n = fabs(fx);
    r->moment_balance_nm = hypot(fy, moment);
    r->scratch_bytes = w->scratch_bytes;
    core_free(residual);
    core_free(projected);
    core_free(load);
    if (!isfinite(r->strain_energy_j) || !isfinite(r->external_work_j) ||
        !isfinite(r->relative_residual) || !isfinite(force_scale) || !isfinite(moment_scale) ||
        !isfinite(r->force_balance_n) || !isfinite(r->moment_balance_nm) ||
        !isfinite(r->total_mass_kg))
        return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, NULL,
                             "Nonfinite plate acceptance metrics");
    w->has_recovery_metrics = true;
    if (r->relative_residual > 1e-10 || r->force_balance_n > 1e-7 + 1e-8 * force_scale ||
        r->moment_balance_nm > 1e-7 + 1e-8 * moment_scale ||
        fabs(2 * r->strain_energy_j - r->external_work_j) >
            1e-12 + 1e-8 * fmax(fabs(2 * r->strain_energy_j), fabs(r->external_work_j)) ||
        r->strain_energy_j < -1e-12)
        return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, NULL,
                             "Plate residual/balance/energy acceptance failed");
    return CORE_STRUCTURAL_OK;
}
