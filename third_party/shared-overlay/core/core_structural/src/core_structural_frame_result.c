#include "core_structural_frame_boundaries.h"
#include "core_base.h"
#include "core_structural_frame_energy.h"
#include <math.h>
#include <string.h>

CoreStructuralStatus cs_frame_publish(const CoreStructuralModel *m, CsFrameWorkspace *w,
    CoreStructuralFrameResult *r, CoreStructuralDiagnostic *d) {
    CsFrameCompiled *c = &w->compiled;
    size_t total = m->node_count * 3;
    double group_residual[CS_FRAME_DOF] = {0}, group_force[CS_FRAME_DOF] = {0};
    double energy = 0, work = 0, fx = 0, fy = 0, moment = 0;
    double force_scale = 0, moment_scale = 0;
    r->node_count = m->node_count; r->support_count = m->support_count;
    r->redundant_ties = c->redundant_ties; r->inactive_rotations = c->inactive_rotations;
    cs_frame_restore_world_solution_assumed_si(c->free_index,w->rhs,total,w->displacement);
    for (size_t i = 0; i < m->node_count; ++i) {
        CoreStructuralNodeResult *node = &r->nodes[i];
        memcpy(node->id,m->nodes[c->node_order[i]].id,sizeof(node->id));
        node->ux_m = w->displacement[i*3]; node->uy_m = w->displacement[i*3+1];
        node->rz_rad = w->displacement[i*3+2];
        for (size_t j = 0; j < 3; ++j) if (c->active[i*3+j]) node->active_dof_mask |= 1u << j;
    }
    for (size_t i = 0; i < m->support_count; ++i)
        memcpy(r->supports[i].id,m->supports[c->support_order[i]].id,sizeof(r->supports[i].id));
    for (size_t i = 0; i < total; ++i) {
        double internal = 0;
        for (size_t j = 0; j < total; ++j) internal += w->full[i*CS_FRAME_DOF+j]*w->displacement[j];
        double residual = internal - w->force[i];
        if (!isfinite(residual)) return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, NULL, "Nonfinite equilibrium residual");
        group_residual[c->parent[i]] += residual;
        group_force[c->parent[i]] += w->force[i];
        energy += cs_frame_algebraic_energy_assumed_linear(i%3,w->displacement[i],internal);
        work += cs_frame_endpoint_assumed_si(i%3,w->force[i],w->displacement[i]);
        int owner = c->support_owner[c->parent[i]];
        if (owner >= 0) {
            CoreStructuralSupportResult *support = &r->supports[owner];
            if (i%3 == 0) support->fx_n += residual;
            if (i%3 == 1) support->fy_n += residual;
            if (i%3 == 2) support->mz_nm += residual;
        }
    }
    double residual_norm = 0, load_norm = 0, internal_norm = 0, solution_norm = 0;
    for (size_t i = 0; i < total; ++i) if (c->parent[i] == i && c->free_index[i] >= 0) {
        double scale = w->scale[c->free_index[i]];
        residual_norm = fmax(residual_norm,fabs(group_residual[i]/scale));
        load_norm = fmax(load_norm,fabs(group_force[i]/scale));
        internal_norm = fmax(internal_norm,fabs((group_force[i]+group_residual[i])/scale));
        solution_norm = fmax(solution_norm,fabs(w->rhs[c->free_index[i]]*scale));
    }
    double denominator = fmax(load_norm+internal_norm,1e-30);
    r->load_relative_residual = residual_norm/denominator;
    r->relative_residual = residual_norm/fmax(w->scaled_stiffness_norm*solution_norm+load_norm,1e-30);
    for (size_t i = 0; i < m->node_count; ++i) {
        const CoreStructuralNode *node = &m->nodes[c->node_order[i]];
        double xforce = w->force[i*3], yforce = w->force[i*3+1], torque = w->force[i*3+2];
        fx += xforce; fy += yforce;
        moment += torque + node->x_m*yforce-node->y_m*xforce;
        force_scale += hypot(xforce,yforce);
        moment_scale += fabs(torque)+fabs(node->x_m*yforce)+fabs(node->y_m*xforce);
    }
    for (size_t i = 0; i < m->support_count; ++i) {
        const CoreStructuralSupport *support = &m->supports[c->support_order[i]];
        int index = cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),support->node);
        const CoreStructuralNode *node = &m->nodes[index];
        const CoreStructuralSupportResult *force = &r->supports[i];
        fx += force->fx_n; fy += force->fy_n;
        moment += force->mz_nm + node->x_m*force->fy_n-node->y_m*force->fx_n;
        force_scale += hypot(force->fx_n,force->fy_n);
        moment_scale += fabs(force->mz_nm)+fabs(node->x_m*force->fy_n)+fabs(node->y_m*force->fx_n);
    }
    r->force_balance_n = hypot(fx,fy); r->moment_balance_nm = fabs(moment);
    r->strain_energy_j = energy; r->external_work_j = work;
    if (!isfinite(energy) || !isfinite(work) || !isfinite(r->relative_residual) ||
        !isfinite(force_scale) || !isfinite(moment_scale) || !isfinite(r->force_balance_n) || !isfinite(r->moment_balance_nm))
        return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Nonfinite result or acceptance scale");
    if (r->relative_residual > 1e-10 || r->force_balance_n > 1e-7+1e-8*force_scale ||
        r->moment_balance_nm > 1e-7+1e-8*moment_scale ||
        fabs(2*energy-work) > 1e-12+1e-8*fmax(fabs(2*energy),fabs(work)) || energy < -1e-12)
        return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Residual, global equilibrium or energy acceptance failed");
    return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus cs_frame_run(const CoreStructuralModel *m, CoreStructuralFrameResult *out,
                                 CoreStructuralDiagnostic *d) {
    CsFrameWorkspace *w = core_calloc(1,sizeof(*w));
    if (!w) return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Frame workspace allocation failed");
    CoreStructuralFrameResult result = {0};
    CoreStructuralStatus status = cs_frame_compile(m,&w->compiled,d);
    if (status == CORE_STRUCTURAL_OK) status = cs_frame_assemble(m,w,d);
    bool assembled = status == CORE_STRUCTURAL_OK;
    if (status == CORE_STRUCTURAL_OK) status = cs_frame_linear(w,&result,d);
    if (status == CORE_STRUCTURAL_OK) status = cs_frame_publish(m,w,&result,d);
    if (status == CORE_STRUCTURAL_OK) status = cs_frame_recover(m,w,&result,d);
    if (status == CORE_STRUCTURAL_OK) {
        *out = result;
        cs_diagnostic(d,CORE_STRUCTURAL_OK,NULL,"Accepted linear frame equilibrium and authored limit assessment");
    } else if (d) {
        d->has_attempt_metrics = assembled && isfinite(result.minimum_scaled_pivot) && isfinite(result.relative_residual) &&
            isfinite(result.force_balance_n) && isfinite(result.moment_balance_nm);
        d->attempt_free_coordinates = w->compiled.free_count;
        d->attempt_geometric_rank = result.geometric_rank;
        d->attempt_minimum_scaled_pivot = result.minimum_scaled_pivot;
        d->attempt_relative_residual = result.relative_residual;
        d->attempt_force_balance_n = result.force_balance_n;
        d->attempt_moment_balance_nm = result.moment_balance_nm;
    }
    core_free(w);
    return status;
}
