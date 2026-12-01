#include "core_structural_frame_boundaries.h"
#include <math.h>

void cs_geometry_row(CsFrameWorkspace *w, const size_t dofs[6], const double values[6]) {
    double *row = &w->geometry[w->geometry_rows++ * CS_FRAME_DOF];
    for (size_t i = 0; i < 6; ++i) {
        int index = w->compiled.free_index[dofs[i]];
        if (index >= 0) row[index] += values[i];
    }
    double scale = 0;
    for (size_t i = 0; i < w->compiled.free_count; ++i) if (fabs(row[i]) > scale) scale = fabs(row[i]);
    if (scale > 0) for (size_t i = 0; i < w->compiled.free_count; ++i) row[i] /= scale;
}
CoreStructuralStatus cs_frame_assemble(const CoreStructuralModel *m, CsFrameWorkspace *w,
                                      CoreStructuralDiagnostic *d) {
    CsFrameCompiled *c = &w->compiled;
    size_t total = m->node_count * 3;
    for (size_t i = 0; i < m->member_count; ++i) {
        const CsFrameElement *e = &c->elements[i];
        size_t a = c->node_inverse[e->node_a] * 3, b = c->node_inverse[e->node_b] * 3;
        CsFrameWorldDofs map=cs_frame_world_dofs_assumed_order(a,b);
        CsFrameWorldMatrix matrix;cs_frame_world_matrix_restore_assumed_si(e->stiffness,&matrix);
        CoreStructuralStatus scatter=cs_frame_scatter_world_stiffness_assumed_si(&matrix,&map,w,m->members[c->member_order[i]].id,d);
        if(scatter!=CORE_STRUCTURAL_OK)return scatter;
        const size_t *dofs=map.index;
        double co = e->cosine, si = e->sine, l = e->length;
        double axial[6] = {-co,-si,0,co,si,0};
        cs_geometry_row(w,dofs,axial);
        if (!e->release_a && !e->release_b) {
            double rotation[6] = {0,0,l,0,0,-l};
            cs_geometry_row(w,dofs,rotation);
        }
        if (!e->release_a || !e->release_b) {
            double bend[6] = {si,-co,0,-si,co,0};
            bend[e->release_a ? 5 : 2] = -l;
            cs_geometry_row(w,dofs,bend);
        }
    }
    CoreStructuralStatus status = cs_frame_connections(m,w,d);
    if (status != CORE_STRUCTURAL_OK) return status;
    status = cs_frame_loads(m,w,d);
    if (status != CORE_STRUCTURAL_OK) return status;
    for (size_t i = 0; i < m->load_count; ++i) {
        const CoreStructuralLoad *v = &m->loads[c->load_order[i]];
        if (v->kind != CORE_STRUCTURAL_NODAL) continue;
        size_t node = (size_t)cs_find(m->nodes, m->node_count, sizeof(m->nodes[0]), v->target);
        size_t base = c->node_inverse[node] * 3;
        for (size_t j = 0; j < 3; ++j) {
            if (!c->active[base+j] && v->components[j] != 0)
                return cs_diagnostic(d, CORE_STRUCTURAL_UNDERCONSTRAINED, v->id, "Moment applied to an unresisted released rotation");
            w->force[base+j] += v->components[j];
            if (!isfinite(w->force[base+j])) return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, v->id, "Load accumulation overflow");
            int index = c->free_index[base+j];
            if (index >= 0) w->rhs[index] += v->components[j];
        }
    }
    for (size_t i = 0; i < total; ++i) if (c->free_index[i] >= 0) {
        double diag = w->reduced[(size_t)c->free_index[i]*CS_FRAME_DOF+(size_t)c->free_index[i]];
        if (!isfinite(diag)) return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, NULL, "Nonfinite reduced stiffness");
    }
    return CORE_STRUCTURAL_OK;
}
