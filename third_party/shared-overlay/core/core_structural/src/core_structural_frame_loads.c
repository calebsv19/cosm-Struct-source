#include "core_structural_frame_internal.h"
#include "core_structural_frame_boundaries.h"
#include <math.h>
#include <string.h>

/* Solve only eliminated member rotations; retained nodal rotations are independent. */
void cs_released_rotations(const CsFrameElement *e, const double rhs[6], double rotations[2]) {
    CsFrameLocalLoads local;
    cs_physical_loads_restore_assumed_si(rhs,&local.value);
    cs_frame_released_rotations_assumed_si(e->local_stiffness,e->release_a,e->release_b,&local,rotations);
}
CoreStructuralStatus cs_frame_loads(const CoreStructuralModel *m, CsFrameWorkspace *w,
                                   CoreStructuralDiagnostic *d) {
    CsFrameCompiled *c = &w->compiled;
    for (size_t i = 0; i < m->member_count; ++i) {
        CsFrameElement *e = &c->elements[i];
        const CoreStructuralMember *v = &m->members[c->member_order[i]];
        const CoreStructuralMaterial *mat = &m->materials[cs_find(m->materials,m->material_count,sizeof(m->materials[0]),v->material)];
        const CoreStructuralSection *sec = &m->sections[cs_find(m->sections,m->section_count,sizeof(m->sections[0]),v->section)];
        double mass_per_length = mat->density_kg_m3*sec->width_m*sec->height_m;
        double gx = mass_per_length*m->gravity_m_s2[0], gy = mass_per_length*m->gravity_m_s2[1];
        CsFrameMemberBasis basis={e->cosine,e->sine};
        CsFrameWorldLineLoad gravity={gx,gy}; CsFrameLocalLineLoad local_gravity;
        cs_frame_world_to_local_line_load(&basis,&gravity,&local_gravity);
        e->qx=local_gravity.x; e->qy=local_gravity.y;
        for (size_t j = 0; j < m->load_count; ++j) {
            const CoreStructuralLoad *load = &m->loads[c->load_order[j]];
            if ((load->kind != CORE_STRUCTURAL_UNIFORM_GLOBAL && load->kind != CORE_STRUCTURAL_UNIFORM_LOCAL) || strcmp(load->target,v->id)) continue;
            double x = load->components[0], y = load->components[1];
            CsFrameLocalLineLoad local_line={x,y};
            if(load->kind==CORE_STRUCTURAL_UNIFORM_GLOBAL) {
                CsFrameWorldLineLoad world_line={x,y};
                cs_frame_world_to_local_line_load(&basis,&world_line,&local_line);
            }
            e->qx+=local_line.x; e->qy+=local_line.y;
        }
        double l = e->length;
        CsPhysicalLineLoad line = {e->qx, e->qy, l};
        CsPhysicalLoads equivalent;
        cs_physical_equivalent_load(&line, &equivalent);
        double load[6]; cs_physical_loads_pack(&equivalent, load);
        memcpy(e->load,load,sizeof(load));
        CsFrameLocalLoads local_load={equivalent};
        cs_frame_local_release_load_assumed_si(e,&local_load);
        size_t a=c->node_inverse[e->node_a]*3,b=c->node_inverse[e->node_b]*3;
        CsFrameWorldDofs dofs=cs_frame_world_dofs_assumed_order(a,b);
        CsFrameWorldLoads global;
        cs_frame_local_to_world_loads(&basis,&local_load,&global);
        if (!isfinite(mass_per_length) || !isfinite(e->qx) || !isfinite(e->qy))
            return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,v->id,"Uniform load or mass coefficient overflow");
        CoreStructuralStatus status=cs_frame_scatter_world_load_assumed_si(&global,&dofs,w,v->id,d);
        if(status!=CORE_STRUCTURAL_OK)return status;
    }
    return CORE_STRUCTURAL_OK;
}
