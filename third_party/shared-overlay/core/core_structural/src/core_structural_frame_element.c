#include "core_structural_frame_internal.h"
#include "core_structural_frame_boundaries.h"
#include <math.h>
#include <string.h>

CoreStructuralStatus cs_frame_element(const CoreStructuralModel *m, size_t index,
    CsFrameElement *out, CoreStructuralDiagnostic *d) {
    const CoreStructuralMember *member = &m->members[index];
    int ia = cs_find(m->nodes, m->node_count, sizeof(m->nodes[0]), member->node_a);
    int ib = cs_find(m->nodes, m->node_count, sizeof(m->nodes[0]), member->node_b);
    int im = cs_find(m->materials, m->material_count, sizeof(m->materials[0]), member->material);
    int is = cs_find(m->sections, m->section_count, sizeof(m->sections[0]), member->section);
    if(m->materials[im].kind!=CORE_STRUCTURAL_ISOTROPIC)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,member->id,"Orthotropic law is membrane-only at this checkpoint");
    const CoreStructuralSection *section = &m->sections[is];
    double dx = m->nodes[ib].x_m - m->nodes[ia].x_m;
    double dy = m->nodes[ib].y_m - m->nodes[ia].y_m;
    double length = hypot(dx, dy), c = dx / length, s = dy / length;
    double area = section->width_m * section->height_m;
    double inertia = area * section->height_m * section->height_m / 12.0;
    /* Model admission supplies SI; this is an explicit representation boundary. */
    CsPhysicalSection physical_section = {m->materials[im].youngs_modulus_pa, area, inertia, length};
    CsPhysicalStiffness physical;
    cs_physical_build(&physical_section, &physical);
    double axial = physical.axial, bend = physical.bending;
    if (!isfinite(axial) || !isfinite(bend) || !(axial > 0) || !(bend > 0))
        return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, member->id, "Element coefficient overflow or underflow");
    CsFrameLocalMatrix local;
    cs_frame_local_matrix_pack_assumed_si(&physical,&local);
    double original[36]; memcpy(original,local.value,sizeof(original));
    cs_frame_local_release_condense(&local,member->release_a,member->release_b);
    CsFrameMemberBasis basis={c,s};
    CsFrameWorldMatrix world;
    CsFrameElement candidate = {0};
    memcpy(candidate.local_stiffness,original,sizeof(original));
    candidate.ea = axial*length; candidate.ei = bend*length*length*length;
    candidate.length = length; candidate.cosine = c; candidate.sine = s;
    candidate.node_a = (size_t)ia; candidate.node_b = (size_t)ib;
    candidate.release_a = member->release_a; candidate.release_b = member->release_b;
    if (!cs_frame_local_to_world_stiffness(&basis,&local,&world))
        return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,member->id,"Nonfinite transformed stiffness");
    memcpy(candidate.stiffness,world.value,sizeof(candidate.stiffness));
    *out = candidate;
    return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_frame_stiffness(const CoreStructuralModel *m,
    const char *id, double out[36], CoreStructuralDiagnostic *d) {
    if (!id || !out) return cs_diagnostic(d, CORE_STRUCTURAL_INVALID_ARGUMENT, NULL, "Missing member ID/output");
    CoreStructuralStatus status = core_structural_validate(m, d);
    if (status != CORE_STRUCTURAL_OK) return status;
    if (m->profile != CORE_STRUCTURAL_FRAME_2D) return cs_diagnostic(d, CORE_STRUCTURAL_UNSUPPORTED, NULL, "Frame element requires frame profile");
    int index = cs_find(m->members, m->member_count, sizeof(m->members[0]), id);
    if (index < 0) return cs_diagnostic(d, CORE_STRUCTURAL_INVALID_ARGUMENT, NULL, "Unknown member ID");
    CsFrameElement element;
    status = cs_frame_element(m, (size_t)index, &element, d);
    if (status == CORE_STRUCTURAL_OK) memcpy(out, element.stiffness, sizeof(element.stiffness));
    return status;
}
