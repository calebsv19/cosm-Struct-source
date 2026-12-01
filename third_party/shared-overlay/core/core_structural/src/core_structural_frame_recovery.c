#include "core_structural_frame_internal.h"
#include "core_structural_frame_boundaries.h"
#include "core_structural_frame_energy.h"
#include <math.h>
#include <string.h>

static double polynomial(const double *p, size_t degree, double x) {
    double value = p[degree];
    while (degree) value = value*x+p[--degree];
    return value;
}
/* Derivative partitions isolate every real root on [0,1], including repeated
 * roots at critical points. Normalized coordinates avoid length-scale bias. */
static size_t roots(const double *coeff, size_t degree, double out[3]) {
    double p[4] = {0}, scale = 0;
    for (size_t i = 0; i <= degree; ++i) scale = fmax(scale,fabs(coeff[i]));
    if (!scale) return 0;
    for (size_t i = 0; i <= degree; ++i) p[i] = coeff[i]/scale;
    while (degree && fabs(p[degree]) < 1e-15) --degree;
    if (!degree) return 0;
    double critical[3] = {0}, derivative[4] = {0}, bounds[5] = {0};
    for (size_t i = 1; i <= degree; ++i) derivative[i-1] = (double)i*p[i];
    size_t n = degree > 1 ? roots(derivative,degree-1,critical) : 0;
    for (size_t i = 0; i < n; ++i) bounds[i+1] = critical[i];
    bounds[n+1] = 1;
    size_t count = 0;
    for (size_t i = 0; i <= n; ++i) {
        double a = bounds[i], b = bounds[i+1], fa = polynomial(p,degree,a), fb = polynomial(p,degree,b);
        double candidate = -1;
        if (a > 0 && fabs(fa) <= 1e-14) candidate = a;
        if (candidate >= 0 && count < degree && (!count || fabs(candidate-out[count-1]) > 1e-12)) out[count++] = candidate;
        if (fa*fb < 0) {
            for (size_t step = 0; step < 60; ++step) {
                double mid = (a+b)/2, fm = polynomial(p,degree,mid);
                if (fm == 0) { a = b = mid; break; }
                if ((fa < 0) == (fm < 0)) { a = mid; fa = fm; } else b = mid;
            }
            candidate = (a+b)/2;
            if (candidate > 0 && candidate < 1 && count < degree && (!count || fabs(candidate-out[count-1]) > 1e-12)) out[count++] = candidate;
        }
    }
    return count;
}
static bool normal_extrema(const double n[2], const double moment[3], double area,
                           double modulus, CoreStructuralMemberResult *r) {
    for (int side = -1; side <= 1; side += 2) {
        double p[3] = {cs_frame_normal_stress_assumed_si(n[0],area)+cs_frame_bending_stress_assumed_si(side*moment[0],modulus),
            cs_frame_normal_stress_assumed_si(n[1],area)+cs_frame_bending_stress_assumed_si(side*moment[1],modulus),cs_frame_bending_stress_assumed_si(side*moment[2],modulus)};
        for (size_t i = 0; i < 3; ++i) if (!isfinite(p[i])) return false;
        if (!isfinite(2*p[2])) return false;
        double derivative[2] = {p[1],2*p[2]}, candidates[5] = {0,1}, interior[3];
        size_t count = roots(derivative,1,interior);
        for (size_t i = 0; i < count; ++i) candidates[i+2] = interior[i];
        for (size_t i = 0; i < count+2; ++i) {
            double stress = polynomial(p,2,candidates[i]);
            r->max_tension_pa = fmax(r->max_tension_pa,stress);
            r->max_compression_pa = fmax(r->max_compression_pa,-stress);
        }
    }
    return true;
}
static CoreStructuralStatus recover_member(const CoreStructuralModel *m, CsFrameWorkspace *w,
                                           size_t index, CoreStructuralFrameResult *result, double *distributed_work,
                                           CoreStructuralDiagnostic *d) {
    CsFrameCompiled *c = &w->compiled; const CsFrameElement *e = &c->elements[index];
    const CoreStructuralMember *member = &m->members[c->member_order[index]];
    const CoreStructuralSection *sec = &m->sections[cs_find(m->sections,m->section_count,sizeof(m->sections[0]),member->section)];
    const CoreStructuralMaterial *mat = &m->materials[cs_find(m->materials,m->material_count,sizeof(m->materials[0]),member->material)];
    CoreStructuralMemberResult *r = &result->members[index]; memcpy(r->id,member->id,sizeof(r->id));
    size_t a = c->node_inverse[e->node_a]*3, b = c->node_inverse[e->node_b]*3;
    double *u=w->displacement, l=e->length;
    CsFrameWorldDofs dofs=cs_frame_world_dofs_assumed_order(a,b);
    CsFrameWorldCoordinates world; CsFrameLocalCoordinates member_local;
    CsFrameMemberBasis basis={e->cosine,e->sine};
    cs_frame_world_coordinates_restore_assumed_si(u,&dofs,&world);
    cs_frame_world_to_local_coordinates(&basis,&world,&member_local);
    double local[6];cs_frame_local_coordinates_pack_assumed_order(&member_local,local);
    if (e->release_a) local[2] = 0;
    if (e->release_b) local[5] = 0;
    CsPhysicalStiffness physical;
    CsPhysicalCoordinates coordinates;
    CsPhysicalLoads equivalent, elastic;
    cs_physical_dense_restore_assumed_si(e->local_stiffness, &physical);
    cs_physical_coordinates_restore_assumed_si(local, &coordinates);
    cs_physical_loads_restore_assumed_si(e->load, &equivalent);
    cs_physical_apply(&physical, &coordinates, &elastic);
    double applied[6]; cs_physical_loads_pack(&elastic, applied);
    double rhs[6];
    for (size_t i = 0; i < 6; ++i) rhs[i] = e->load[i]-applied[i];
    double rotation[2]; cs_released_rotations(e,rhs,rotation);
    if (e->release_a) local[2] = rotation[0];
    if (e->release_b) local[5] = rotation[1];
    r->end_rotations_rad[0] = local[2]; r->end_rotations_rad[1] = local[5];
    cs_physical_coordinates_restore_assumed_si(local, &coordinates);
    cs_physical_recover_end(&physical, &coordinates, &equivalent, &elastic);
    cs_physical_loads_pack(&elastic, r->end_forces);
    for (size_t i = 0; i < 6; ++i)
        if (!isfinite(r->end_forces[i])) return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,member->id,"Nonfinite recovered end force");
    double axial_bubble = e->qx*l*l/(2*e->ea), bubble = e->qy*l*l*l*l/(24*e->ei);
    double up[3] = {local[0],local[3]-local[0]+axial_bubble,-axial_bubble};
    double dv = local[4]-local[1]-local[2]*l-bubble;
    double dr = (local[5]-local[2])*l-4*bubble;
    double vp[5] = {local[1],local[2]*l,3*dv-dr,dr-2*dv,bubble};
    double n[2] = {e->ea/l*up[1],e->ea/l*2*up[2]};
    double moment[3] = {e->ei/l/l*2*vp[2],e->ei/l/l*6*vp[3],e->ei/l/l*12*vp[4]};
    double shear[2] = {e->ei/l/l/l*6*vp[3],e->ei/l/l/l*24*vp[4]};
    for (size_t i = 0; i < 5; ++i) if (!isfinite(vp[i])) return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,member->id,"Nonfinite interior deflection polynomial");
    for (size_t i = 0; i < 3; ++i) if (!isfinite(up[i]) || !isfinite(moment[i])) return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,member->id,"Nonfinite interior force polynomial");
    double area = sec->width_m*sec->height_m, modulus = area*sec->height_m/6;
    for (size_t i = 0; i < 2; ++i) if (!isfinite(n[i]) || !isfinite(shear[i]))
        return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,member->id,"Nonfinite axial/shear polynomial");
    memcpy(r->axial_force_coefficients_n,n,sizeof(n)); memcpy(r->shear_force_coefficients_n,shear,sizeof(shear));
    memcpy(r->bending_moment_coefficients_nm,moment,sizeof(moment));
    memcpy(r->axial_displacement_coefficients_m,up,sizeof(up)); memcpy(r->transverse_displacement_coefficients_m,vp,sizeof(vp));
    if (!normal_extrema(n,moment,area,modulus,r))
        return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,member->id,"Section stress coefficient overflow");
    r->max_shear_pa = 1.5*fmax(fabs(shear[0]),fabs(shear[0]+shear[1]))/area;
    r->tension_utilization = r->max_tension_pa/mat->allowable_tension_pa;
    r->compression_utilization = r->max_compression_pa/mat->allowable_compression_pa;
    r->shear_utilization = r->max_shear_pa/mat->allowable_shear_pa;
    double chord[5]; memcpy(chord,vp,sizeof(chord)); chord[0] = 0; chord[1] -= local[4]-local[1];
    for (size_t i = 0; i < 5; ++i) if (!isfinite(chord[i])) return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,member->id,"Nonfinite chord polynomial");
    double derivative[4] = {chord[1],2*chord[2],3*chord[3],4*chord[4]}, points[5] = {0,1}, interior[3];
    for (size_t i = 0; i < 4; ++i) if (!isfinite(derivative[i])) return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,member->id,"Deflection derivative overflow");
    size_t count = roots(derivative,3,interior);
    for (size_t i = 0; i < count; ++i) points[i+2] = interior[i];
    for (size_t i = 0; i < count+2; ++i) {
        double value = fabs(polynomial(chord,4,points[i]));
        if (value > r->max_chord_deflection_m) { r->max_chord_deflection_m = value; r->deflection_location_m = points[i]*l; }
    }
    r->deflection_limit_assessed = member->deflection_limit_m > 0;
    r->deflection_utilization = r->deflection_limit_assessed ? r->max_chord_deflection_m/member->deflection_limit_m : 0;
    r->limits_exceeded = r->tension_utilization > 1 || r->compression_utilization > 1 || r->shear_utilization > 1 || r->deflection_utilization > 1;
    const double xi[3] = {-0.77459666924148337704,0,0.77459666924148337704};
    const double weights[3] = {5.0/9,8.0/9,5.0/9};
    for (size_t i = 0; i < 3; ++i) {
        double x = (xi[i]+1)/2, nx = polynomial(n,1,x), mx = polynomial(moment,2,x);
        result->member_strain_energy_j += cs_frame_member_energy_quadrature(l,weights[i],nx,mx,e->ea,e->ei);
        *distributed_work += cs_frame_distributed_work_quadrature(l,weights[i],e->qx,polynomial(up,2,x),e->qy,polynomial(vp,4,x));
    }
    const double values[] = {r->max_tension_pa,r->max_compression_pa,r->max_shear_pa,r->tension_utilization,r->compression_utilization,
        r->shear_utilization,r->deflection_utilization,r->max_chord_deflection_m,result->member_strain_energy_j,*distributed_work};
    for (size_t i = 0; i < sizeof(values)/sizeof(values[0]); ++i) if (!isfinite(values[i]))
        return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,member->id,"Nonfinite recovered stress, utilization or energy");
    return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus cs_frame_recover(const CoreStructuralModel *m, CsFrameWorkspace *w,
                                     CoreStructuralFrameResult *r, CoreStructuralDiagnostic *d) {
    CsFrameCompiled *c = &w->compiled; double work = 0;
    r->member_count = m->member_count; r->connection_count = m->connection_count;
    r->algebraic_strain_energy_j = r->strain_energy_j; r->algebraic_external_work_j = r->external_work_j;
    for (size_t i = 0; i < m->member_count; ++i) {
        CoreStructuralStatus s = recover_member(m,w,i,r,&work,d); if (s != CORE_STRUCTURAL_OK) return s;
        r->limits_exceeded |= r->members[i].limits_exceeded;
    }
    for (size_t i = 0; i < m->load_count; ++i) {
        const CoreStructuralLoad *v = &m->loads[c->load_order[i]];
        if (v->kind != CORE_STRUCTURAL_NODAL) continue;
        size_t a = c->node_inverse[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->target)]*3;
        for (size_t j = 0; j < 3; ++j) work += cs_frame_endpoint_assumed_si(j,v->components[j],w->displacement[a+j]);
    }
    for (size_t i = 0; i < m->connection_count; ++i) {
        const CoreStructuralConnection *v = &m->connections[c->connection_order[i]];
        CoreStructuralConnectionResult *out = &r->connections[i]; memcpy(out->id,v->id,sizeof(out->id));
        size_t a = c->node_inverse[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node_a)]*3;
        size_t b = c->node_inverse[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node_b)]*3;
        out->force_assessed = v->kind == CORE_STRUCTURAL_ELASTIC || v->kind == CORE_STRUCTURAL_RELEASED;
        for (size_t j = 0; j < 3; ++j) {
            out->relative_displacement[j] = w->displacement[b+j]-w->displacement[a+j];
            if (v->kind == CORE_STRUCTURAL_ELASTIC && (v->dof_mask & (1u << j))) {
                out->force_on_a[j] = v->stiffness[j]*out->relative_displacement[j];
                r->connection_strain_energy_j += cs_frame_joint_energy_assumed_linear(j,out->force_on_a[j],out->relative_displacement[j]);
                if (v->force_limits[j] > 0) { out->force_limit_mask |= 1u << j; out->utilization[j] = fabs(out->force_on_a[j])/v->force_limits[j]; }
            }
            if (!isfinite(out->force_on_a[j]) || !isfinite(out->relative_displacement[j]) || !isfinite(out->utilization[j]))
                return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,v->id,"Nonfinite joint recovery");
            out->limits_exceeded |= out->utilization[j] > 1;
        }
        r->limits_exceeded |= out->limits_exceeded;
    }
    for (size_t i = 0; i < r->node_count; ++i) r->max_nodal_translation_m = fmax(r->max_nodal_translation_m,hypot(r->nodes[i].ux_m,r->nodes[i].uy_m));
    r->strain_energy_j = cs_frame_elastic_sum(cs_frame_elastic_restore_assumed_linear(r->member_strain_energy_j),
        cs_frame_elastic_restore_assumed_linear(r->connection_strain_energy_j)); r->external_work_j = work;
    if (!isfinite(r->strain_energy_j) || !isfinite(work) || !isfinite(r->max_nodal_translation_m) ||
        fabs(2*r->strain_energy_j-work) > 1e-12+1e-8*fmax(fabs(2*r->strain_energy_j),fabs(work)))
        return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Recovered physical energy/work acceptance failed");
    return CORE_STRUCTURAL_OK;
}
