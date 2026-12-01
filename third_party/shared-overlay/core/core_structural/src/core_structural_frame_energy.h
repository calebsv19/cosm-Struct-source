/* Private static-frame energy accounting. Raw SI/frame/constitutive admission
 * is explicit below; specific energy forms are never inferred from bare joules.
 * Endpoint work is F_final.u, not path-integrated work. No transfer is declared. */
#ifndef CORE_STRUCTURAL_FRAME_ENERGY_H
#define CORE_STRUCTURAL_FRAME_ENERGY_H
#include "core_structural_frame_physical.h"
#if defined(__FISICS__) && defined(CORE_STRUCTURAL_PHYSICAL_SEMANTICS)
#define CS_FRAME_ENERGY_FORM(v) [[fisics::energy_form(v)]]
#else
#define CS_FRAME_ENERGY_FORM(v)
#endif
#define CS_FRAME_ENERGY CS_PHYSICAL_DIM(energy) CS_PHYSICAL_KIND("quantity.energy")
#define CS_FRAME_ELASTIC CS_FRAME_ENERGY CS_FRAME_ENERGY_FORM("energy.elastic")

/* Both components store elastic energy. Component identity is a separate
 * accounting responsibility, checked against the independent solver oracle. */
static inline double CS_FRAME_ELASTIC
cs_frame_elastic_sum(double member CS_FRAME_ELASTIC, double joint CS_FRAME_ELASTIC) {
    return member+joint;
}
/* Strict checking must refuse this restoration even with trust permissions.
 * The admitted linear-elastic constitutive equation and SI input ownership,
 * not an energy-form conversion, justify classification at this boundary. */
static inline double CS_FRAME_ELASTIC
cs_frame_elastic_restore_assumed_linear(double value) { return value; }

/* DOF-selected restoration stays outside the checked contraction kernel.
 * Translational entries are forces/displacements; rotational entries are
 * torques/angles. No homogeneous metadata is attached to mixed public arrays. */
static inline double CS_FRAME_ENERGY
cs_frame_endpoint_assumed_si(unsigned dof, double load, double displacement) {
    if (dof == 2) {
        double moment CS_PHYSICAL_DIM(force*length) CS_PHYSICAL_KIND("quantity.torque") = load;
        double angle CS_PHYSICAL_DIM(scalar) CS_PHYSICAL_KIND("quantity.angle") = displacement;
        return cs_physical_rotation_work(moment,angle);
    }
    double force CS_PHYSICAL_DIM(force) CS_PHYSICAL_KIND("quantity.force") = load;
    double distance CS_PHYSICAL_DIM(length) CS_PHYSICAL_KIND("quantity.displacement") = displacement;
    return cs_physical_translation_work(force,distance);
}
/* Preserve (.5*u)*internal in publication and (.5*force)*relative in joints.
 * Passing the half-scaled factor into the checked contraction preserves the
 * old floating-point evaluation order. Classification remains explicit. */
static inline double cs_frame_algebraic_energy_assumed_linear(unsigned dof, double displacement, double internal) {
    return cs_frame_endpoint_assumed_si(dof,internal,0.5*displacement);
}
static inline double cs_frame_joint_energy_assumed_linear(unsigned dof, double force, double relative) {
    return cs_frame_endpoint_assumed_si(dof,.5*force,relative);
}
/* Three-point Gauss contribution, including Jacobian and 1/2 strain-energy
 * factor. Dimensions are checked; constitutive identity and raw polynomial
 * coefficients remain an explicitly refused physical-semantic boundary. */
static inline double CS_PHYSICAL_DIM(energy)
cs_frame_member_energy_quadrature(
    double length CS_PHYSICAL_DIM(length), double weight CS_PHYSICAL_DIM(scalar),
    double axial CS_PHYSICAL_DIM(force), double moment CS_PHYSICAL_DIM(force*length),
    double ea CS_PHYSICAL_DIM(force), double ei CS_PHYSICAL_DIM(force*length*length)) {
    return length*weight/4*(axial*axial/ea+moment*moment/ei);
}
static inline double CS_PHYSICAL_DIM(energy)
cs_frame_distributed_work_quadrature(
    double length CS_PHYSICAL_DIM(length), double weight CS_PHYSICAL_DIM(scalar),
    double qx CS_PHYSICAL_DIM(force/length), double ux CS_PHYSICAL_DIM(length),
    double qy CS_PHYSICAL_DIM(force/length), double uy CS_PHYSICAL_DIM(length)) {
    return length*weight/2*(qx*ux+qy*uy);
}
/* Stress helpers are the existing checked pressure contracts. Polynomial
 * restoration is audited here rather than treated as inferred provenance. */
static inline double cs_frame_normal_stress_assumed_si(double n, double area) {
    double force CS_PHYSICAL_DIM(force) CS_PHYSICAL_KIND("quantity.force") = n;
    double section CS_PHYSICAL_DIM(area) CS_PHYSICAL_KIND("quantity.area") = area;
    return cs_physical_normal_stress(force,section);
}
static inline double cs_frame_bending_stress_assumed_si(double m, double modulus) {
    double moment CS_PHYSICAL_DIM(force*length) CS_PHYSICAL_KIND("quantity.torque") = m;
    double section CS_PHYSICAL_DIM(length*length*length) CS_PHYSICAL_KIND("quantity.section_modulus") = modulus;
    return cs_physical_bending_stress(moment,section);
}
#endif
