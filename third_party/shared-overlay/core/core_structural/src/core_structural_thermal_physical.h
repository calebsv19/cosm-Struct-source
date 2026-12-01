/* Private spatial prescribed-temperature arithmetic. Public records remain raw
 * ABI-compatible C. SI/constitutive and local-basis restoration is declared;
 * selected arithmetic is checked separately from these ingress boundaries. */
#ifndef CORE_STRUCTURAL_THERMAL_PHYSICAL_H
#define CORE_STRUCTURAL_THERMAL_PHYSICAL_H
#include "core_structural_frame_energy.h"
#if defined(__FISICS__) && defined(CORE_STRUCTURAL_PHYSICAL_SEMANTICS)
#define SF_TH_ORIGIN(v) FISICS_PHYSICAL_ORIGIN(v)
#else
#define SF_TH_ORIGIN(v)
#endif
#define SF_TH_T CS_PHYSICAL_DIM(temperature) CS_PHYSICAL_KIND("quantity.temperature.absolute") SF_TH_ORIGIN("origin.kelvin.zero")
#define SF_TH_D CS_PHYSICAL_DIM(temperature) CS_PHYSICAL_KIND("quantity.temperature.difference")
#define SF_TH_A CS_PHYSICAL_DIM(1/temperature) CS_PHYSICAL_KIND("quantity.thermal_expansion_coefficient")
#define SF_TH_E CS_PHYSICAL_DIM(1) CS_PHYSICAL_KIND("quantity.mechanical_strain")
#define SF_TH_U CS_PHYSICAL_DIM(length) CS_PHYSICAL_KIND("quantity.displacement")
#define SF_TH_L CS_PHYSICAL_DIM(length) CS_PHYSICAL_KIND("quantity.geometric_length")
#define SF_TH_P CS_PHYSICAL_DIM(pressure) CS_PHYSICAL_KIND("quantity.pressure")
#define SF_TH_AREA CS_PHYSICAL_DIM(area) CS_PHYSICAL_KIND("quantity.area")
#define SF_TH_F CS_PHYSICAL_DIM(force) CS_PHYSICAL_KIND("quantity.force")
#define SF_TH_K CS_PHYSICAL_DIM(force/length) CS_PHYSICAL_KIND("quantity.translational_stiffness")
#define SF_TH_R CS_PHYSICAL_DIM(1) CS_PHYSICAL_KIND("quantity.angle")
#define SF_TH_KR CS_PHYSICAL_DIM(energy) CS_PHYSICAL_KIND("quantity.rotational_stiffness")
static inline double SF_TH_E sf_th_eigenstrain(double t SF_TH_T,double ref SF_TH_T,double alpha SF_TH_A) { return alpha*(t-ref); }
static inline double SF_TH_F sf_th_force(double young SF_TH_P,double area SF_TH_AREA,double strain SF_TH_E) { return (young*area)*strain; }
static inline double SF_TH_E sf_th_total(double right SF_TH_U,double left SF_TH_U,double length SF_TH_L) { return (right-left)/length; }
static inline double SF_TH_E sf_th_elastic(double total SF_TH_E,double thermal SF_TH_E) { return total-thermal; }
static inline double SF_TH_U sf_th_axial(double right SF_TH_U,double left SF_TH_U,double strain SF_TH_E,double length SF_TH_L) { return (right-left)-strain*length; }
/* Exact original (.5*k)*u*u grouping. A mixed 12-DOF array is never assigned
 * one force or displacement kind. DOF/basis/linear-elastic classification is
 * an independently tested declared restoration in sf_thermal_recover. */
static inline double CS_FRAME_ENERGY sf_th_translation_energy(double k SF_TH_K,double u SF_TH_U) { double half CS_PHYSICAL_DIM(1) CS_PHYSICAL_KIND("quantity.ratio")=.5; return cs_physical_translation_work(half*k*u,u); }
static inline double CS_FRAME_ENERGY sf_th_rotation_energy(double k SF_TH_KR,double u SF_TH_R) { double half CS_PHYSICAL_DIM(1) CS_PHYSICAL_KIND("quantity.ratio")=.5; return cs_physical_rotation_work(half*k*u,u); }
/* Bending completed-square quadrature retains its original grouping. Its
 * raw EB-coefficient/basis classification is declared; dimensions are checked. */
static inline double CS_PHYSICAL_DIM(energy) sf_th_bending_energy(double k CS_PHYSICAL_DIM(force/length),double b CS_PHYSICAL_DIM(length),double length CS_PHYSICAL_DIM(length),double rotation CS_PHYSICAL_DIM(1)) { return k*(.5*b*b+length*length*rotation*rotation/24); }
static inline double CS_FRAME_ELASTIC sf_th_elastic_sum(double a CS_FRAME_ELASTIC,double b CS_FRAME_ELASTIC) { return a+b; }
#endif
