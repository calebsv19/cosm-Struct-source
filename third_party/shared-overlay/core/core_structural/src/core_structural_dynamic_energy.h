/* Private accepted-step energy arithmetic. Matrices and DOF/basis restoration
 * remain explicit raw boundaries. No constitutive law, storage ABI or heat
 * conversion is introduced; generic energy is not an inferred energy form. */
#ifndef CORE_STRUCTURAL_DYNAMIC_ENERGY_H
#define CORE_STRUCTURAL_DYNAMIC_ENERGY_H
#include "core_structural_frame_physical.h"
#include <stdbool.h>
#include <stdbool.h>
#if defined(__FISICS__) && defined(CORE_STRUCTURAL_PHYSICAL_SEMANTICS)
#define DE_KIND(v) FISICS_QUANTITY_KIND(v)
#else
#define DE_KIND(v)
#endif
#define DE_E CS_PHYSICAL_DIM(energy) DE_KIND("quantity.energy")
#define DE_V CS_PHYSICAL_DIM(length/time) DE_KIND("quantity.velocity")
#define DE_W CS_PHYSICAL_DIM(1/time) DE_KIND("quantity.angular_rate")
#define DE_M CS_PHYSICAL_DIM(mass) DE_KIND("quantity.mass")
#define DE_I CS_PHYSICAL_DIM(mass*length*length) DE_KIND("quantity.moment_of_inertia")
#define DE_T CS_PHYSICAL_DIM(time) DE_KIND("quantity.duration")
#define DE_A CS_PHYSICAL_DIM(1/time) DE_KIND("quantity.inverse_duration")
#define DE_R CS_PHYSICAL_DIM(1) DE_KIND("quantity.ratio")
static inline double DE_E cs_de_kinetic_tt(double vi DE_V,double mass DE_M,double vj DE_V){double half DE_R=.5;return half*vi*mass*vj;}
static inline double DE_E cs_de_kinetic_rr(double vi DE_W,double mass DE_I,double vj DE_W){double half DE_R=.5;return half*vi*mass*vj;}
/* Cross-block terms retain dimensional checking; no homogeneous physical kind
 * is invented for mixed generalized inertia. Selected elastic portal is diagonal. */
static inline double CS_PHYSICAL_DIM(energy) cs_de_kinetic_tr(double vi CS_PHYSICAL_DIM(length/time),double mass CS_PHYSICAL_DIM(mass*length),double vj CS_PHYSICAL_DIM(1/time)){return .5*vi*mass*vj;}
static inline double CS_PHYSICAL_DIM(energy) cs_de_kinetic_rt(double vi CS_PHYSICAL_DIM(1/time),double mass CS_PHYSICAL_DIM(mass*length),double vj CS_PHYSICAL_DIM(length/time)){return .5*vi*mass*vj;}
static inline double DE_E cs_de_damping_tt(double dt DE_T,double alpha DE_A,double oi DE_V,double vi DE_V,double mass DE_M,double oj DE_V,double vj DE_V){double quarter DE_R=.25;return dt*alpha*quarter*(oi+vi)*mass*(oj+vj);}
static inline double DE_E cs_de_damping_rr(double dt DE_T,double alpha DE_A,double oi DE_W,double vi DE_W,double mass DE_I,double oj DE_W,double vj DE_W){double quarter DE_R=.25;return dt*alpha*quarter*(oi+vi)*mass*(oj+vj);}
static inline double CS_PHYSICAL_DIM(energy) cs_de_damping_tr(double dt CS_PHYSICAL_DIM(time),double alpha CS_PHYSICAL_DIM(1/time),double oi CS_PHYSICAL_DIM(length/time),double vi CS_PHYSICAL_DIM(length/time),double mass CS_PHYSICAL_DIM(mass*length),double oj CS_PHYSICAL_DIM(1/time),double vj CS_PHYSICAL_DIM(1/time)){return dt*alpha*.25*(oi+vi)*mass*(oj+vj);}
static inline double CS_PHYSICAL_DIM(energy) cs_de_damping_rt(double dt CS_PHYSICAL_DIM(time),double alpha CS_PHYSICAL_DIM(1/time),double oi CS_PHYSICAL_DIM(1/time),double vi CS_PHYSICAL_DIM(1/time),double mass CS_PHYSICAL_DIM(mass*length),double oj CS_PHYSICAL_DIM(length/time),double vj CS_PHYSICAL_DIM(length/time)){return dt*alpha*.25*(oi+vi)*mass*(oj+vj);}
static inline double DE_E cs_de_translation_work(double old CS_PHYSICAL_DIM(force) DE_KIND("quantity.force"),double now CS_PHYSICAL_DIM(force) DE_KIND("quantity.force"),double left CS_PHYSICAL_DIM(length) DE_KIND("quantity.displacement"),double right CS_PHYSICAL_DIM(length) DE_KIND("quantity.displacement")){double half DE_R=.5;return cs_physical_translation_work(half*(old+now),right-left);}
static inline double DE_E cs_de_rotation_work(double old CS_PHYSICAL_DIM(energy) DE_KIND("quantity.torque"),double now CS_PHYSICAL_DIM(energy) DE_KIND("quantity.torque"),double left CS_PHYSICAL_DIM(1) DE_KIND("quantity.angle"),double right CS_PHYSICAL_DIM(1) DE_KIND("quantity.angle")){double half DE_R=.5;return cs_physical_rotation_work(half*(old+now),right-left);}
static inline double DE_E cs_de_balance(double current DE_E,double initial DE_E,double kinetic DE_E,double damping DE_E,double external DE_E){return current-initial+kinetic+damping-external;}
/* Raw adapters restore declared admitted SI/DOF meaning, and must not pass
 * whole-function physical strict coverage. They preserve original grouping. */
static inline double cs_de_kinetic(unsigned i,unsigned j,double vi,double mass,double vj){return i%3==2?(j%3==2?cs_de_kinetic_rr(vi,mass,vj):cs_de_kinetic_rt(vi,mass,vj)):(j%3==2?cs_de_kinetic_tr(vi,mass,vj):cs_de_kinetic_tt(vi,mass,vj));}
static inline double cs_de_damping(unsigned i,unsigned j,double dt,double alpha,double oi,double vi,double mass,double oj,double vj){return i%3==2?(j%3==2?cs_de_damping_rr(dt,alpha,oi,vi,mass,oj,vj):cs_de_damping_rt(dt,alpha,oi,vi,mass,oj,vj)):(j%3==2?cs_de_damping_tr(dt,alpha,oi,vi,mass,oj,vj):cs_de_damping_tt(dt,alpha,oi,vi,mass,oj,vj));}
static inline double cs_de_work(unsigned i,bool forced,double old,double now,double left,double right){if(forced)return i%3==2?cs_de_rotation_work(old,now,left,right):cs_de_translation_work(old,now,left,right);return i%3==2?cs_physical_rotation_work(now,right-left):cs_physical_translation_work(now,right-left);}
#endif
