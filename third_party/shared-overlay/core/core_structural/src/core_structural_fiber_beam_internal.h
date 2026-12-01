#ifndef CORE_STRUCTURAL_FIBER_BEAM_INTERNAL_H
#define CORE_STRUCTURAL_FIBER_BEAM_INTERNAL_H
#include "core_structural_fiber_thermal.h"
#include "core_structural_internal.h"
struct CoreStructuralFiberBeam {
    CoreStructuralFiberBeamModel model;
    CoreStructuralUniaxial *points[256];
    CoreStructuralFiberBeamResult accepted;
    CoreStructuralFiberThermalLaw thermal_law;
    bool busy;
};
typedef struct CsFiberWork {
    /* Frame-only rotational laws. Internal scale: delta=5*strain, moment=stress,
     * E=5*K, H=5*Hrot, joint energy=5*uniaxial energy. Not a physical material. */
    CoreStructuralUniaxial *joint_points[8];
    CoreStructuralUniaxialTrial joint_trials[8];
    CoreStructuralUniaxial *points[256];
    CoreStructuralUniaxialTrial trials[256];
    double stiffness[27][27];
    CoreStructuralFiberBeamResult result;double incremental_potential_j;
} CsFiberWork;
typedef struct CsFiberSystem {
    size_t dofs;const bool *fixed;double force_scale,moment_scale;bool energy_line_search;
    const void *model;
    CoreStructuralStatus (*evaluate)(const void *,const CoreStructuralFiberBeamTarget *,CsFiberWork *,CoreStructuralDiagnostic *);
} CsFiberSystem;
CoreStructuralStatus cs_fiber_system_solve(const CsFiberSystem *,const CoreStructuralFiberBeamTarget *,CsFiberWork *,size_t,CoreStructuralFiberBeamCancel,void *,CoreStructuralDiagnostic *);
bool cs_fiber_cancel(CoreStructuralFiberBeamCancel,void *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_fiber_evaluate(const CoreStructuralFiberBeamModel *,const CoreStructuralFiberBeamTarget *,CsFiberWork *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_fiber_solve(const CoreStructuralFiberBeamModel *,const CoreStructuralFiberBeamTarget *,CsFiberWork *,size_t,CoreStructuralFiberBeamCancel,void *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_fiber_step(CoreStructuralFiberBeam *,uint64_t,const CoreStructuralFiberBeamTarget *,
    const CoreStructuralFiberTemperature *,size_t,CoreStructuralFiberBeamCancel,void *,CoreStructuralFiberBeamResult *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_fiber_temperature(const CoreStructuralFiberBeam *,const CoreStructuralFiberTemperature *,CoreStructuralFiberBeamResult *,CoreStructuralDiagnostic *);
#endif
