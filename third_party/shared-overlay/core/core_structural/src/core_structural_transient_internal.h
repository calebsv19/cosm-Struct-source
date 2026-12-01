#ifndef CORE_STRUCTURAL_TRANSIENT_INTERNAL_H
#define CORE_STRUCTURAL_TRANSIENT_INTERNAL_H
#include "core_structural_support_motion.h"
#include "core_structural_dynamic_system_internal.h"
struct CoreStructuralTransient {
    CoreStructuralDynamicSystem *system;
    CoreStructuralFrameOperators *frame;
    CoreStructuralModel *model;
    CoreStructuralTransientSettings settings;
    CoreStructuralTransientState accepted;
    void *validation_context;
    CoreStructuralStatus (*validate_candidate)(const CoreStructuralTransient *,const CoreStructuralTransientState *,CoreStructuralDiagnostic *);
    CoreStructuralTransientForce forcing;const void *forcing_context;
    double origin,initial_energy,full_initial_energy;
    size_t motion_count;
    CoreStructuralSupportMotion motions[8];
    double lift[8][CORE_STRUCTURAL_TRANSIENT_FULL];
    double *storage,*c,*factor,*full_k,*full_m,*full_f;
};
CoreStructuralStatus st_applied_force(const CoreStructuralTransient *,double,double,double *,CoreStructuralDiagnostic *);
CoreStructuralStatus st_full_operators(CoreStructuralTransient *,CoreStructuralDiagnostic *);
CoreStructuralStatus st_forces(const CoreStructuralTransient *,const CoreStructuralTransientState *,CoreStructuralTransientForces *,CoreStructuralDiagnostic *);
CoreStructuralStatus st_motion_patterns(CoreStructuralTransient *,CoreStructuralDiagnostic *);
CoreStructuralStatus st_motion_values(const CoreStructuralTransient *,double,double *,double *,double *,CoreStructuralDiagnostic *);
CoreStructuralStatus st_motion_force(const CoreStructuralTransient *,double,double,double *,CoreStructuralDiagnostic *);
CoreStructuralStatus st_motion_finish(const CoreStructuralTransient *,CoreStructuralTransientState *,CoreStructuralDiagnostic *);
#endif
