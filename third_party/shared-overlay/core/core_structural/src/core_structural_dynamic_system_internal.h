#ifndef CORE_STRUCTURAL_DYNAMIC_SYSTEM_INTERNAL_H
#define CORE_STRUCTURAL_DYNAMIC_SYSTEM_INTERNAL_H
#include "core_structural_dynamic_system.h"
#include "core_structural_internal.h"
struct CoreStructuralDynamicSystem { CoreStructuralDynamicView view;double *data;size_t *indices;CoreStructuralMembraneMesh *mesh;CoreStructuralDynamicDof *order; };
typedef struct SdFactorWork {size_t stored_lower_entries,dot_products,dense_dot_products;} SdFactorWork;
CoreStructuralStatus sd_skyline_factor(const double *,size_t,double *,SdFactorWork *,CoreStructuralDiagnostic *);
CoreStructuralStatus sd_solve_scratch(const double *,const double *,size_t,double *,double *,CoreStructuralDiagnostic *);
CoreStructuralStatus sd_factor(const double *,size_t,double *,CoreStructuralDiagnostic *);
CoreStructuralStatus sd_solve(const double *,const double *,size_t,double *,CoreStructuralDiagnostic *);
CoreStructuralStatus sd_panel(const CoreStructuralModel *,CoreStructuralDynamicSystem *,CoreStructuralDiagnostic *);
CoreStructuralStatus sd_allocate(CoreStructuralDynamicSystem *,size_t n,size_t full,size_t terms,CoreStructuralDiagnostic *);
#endif
