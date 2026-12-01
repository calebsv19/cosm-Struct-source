#ifndef CORE_STRUCTURAL_DYNAMIC_INTERNAL_H
#define CORE_STRUCTURAL_DYNAMIC_INTERNAL_H
#include "core_structural_dynamic.h"
#include "core_structural_frame_internal.h"
typedef struct CdMember { char id[48]; size_t dofs[6]; CsFrameElement element; double local_load[6]; } CdMember;
struct CoreStructuralFrameOperators {
    CoreStructuralFrameOperatorView view;
    CoreStructuralDynamicCoordinate order[CORE_STRUCTURAL_FRAME_DYNAMIC_COORDINATES];
    size_t member_count;
    CdMember members[CORE_STRUCTURAL_MEMBER_CAPACITY];
    double *storage;
};
CoreStructuralStatus cd_compile(const CoreStructuralModel *,const CoreStructuralFrameInertia *,
    CsFrameCompiled *,CoreStructuralFrameOperators *,CoreStructuralDiagnostic *);
CoreStructuralStatus cd_assemble(const CoreStructuralModel *,const CoreStructuralFrameInertia *,
    const CsFrameCompiled *,CoreStructuralFrameOperators *,CoreStructuralDiagnostic *);
CoreStructuralStatus cd_mass(const CoreStructuralModel *,const CoreStructuralMember *,
    const CsFrameElement *,bool axial,double out[36],double *total,CoreStructuralDiagnostic *);
void cd_axial_mass(double,double [36]);
void cd_transform(const CsFrameElement *,const double local[36],double global[36]);
void cd_consistent_mass(const CsFrameElement *,double,double [36]);
#endif
