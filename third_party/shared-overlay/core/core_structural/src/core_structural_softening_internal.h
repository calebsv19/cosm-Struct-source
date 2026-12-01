#ifndef CORE_STRUCTURAL_SOFTENING_INTERNAL_H
#define CORE_STRUCTURAL_SOFTENING_INTERNAL_H
#include "core_structural_softening.h"
#include "core_structural_internal.h"
CoreStructuralStatus cs_softening_state(const CoreStructuralSofteningMaterial *,double,double,uint64_t,uint32_t,CoreStructuralSofteningState *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_softening_validate(const CoreStructuralSofteningSnapshot *,CoreStructuralDiagnostic *);
bool cs_softening_same(const CoreStructuralSofteningState *,const CoreStructuralSofteningState *);
#endif
