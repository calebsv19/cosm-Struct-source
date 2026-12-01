#ifndef CS_SOFTENING_BEAM_INTERNAL_H
#define CS_SOFTENING_BEAM_INTERNAL_H
#include "core_structural_softening_beam.h"
struct CoreStructuralSofteningBeam {
    CoreStructuralSofteningBeamModel model;
    CoreStructuralSoftening *points[32];
    CoreStructuralSofteningBeamResult accepted;
    bool busy;
};
CoreStructuralStatus cs_beam_separation_admit(const CoreStructuralSofteningBeamModel *,double *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_beam_separate(const CoreStructuralSofteningBeamModel *,CoreStructuralSoftening **,CoreStructuralSofteningBeamResult *,CoreStructuralSofteningBeamCancel,void *,CoreStructuralDiagnostic *);
#endif
