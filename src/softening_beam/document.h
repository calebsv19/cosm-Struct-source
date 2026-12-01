#ifndef SS_SOFTENING_BEAM_DOCUMENT_H
#define SS_SOFTENING_BEAM_DOCUMENT_H
#include "../materials/profile.h"
#include "core_structural_softening_beam.h"
typedef struct SSSofteningBeamDocument {
 CoreStructuralSofteningBeamModel model;SSMaterialProfile profile;
 char title[80],source[256],notes[256],separation_source[256],separation_notes[256];double width,depth,maximum,sag;
} SSSofteningBeamDocument;
bool ss_sb_decode(const cJSON *,SSSofteningBeamDocument *,CoreStructuralDiagnostic *);
cJSON *ss_sb_result(const SSSofteningBeamDocument *,const CoreStructuralSofteningBeamResult *);
cJSON *ss_sb_run(const SSSofteningBeamDocument *,const cJSON *,CoreStructuralDiagnostic *);
#endif
