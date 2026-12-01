#ifndef SS_MATERIAL_BEAM_DOCUMENT_H
#define SS_MATERIAL_BEAM_DOCUMENT_H
#include "profile.h"
typedef struct SSMaterialBeam {SSMaterialProfile profile;char title[80];unsigned support;double force,temperature,gradient;} SSMaterialBeam;
cJSON *ss_experiment_read_json(const char *,CoreStructuralDiagnostic *);
bool ss_material_beam_decode(const cJSON *,SSMaterialBeam *,CoreStructuralDiagnostic *);
bool ss_material_beam_controls(const cJSON *,unsigned,double *,double *,double *);
cJSON *ss_material_beam_run(const SSMaterialBeam *,const cJSON *,CoreStructuralDiagnostic *);
#endif
