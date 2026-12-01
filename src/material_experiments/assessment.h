#ifndef SS_MATERIAL_ASSESSMENT_H
#define SS_MATERIAL_ASSESSMENT_H
#include "cJSON.h"
#include "core_structural_damage_onset.h"
typedef struct SSMaterialLimits {double deflection,tension,compression,initiation;char source[256],notes[256];} SSMaterialLimits;
struct SSPlasticFrameDocument;
cJSON *ss_material_onset_json(const CoreStructuralDamageOnset *);
cJSON *ss_material_assessment(const struct SSPlasticFrameDocument *,const CoreStructuralPlasticFrameResult *);
bool ss_comparison_beam_decode(const cJSON *,struct SSPlasticFrameDocument *,CoreStructuralDiagnostic *);
struct SSLab;
bool ss_material_beam_edit(struct SSLab *,const char *,double);
#endif
