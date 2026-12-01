#ifndef SS_MATERIAL_PROFILE_H
#define SS_MATERIAL_PROFILE_H
#include "core_structural.h"
#include "core_structural_fiber_thermal.h"
#include "cJSON.h"
/* Value-owned, bounded authoring metadata; no constitutive law here. */
typedef struct SSMaterialProfile {
 bool enabled,steel;
 char id[48],name[80],source[256],notes[256],target[48];
 CoreStructuralUniaxialMaterial uniaxial;
 double reference_k,expansion_per_k;
 CoreStructuralMaterial panel;
} SSMaterialProfile;
bool ss_material_profile_decode(const cJSON *,SSMaterialProfile *);
bool ss_material_assignment(const cJSON *,const char *,bool,SSMaterialProfile *,CoreStructuralDiagnostic *);
cJSON *ss_material_profile_json(const SSMaterialProfile *);
cJSON *ss_material_assignment_json(const SSMaterialProfile *);
cJSON *ss_material_panel_json(const SSMaterialProfile *);
void ss_material_beam_model(const SSMaterialProfile *,unsigned,CoreStructuralFiberBeamModel *,CoreStructuralFiberThermalLaw *);
#endif
