#ifndef SS_SCENE_ASSESSMENT_H
#define SS_SCENE_ASSESSMENT_H
#include "core_structural.h"
#include "cJSON.h"
struct SSScene;struct SSSceneResult;
typedef struct SSAssessment {
 bool enabled;char id[48],reference[3][48];size_t count,member[64];double bounds[4],limit;
} SSAssessment;
typedef struct SSAssessmentResult {
 bool available,surface;char id[48],entity[96],reference[3][48];
 double maximum,signed_value,absolute_maximum,x,y,station,reference_value,ux,uy,w,limit,reference_displacement[3];
} SSAssessmentResult;
bool ss_assessment_decode(const cJSON *,struct SSScene *,CoreStructuralDiagnostic *);
bool ss_assessment_frame(const struct SSScene *,struct SSSceneResult *,CoreStructuralDiagnostic *);
bool ss_assessment_surface(const struct SSScene *,struct SSSceneResult *,CoreStructuralDiagnostic *);
cJSON *ss_assessment_json(const SSAssessmentResult *);
#endif
