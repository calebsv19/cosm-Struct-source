#ifndef SS_SCENE_EXPERIMENT_H
#define SS_SCENE_EXPERIMENT_H
#include "core_structural.h"
#include "core_structural_plate.h"
#include "cJSON.h"
#include "assessment.h"
#include "../materials/profile.h"
#define SS_SCENE_PATH 64u
typedef struct SSScene {
 SSMaterialProfile material_profile;
 SSAssessment assessment;
 bool vibration;double dt,crossing,ringdown,alpha_m,beta_k;
 bool surface;double position_y,origin_x,origin_y,width,depth,patch_width,patch_depth;
 CoreStructuralModel model;
 char title[96];size_t count,member[SS_SCENE_PATH];double length[SS_SCENE_PATH],total,force,position,maximum;
} SSScene;
typedef struct SSSceneResult {
 SSMaterialProfile material_profile;
 SSAssessmentResult assessment;
 bool vibration;double physical_time,kinetic_energy;
 bool surface;double position_y,pressure,patch[4];CoreStructuralModel model;union {CoreStructuralFrameResult result;CoreStructuralPlateResult plate;};
 double force,position,x,y,max_stress,max_displacement;char governing[96];
} SSSceneResult;
bool ss_vibration_decode(const cJSON *,SSScene *,CoreStructuralDiagnostic *);
bool ss_surface_decode(const cJSON *,SSScene *,CoreStructuralDiagnostic *);
bool ss_surface_solve(const SSScene *,double,double,double,SSSceneResult *,CoreStructuralDiagnostic *);
cJSON *ss_surface_limits_json(const SSSceneResult *);
cJSON *ss_surface_result_json(const SSSceneResult *);
bool ss_scene_decode(const cJSON *,SSScene *,CoreStructuralDiagnostic *);
cJSON *ss_scene_read(const char *,SSScene *,CoreStructuralDiagnostic *);
bool ss_scene_map(const SSScene *,double,double,CoreStructuralModel *,double *,double *,CoreStructuralDiagnostic *);
bool ss_scene_solve(const SSScene *,double,double,SSSceneResult *,CoreStructuralDiagnostic *);
cJSON *ss_scene_result_json(const SSSceneResult *);
#endif
