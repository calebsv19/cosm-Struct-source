#ifndef SS_ELASTIC_VIBRATION_EXPERIMENT_H
#define SS_ELASTIC_VIBRATION_EXPERIMENT_H
#include "../plastic_frame/document.h"
typedef struct SSElasticVibration {
 SSPlasticFrameDocument frame;
 CoreStructuralFrameMotionSettings settings;
 double amplitude[27],frequency_hz,force_until_s;
 uint64_t sample_stride;
} SSElasticVibration;
bool ss_ev_decode(const cJSON *,SSElasticVibration *,CoreStructuralDiagnostic *);
CoreStructuralStatus ss_ev_create(const SSElasticVibration *,CoreStructuralFrameVibration **,CoreStructuralDiagnostic *);
cJSON *ss_ev_result(const SSElasticVibration *,bool,CoreStructuralDiagnostic *);
#endif
