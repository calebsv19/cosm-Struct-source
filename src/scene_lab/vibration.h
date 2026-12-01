#ifndef SS_VIBRATION_H
#define SS_VIBRATION_H
#include "scene.h"
#include "core_structural_transient.h"
#define SS_VIBRATION_NODES 64u
#define SS_VIBRATION_MEMBERS 64u
#define SS_VIBRATION_SAMPLES 401u
typedef struct SSVibrationFrame {
 uint64_t tick;double time,force,position,x,y,strain,kinetic,dissipated,work,balance,residual,max_displacement,max_stress,reaction_y,inertia_y,damping_y;
 double u[64][3],v[64][3],a[64][3],local[64][6],end[64][6],stress[64];
} SSVibrationFrame;
typedef struct SSVibrationRun {size_t count;SSVibrationFrame frames[SS_VIBRATION_SAMPLES];} SSVibrationRun;
typedef bool (*SSVibrationCancel)(void *);
double ss_vibration_crossing_max(const SSScene *);
bool ss_vibration_run(const SSScene *,SSVibrationRun **,SSVibrationCancel,void *,CoreStructuralDiagnostic *);
void ss_vibration_present(const SSScene *,const SSVibrationFrame *,SSSceneResult *);
cJSON *ss_vibration_json(const SSScene *,const SSVibrationRun *);
#endif
