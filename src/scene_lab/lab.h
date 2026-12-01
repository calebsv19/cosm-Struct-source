#ifndef SS_SCENE_LAB_H
#define SS_SCENE_LAB_H
#include "scene.h"
#include "vibration.h"
#include "../beam_view/view.h"
#include <pthread.h>
#include "../beam_lab/ordinary_ui.h"
typedef struct SSSceneLab {
 SSOrdinaryUi ordinary;bool open_browser;
 SSVibrationRun *vibration_run,*completed_vibration;double playback_time;size_t playback_frame;bool playing;
 pthread_t thread;pthread_mutex_t mutex;pthread_cond_t changed;
 bool started,stopping,pending,ready,completed_ok,has_result;
 SSScene requested_scene,job_scene,completed_scene,accepted_scene;
 SSSceneResult completed,accepted;
 SSScene *worker_scene;SSSceneResult *worker_result;
 uint64_t requested_revision,job_revision,completed_revision,accepted_revision,minimum_revision;
 bool has_peak_serviceability;double peak_serviceability,peak_serviceability_position,peak_serviceability_y,peak_serviceability_force;
 double force,position,position_y,magnification,seconds,peak_stress,peak_position,peak_displacement;uint64_t sweep_minimum;unsigned sweep_samples;bool collecting,sweep_complete;unsigned slider,published;bool sweeping;
 cJSON *document;char path[4096],error[192],completed_error[192];
} SSSceneLab;
bool ss_vibration_event(SSSceneLab *,const SDL_Event *,int);
void ss_vibration_display(SSSceneLab *);
void ss_vibration_advance(SSSceneLab *,double);
SSSceneLab *ss_scene_lab_create(void);
void ss_scene_lab_destroy(SSSceneLab *);
bool ss_scene_lab_open(SSSceneLab *,const char *);
bool ss_scene_lab_save(SSSceneLab *,const char *);
bool ss_scene_lab_set_xy(SSSceneLab *,double,double,double);
bool ss_surface_draw(KitRenderContext *,SSSceneLab *,int,int);
bool ss_scene_lab_set(SSSceneLab *,double,double);
bool ss_scene_lab_thickness(SSSceneLab *,double);
void ss_scene_lab_poll(SSSceneLab *);
bool ss_scene_lab_event(SSSceneLab *,const SDL_Event *,int);
void ss_scene_lab_advance(SSSceneLab *,double);
bool ss_scene_lab_draw(KitRenderContext *,SSSceneLab *,int,int);
cJSON *ss_scene_lab_readback(const SSSceneLab *);
#endif
