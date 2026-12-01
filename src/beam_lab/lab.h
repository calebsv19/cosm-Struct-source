#ifndef SS_BEAM_LAB_H
#define SS_BEAM_LAB_H
#include "../beam_view/view.h"
#include <pthread.h>
#include "ordinary_ui.h"
#include "../materials/beam_document.h"
#define SS_LAB_PRESETS 29u
typedef struct SSLabPresetList {double top,row,height,content,maximum,scroll,thumb_height,thumb_top;} SSLabPresetList;
SSLabPresetList ss_lab_preset_list(int,unsigned,double);
int ss_lab_preset_hit(SSLabPresetList,int,unsigned);
double ss_lab_preset_thumb(SSLabPresetList,int);
typedef struct SSLabParameters {unsigned support;double load_n,position,temperature_c,gradient_k;bool plastic;uint64_t epoch;SSMaterialProfile material_profile;} SSLabParameters;
typedef struct SSLabSolution {SSLabParameters parameters;CoreStructuralFiberBeamModel model;CoreStructuralFiberThermalLaw law;CoreStructuralFiberBeamResult result;uint64_t revision,accepted_revision;bool ok;double peak_load;unsigned refused;char refusal[192],error[192];} SSLabSolution;
typedef struct SSLabWorker {
 pthread_t thread;pthread_mutex_t mutex;pthread_cond_t changed;
 bool started,stopping,ready;
 unsigned head,count;SSLabParameters queue[128];uint64_t queued_revision[128];
 uint64_t queued_epoch;bool queued_plastic;
 uint64_t revision;SSLabSolution completed;
} SSLabWorker;
typedef struct SSLab {
 struct SSSofteningBeamLab *softening_beam;bool softening_beam_mode;
 struct SSPlasticFrameLab *plastic_frame;bool plastic_frame_mode;
 SSOrdinaryUi ordinary;
 struct SSSceneLab *scene;bool scene_mode;
 SSLabWorker worker;SSBeamView view;
 SSLabParameters requested,accepted;
 uint64_t requested_revision,accepted_revision,settled_revision,minimum_revision;
 bool browser,history_mode,ramping,preset_drag;
 double preset_scroll;
 unsigned selected_preset,slider,requests,published,discarded,refused;
 double peak_load,ramp_start;unsigned plastic_ramp;
 double ramp_seconds,ramp_target,ramp_temperature,ramp_gradient;
 char refusal[192],error[192],history_path[4096],material_path[4096],material_title[80];
 cJSON *material_document;
} SSLab;
const char *ss_lab_preset_name(unsigned);
const char *ss_lab_preset_description(unsigned);
bool ss_lab_solve(SSLabParameters,SSLabSolution *);
bool ss_lab_worker_start(SSLabWorker *);
uint64_t ss_lab_worker_request(SSLabWorker *,SSLabParameters);
bool ss_lab_worker_poll(SSLabWorker *,SSLabSolution *);
void ss_lab_worker_stop(SSLabWorker *);
bool ss_lab_material_open(SSLab *,const char *);
bool ss_lab_material_save(SSLab *,const char *);
bool ss_lab_scene_open(SSLab *,const char *);
void ss_scene_dialog(SSLab *,bool);
bool ss_lab_init(SSLab *);
void ss_lab_destroy(SSLab *);
bool ss_lab_select(SSLab *,unsigned);
void ss_lab_poll(SSLab *);
bool ss_lab_accept(SSLab *,const SSLabSolution *);
bool ss_lab_set(SSLab *,double load_n,double position);
bool ss_lab_temperature(SSLab *,double temperature_c,double gradient_k);
void ss_lab_reset(SSLab *);
void ss_lab_unload(SSLab *);
bool ss_lab_event(SSLab *,const SDL_Event *);
void ss_lab_advance(SSLab *,double seconds);
bool ss_lab_draw(KitRenderContext *,SSLab *,int,int);
cJSON *ss_lab_readback(const SSLab *);
int ss_lab_main(int,char **);
#endif
