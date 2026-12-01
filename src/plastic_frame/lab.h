#ifndef SS_PLASTIC_FRAME_LAB_H
#define SS_PLASTIC_FRAME_LAB_H
#include "document.h"
#include "../beam_lab/ordinary_ui.h"
#include <pthread.h>
typedef struct SSPFCommand {double factor;uint64_t epoch,revision;unsigned ticks;} SSPFCommand;
typedef struct SSPlasticFrameLab {
 SSPlasticFrameDocument doc;cJSON *document;char path[4096],error[192],refusal[192];
 SSOrdinaryUi ordinary;pthread_t thread;pthread_mutex_t mutex;pthread_cond_t changed;
 bool started,stopping,ready,completed_ok;unsigned head,count;
 SSPFCommand queue[128],completed_command,completed_accepted;
 CoreStructuralPlasticFrameResult completed,accepted;
 CoreStructuralPlasticFrameResult completed_joints[3],joint_results[3];unsigned joint_view;
 CoreStructuralProgressiveFrameState completed_progressive,progressive;
 CoreStructuralFrameMotionState completed_motion,motion;bool motion_playing,motion_started;double motion_clock;
 CoreStructuralDamageOnset onset,completed_onset;
 uint64_t requested_revision,accepted_revision,settled_revision,epoch,minimum_revision;
 double requested_factor,accepted_factor,magnification,peak_factor,completed_peak_factor;
 bool slider,open_browser,cycling,stress_colors;double cycle_seconds,cycle_start;unsigned cycle_phase,published,refused,completed_refused;
 char completed_error[192],completed_refusal[192];
} SSPlasticFrameLab;
struct SSLab;
bool ss_pf_open(struct SSLab *,const char *);
bool ss_pf_open_json(struct SSLab *,const cJSON *,const char *);
void ss_pf_destroy(SSPlasticFrameLab *);
bool ss_pf_request(SSPlasticFrameLab *,double,bool);
void ss_pf_poll(SSPlasticFrameLab *);
void ss_pf_advance(SSPlasticFrameLab *,double);
void ss_pf_ui_sync(SSPlasticFrameLab *,int,int);
bool ss_pf_event(SSPlasticFrameLab *,const SDL_Event *,int,int);
bool ss_pf_geometry_readouts(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,SSPlasticFrameLab *,int,int);
bool ss_pf_progressive_readouts(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,SSPlasticFrameLab *,int,int);
bool ss_pf_jfailure_readouts(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,SSPlasticFrameLab *,int,int);
bool ss_pf_draw(KitRenderContext *,SSPlasticFrameLab *,int,int);
bool ss_pf_save(SSPlasticFrameLab *,const char *);
cJSON *ss_pf_readback(const SSPlasticFrameLab *);
KitRenderColor ss_pf_stress_color(double);
void ss_pf_cancel(SSPlasticFrameLab *);
bool ss_pf_motion_request(SSPlasticFrameLab *,unsigned);
void ss_pf_motion_advance(SSPlasticFrameLab *,double);
void ss_pf_joint_select(SSPlasticFrameLab *,unsigned);
bool ss_pf_joint_readouts(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,SSPlasticFrameLab *,int,int);
bool ss_pf_joint_buttons(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,SSPlasticFrameLab *,int,int);
#endif
