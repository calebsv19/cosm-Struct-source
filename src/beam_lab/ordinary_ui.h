#ifndef SS_ORDINARY_UI_H
#define SS_ORDINARY_UI_H
#include "kit_ui_interaction_sdl.h"
#include "../render/geometry.h"
#define SS_UI_CONTROL_CAP 96u
#define SS_UI_PRESETS 100u
#define SS_UI_RUN 101u
#define SS_UI_RESET 102u
#define SS_UI_UNLOAD 103u
#define SS_UI_COOL 104u
typedef struct SSOrdinaryUi {
 KitUiInteractionContext interaction;
 KitUiInteractionControl controls[SS_UI_CONTROL_CAP];unsigned count;
 uint64_t identity;int width,height;double scroll;
} SSOrdinaryUi;
/* Logical-pixel regions shared by presentation and live camera admission.
 * Supported host minimum remains 1280 x 860; glyphs retain native font sizes. */
static inline KitRenderRect ss_ui_viewport(int w,int h){return (KitRenderRect){25,120,w-435,h-430};}
static inline KitRenderRect ss_ui_readouts(int w,int h){return (KitRenderRect){25,h-294,w-435,218};}
bool ss_ui_experiment_chrome(KitRenderFrame *,int,int);
bool ss_ui_experiment_text(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,int,int,double,double,const char *,bool);
struct SSLab;struct SSSceneLab;
void ss_ui_begin(SSOrdinaryUi *,uint64_t,int,int,double);
void ss_ui_add(SSOrdinaryUi *,unsigned,KitRenderRect,bool);
void ss_ui_finish(SSOrdinaryUi *);
void ss_ui_cancel(SSOrdinaryUi *);
void ss_lab_ui_sync(struct SSLab *,int,int);
void ss_scene_ui_sync(struct SSSceneLab *,int,int);
bool ss_ui_event(SSOrdinaryUi *,const SDL_Event *,unsigned *);
bool ss_ui_button(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,const SSOrdinaryUi *,unsigned,const char *,bool);
bool ss_ui_label(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,KitRenderRect,const char *,bool);
#endif
