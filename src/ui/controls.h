#ifndef SS_WORKBENCH_CONTROLS_H
#define SS_WORKBENCH_CONTROLS_H
#include "shell.h"
struct SSStudyController;
#define SS_WB_RESULTS 401u
#define SS_WB_FIELD 402u
#define SS_WB_SHAPE 403u
#define SS_WB_FIT 404u
#define SS_WB_LABELS 405u
#define SS_WB_PREV 406u
#define SS_WB_NEXT 407u
#define SS_WB_SCALE 408u
#define SS_WB_PLAY 409u
#define SS_WB_BASELINE 410u
#define SS_WB_TABLE 411u
#define SS_WB_COMPARE 412u
#define SS_WB_DIAGNOSTICS 413u
#define SS_WB_VALIDATE 414u
#define SS_WB_RUN 415u
#define SS_WB_CANCEL 416u
#define SS_WB_GOVERNING 417u
#define SS_WB_CASE 1000u
static inline bool ss_workbench_has_study(const SSWorkbenchView *v){return !v->history.root&&(v->ui_study||v->study.root);}
static inline int ss_workbench_panel_shift(const SSWorkbenchView *v){return ss_workbench_has_study(v)?108:0;}
static inline KitRenderRect ss_workbench_timeline(const SSWorkbenchView *v){return (KitRenderRect){24,v->view.height+SS_VIEW_BOTTOM-94,v->view.width-16,28};}
void ss_workbench_ui_cancel(SSWorkbenchView *);
void ss_workbench_ui_controller(SSWorkbenchView *,const struct SSStudyController *);
void ss_workbench_ui_sync(SSWorkbenchView *,const SSInspection *,int,int);
bool ss_workbench_event(SSWorkbenchView *,SSInspection *,const SDL_Event *);
bool ss_workbench_ui_draw(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,const SSWorkbenchView *,const SSInspection *);
bool ss_workbench_ui_text(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,const SSWorkbenchView *,int,int,float,float,const char *);
#endif
