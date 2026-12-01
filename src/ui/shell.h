#ifndef SS_UI_SHELL_H
#define SS_UI_SHELL_H
#include "kit_ui.h"
#include "../beam_lab/ordinary_ui.h"
#include "../results/history.h"
#include "../inspection/entities.h"
#include "../render/physical.h"
#include "../results/study.h"
typedef struct SSWorkbenchView {SSOrdinaryUi ordinary;unsigned ui_epoch;bool ui_study,ui_can_validate,ui_can_run,ui_can_cancel,ui_scrubbing;SSView view;SSPhysicalView physical;SSHistory history;SSStudy study;int study_action,case_scroll;bool show_cases,diagnostics,show_comparison;char job_status[160];SSSelection selection,hover;int inspector_scroll;bool labels,dragging;float mouse_x,mouse_y;unsigned generation,cycle,zoom_events,pan_events,selection_events,fit_events;char notice[128];} SSWorkbenchView;
void ss_workbench_view_init(SSWorkbenchView *v);
void ss_workbench_sync(SSWorkbenchView *v,const SSInspection *snapshot,int width,int height);
bool ss_shell_draw_view(KitRenderContext *ctx,const SSInspection *snapshot,SSWorkbenchView *v,int width,int height);
bool ss_shell_draw(KitRenderContext *ctx,const SSInspection *snapshot,int width,int height);
#endif
