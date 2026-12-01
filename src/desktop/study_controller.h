#ifndef SS_DESKTOP_STUDY_CONTROLLER_H
#define SS_DESKTOP_STUDY_CONTROLLER_H
#include "async_process.h"
#include "../ui/shell.h"
typedef struct SSStudyController {SSAsyncProcess reader,worker;char helper[4096],native[4096],workspace[4096],subject[4096],study_path[4096],request[48],validated_sha[65],worker_workspace[4096],worker_request[48],operation[16],accepted_workspace[4096];unsigned epoch,reader_epoch,worker_epoch;bool pending,closing;unsigned accepted_completions,discarded_completions;} SSStudyController;
void ss_study_controller_init(SSStudyController *c,const char *helper,const char *native);
void ss_study_controller_open(SSStudyController *c,SSWorkbenchView *v,const char *workspace,const char *subject,const char *operation);
void ss_study_controller_history_opened(SSStudyController *c,SSWorkbenchView *v);
void ss_study_controller_action(SSStudyController *c,SSWorkbenchView *v,SSInspection *snapshot);
void ss_study_controller_poll(SSStudyController *c,SSWorkbenchView *v,SSInspection *snapshot);
bool ss_study_controller_close(SSStudyController *c,SSWorkbenchView *v,SSInspection *snapshot);
void ss_study_controller_destroy(SSStudyController *c);
#endif
