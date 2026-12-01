#ifndef SS_SLACK_ACCURACY_H
#define SS_SLACK_ACCURACY_H
#include "core_structural_nonlinear_frame.h"
#include "cJSON.h"
bool ss_accuracy_set(CoreStructuralNonlinearFrame *,const cJSON *,CoreStructuralDiagnostic *);
cJSON *ss_accuracy_report(const CoreStructuralNonlinearFrame *);
#endif
