#ifndef SS_DESKTOP_STUDY_PRESENTATION_H
#define SS_DESKTOP_STUDY_PRESENTATION_H

#include "../ui/shell.h"

bool ss_study_show_case(SSWorkbenchView *view, SSInspection *inspection, unsigned index);

/* Publish the prepared study and inspection together. Refusals retain the prior view. */
bool ss_study_publish(SSWorkbenchView *view, SSInspection *inspection, const char *bytes,
                      size_t length, const cJSON *root, const char *expected_request,
                      bool same_workspace);

#endif
