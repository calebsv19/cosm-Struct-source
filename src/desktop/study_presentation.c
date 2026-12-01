#include "study_presentation.h"
#include "../ui/controls.h"
#include <stdio.h>
#include <string.h>

static void frame_case(SSWorkbenchView *v, const SSInspection *s, bool fit) {
    const cJSON *model = cJSON_GetObjectItemCaseSensitive(s->root, "model");
    if (fit) ss_view_fit(&v->view, model);
    unsigned count = ss_quantity_count(ss_string(model, "profile"));
    if (count) v->physical.quantity %= count;
    v->physical.results = true;
    v->inspector_scroll = 0;
}

bool ss_study_show_case(SSWorkbenchView *v, SSInspection *s, unsigned index) {
    const cJSON *request = cJSON_GetObjectItemCaseSensitive(v->study.root, "request");
    bool fit = strcmp(ss_string(s->root, "request_id"), ss_string(request, "request_id")) != 0;
    if (ss_study_show(&v->study, s, index)) {
        frame_case(v, s, fit);
        return true;
    }
    snprintf(v->notice, sizeof(v->notice), "%s", v->study.error);
    return false;
}

bool ss_study_publish(SSWorkbenchView *v, SSInspection *s, const char *bytes,
                      size_t length, const cJSON *root, const char *expected_request,
                      bool same_workspace) {
    const cJSON *request = cJSON_GetObjectItemCaseSensitive(root, "request");
    const cJSON *previous = cJSON_GetObjectItemCaseSensitive(v->study.root, "request");
    const cJSON *run = cJSON_GetObjectItemCaseSensitive(root, "run");
    const char *id = ss_string(request, "request_id");
    const char *status = ss_string(run, "status");
    SSStudy candidate = {0};
    if (strcmp(id, expected_request) || !ss_study_replace(&candidate, bytes, length)) {
        snprintf(v->job_status, sizeof(v->job_status), "Study read refused; prior view retained");
        snprintf(v->notice, sizeof(v->notice), "%.100s", candidate.error);
        return false;
    }
    if (!ss_study_bundle(&candidate, 0)) {
        snprintf(v->job_status, sizeof(v->job_status),
                 "Study %.40s: %.24s; no completed case%s", id, status,
                 s->root ? ". Prior view retained" : "");
        ss_study_destroy(&candidate);
        return false;
    }

    bool same = v->study.root && same_workspace &&
        cJSON_Compare(previous, request, true);
    if (same) {
        candidate.baseline_mode = v->study.baseline_mode;
        candidate.shared = v->study.shared;
        if (ss_study_bundle(&candidate, v->study.selected)) candidate.selected = v->study.selected;
    }
    unsigned index = candidate.baseline_mode ? 0 : candidate.selected;
    SSInspection display = {.generation = s->generation};
    if (!ss_study_show(&candidate, &display, index)) {
        snprintf(v->job_status, sizeof(v->job_status),
                 "Study %.40s: case display refused; prior view retained", id);
        ss_study_destroy(&candidate);
        return false;
    }

    bool results = v->physical.results;
    int scroll = v->inspector_scroll;
    ss_workbench_ui_cancel(v);
    ss_history_destroy(&v->history);
    ss_study_destroy(&v->study);
    ss_inspection_destroy(s);
    v->study = candidate;
    *s = display;
    frame_case(v, s, !same);
    if (same) {
        v->physical.results = results;
        v->inspector_scroll = scroll;
    } else {
        v->show_cases = true;
        v->show_comparison = v->diagnostics = false;
        v->case_scroll = 0;
    }
    v->notice[0] = 0;
    snprintf(v->job_status, sizeof(v->job_status), "Study %.40s: %.24s", id, status);
    return true;
}
