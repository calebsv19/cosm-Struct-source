#include "structural_sim/session.h"
#include <stdio.h>
#include <string.h>

void structural_sim_session_init(StructuralSimSession *s) { if (s) memset(s, 0, sizeof(*s)); }
void structural_sim_session_destroy(StructuralSimSession *s) {
    if (!s) return;
    core_structural_analysis_destroy(s->analysis);
    s->analysis = NULL;
}
CoreStructuralStatus structural_sim_session_apply(StructuralSimSession *s,
    const CoreStructuralModel *candidate, uint64_t expected, CoreStructuralDiagnostic *d) {
    if (!s || s->revision != expected || s->revision == UINT64_MAX) {
        if (d) {
            memset(d, 0, sizeof(*d)); d->status = CORE_STRUCTURAL_INVALID_ARGUMENT;
            (void)snprintf(d->message, sizeof(d->message), "Invalid or stale session revision");
        }
        return CORE_STRUCTURAL_INVALID_ARGUMENT;
    }
    CoreStructuralAnalysis *next = NULL;
    CoreStructuralStatus status = core_structural_analysis_create(candidate, &next, d);
    if (status != CORE_STRUCTURAL_OK) return status;
    core_structural_analysis_destroy(s->analysis);
    s->analysis = next;
    ++s->revision;
    return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus structural_sim_session_solve(StructuralSimSession *s,
    uint64_t expected, CoreStructuralFrameResult *out, CoreStructuralDiagnostic *d) {
    if (!s || !out || !s->analysis || s->revision != expected) {
        if (d) {
            memset(d,0,sizeof(*d)); d->status = CORE_STRUCTURAL_INVALID_ARGUMENT;
            (void)snprintf(d->message,sizeof(d->message),"Missing or stale solve session/result");
        }
        return CORE_STRUCTURAL_INVALID_ARGUMENT;
    }
    CoreStructuralSummary summary;
    (void)core_structural_analysis_inspect(s->analysis,&summary);
    if(summary.profile!=CORE_STRUCTURAL_FRAME_2D) { if(d){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_UNSUPPORTED;} return CORE_STRUCTURAL_UNSUPPORTED; }
    CoreStructuralStatus status = core_structural_analysis_solve_static(s->analysis,d);
    if (status == CORE_STRUCTURAL_OK) status = core_structural_analysis_read_result(s->analysis,out,d);
    return status;
}

CoreStructuralStatus structural_sim_session_read_result(const StructuralSimSession *s,
    uint64_t expected, CoreStructuralFrameResult *out, CoreStructuralDiagnostic *d) {
    if (!s || !out || !s->analysis || s->revision != expected) {
        if (d) {
            memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;
            (void)snprintf(d->message,sizeof(d->message),"Missing or stale read-result session");
        }
        return CORE_STRUCTURAL_INVALID_ARGUMENT;
    }
    return core_structural_analysis_read_result(s->analysis,out,d);
}

CoreStructuralStatus structural_sim_session_read_membrane(const StructuralSimSession *s,uint64_t expected,CoreStructuralMembraneResult *out,CoreStructuralDiagnostic *d) {
    if(!s || !out || !s->analysis || s->revision != expected) {
        if(d){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;(void)snprintf(d->message,sizeof(d->message),"Missing or stale membrane session/result");}
        return CORE_STRUCTURAL_INVALID_ARGUMENT;
    }
    return core_structural_analysis_read_membrane_result(s->analysis,out,d);
}
CoreStructuralStatus structural_sim_session_solve_membrane(StructuralSimSession *s,uint64_t expected,CoreStructuralMembraneResult *out,CoreStructuralDiagnostic *d) {
    if(!s || !out || !s->analysis || s->revision != expected) return structural_sim_session_read_membrane(s,expected,out,d);
    CoreStructuralSummary summary;(void)core_structural_analysis_inspect(s->analysis,&summary);
    if(summary.profile!=CORE_STRUCTURAL_MEMBRANE_2D){if(d){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_UNSUPPORTED;}return CORE_STRUCTURAL_UNSUPPORTED;}
    CoreStructuralStatus status=core_structural_analysis_solve_static(s->analysis,d);
    return status==CORE_STRUCTURAL_OK?structural_sim_session_read_membrane(s,expected,out,d):status;
}

CoreStructuralStatus structural_sim_session_read_plate(const StructuralSimSession *s,uint64_t expected,CoreStructuralPlateResult *out,CoreStructuralDiagnostic *d) {
    if(!s || !out || !s->analysis || s->revision != expected) {
        if(d){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;(void)snprintf(d->message,sizeof(d->message),"Missing or stale plate session/result");}
        return CORE_STRUCTURAL_INVALID_ARGUMENT;
    }
    return core_structural_analysis_read_plate_result(s->analysis,out,d);
}
CoreStructuralStatus structural_sim_session_solve_plate(StructuralSimSession *s,uint64_t expected,CoreStructuralPlateResult *out,CoreStructuralDiagnostic *d) {
    if(!s || !out || !s->analysis || s->revision != expected) return structural_sim_session_read_plate(s,expected,out,d);
    CoreStructuralSummary summary;(void)core_structural_analysis_inspect(s->analysis,&summary);
    if(summary.profile!=CORE_STRUCTURAL_PLATE_2D){if(d){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_UNSUPPORTED;}return CORE_STRUCTURAL_UNSUPPORTED;}
    CoreStructuralStatus status=core_structural_analysis_solve_static(s->analysis,d);
    return status==CORE_STRUCTURAL_OK?structural_sim_session_read_plate(s,expected,out,d):status;
}
