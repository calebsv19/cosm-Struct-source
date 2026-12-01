#include "dynamic_session_internal.h"
#include "core_base.h"
#include <string.h>
void ss_dynamic_destroy(SsDynamicRuntime *r){if(r){core_structural_transient_destroy(r->owner);core_structural_spatial_dynamic_destroy(r->spatial);core_free(r);}}
bool ss_dynamic_time_value(const SsDynamicRuntime *r,uint64_t tick,double *out){
    CoreSimDuration duration;CoreSimTimePoint zero,point;CoreSimTimeRatio seconds;
    if(core_sim_duration_scale(r->cadence,(CoreSimTimeRatio){tick,1},&duration)!=CORE_SIM_TIME_OK||core_sim_time_point_make(r->timebase,0,&zero)!=CORE_SIM_TIME_OK||core_sim_time_point_add(zero,duration,&point)!=CORE_SIM_TIME_OK||core_sim_time_point_to_seconds(point,&seconds)!=CORE_SIM_TIME_OK)return false;
    *out=(double)seconds.numerator/(double)seconds.denominator;return true;
}
static bool tick_pass(void *user,const CoreSimTickContext *tick,CoreSimPassOutcome *out){
    SsDynamicRuntime *r=user;const CoreStructuralTransientState *state=core_structural_transient_state(r->owner);CoreStructuralHistorySample h={.value=1};CoreStructuralStatus status=CORE_STRUCTURAL_OK;
    if(tick->tick_index!=state->tick){r->diagnostic.status=CORE_STRUCTURAL_INVALID_ARGUMENT;strcpy(r->diagnostic.message,"Time adapter and accepted tick disagree");status=r->diagnostic.status;}
    double time=0;if(status==CORE_STRUCTURAL_OK&&!ss_dynamic_time_value(r,state->tick+1,&time)){r->diagnostic.status=CORE_STRUCTURAL_CAPACITY;strcpy(r->diagnostic.message,"Exact logical time overflow");status=r->diagnostic.status;}
    if(status==CORE_STRUCTURAL_OK&&r->history.count)status=core_structural_history_evaluate(&r->history,time,&h,&r->diagnostic);
    if(status==CORE_STRUCTURAL_OK)status=core_structural_transient_step_at(r->owner,state->tick,h.value,time,&r->diagnostic);
    if(status!=CORE_STRUCTURAL_OK){out->status=CORE_SIM_STATUS_PASS_FAILED;out->message=r->diagnostic.message;return false;}return true;
}
CoreStructuralStatus ss_dynamic_tick(SsDynamicRuntime *r,CoreStructuralDiagnostic *d){
    CoreSimPassDescriptor pass={1,"structural_transaction",tick_pass};CoreSimPassOrder order={&pass,1};CoreSimFrameRequest request={0,r,&order};CoreSimLoopState previous=r->loop;
    /* Exact model-time budget is owned by core_sim_time; the seconds accumulator
     * is never used to round a requested structural tick. */
    r->loop.paused=true;r->loop.single_step_requested=true;CoreSimFrameOutcome result=core_sim_loop_advance(&r->loop,&request);
    if(result.status!=CORE_SIM_STATUS_OK){r->loop=previous;*d=r->diagnostic;return d->status;}
    r->loop.simulation_time_seconds=core_structural_transient_state(r->owner)->physical.time;r->loop.paused=r->paused;return CORE_STRUCTURAL_OK;
}
