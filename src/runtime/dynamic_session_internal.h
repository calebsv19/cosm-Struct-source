#ifndef SS_DYNAMIC_SESSION_INTERNAL_H
#define SS_DYNAMIC_SESSION_INTERNAL_H
#include "command_internal.h"
#include "core_structural_support_motion.h"
#include "core_sim.h"
#include "core_sim_time.h"
typedef struct SsDynamicRuntime {
    CoreStructuralSpatialDynamic *spatial;CoreStructuralTransient *owner;CoreStructuralHistory history;
    CoreSimLoopState loop;CoreSimTimebase timebase;CoreSimDuration cadence;
    uint64_t pending_ticks,maximum_steps,binding;bool paused;
    CoreStructuralDiagnostic diagnostic;
} SsDynamicRuntime;
void ss_dynamic_destroy(SsDynamicRuntime *);
bool ss_dynamic_time_value(const SsDynamicRuntime *,uint64_t,double *);
CoreStructuralStatus ss_dynamic_tick(SsDynamicRuntime *,CoreStructuralDiagnostic *);
cJSON *ss_dynamic_state_json(const CoreStructuralTransientState *);
bool ss_dynamic_state_parse(const cJSON *,size_t,CoreStructuralTransientState *);
cJSON *ss_dynamic_checkpoint_json(const SsDynamicRuntime *);
cJSON *ss_dynamic_inspection_json(const SsDynamicRuntime *,CoreStructuralDiagnostic *);
cJSON *ss_dynamic_snapshot(const SsDynamicRuntime *,bool forces,CoreStructuralDiagnostic *);
bool ss_dynamic_session_arguments(const char *,const cJSON *);
cJSON *ss_dynamic_session_schema(const char *);
CoreStructuralStatus ss_dynamic_session_command(StructuralSimApp *,const char *,const cJSON *,cJSON **,CoreStructuralDiagnostic *);
#endif
