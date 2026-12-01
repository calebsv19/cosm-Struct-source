#ifndef STRUCTURAL_SIM_APP_INTERNAL_H
#define STRUCTURAL_SIM_APP_INTERNAL_H
#include "structural_sim/session.h"
#include <stdio.h>

#define SS_PATH_CAPACITY 4096u
typedef enum SsStage { SS_BOOTSTRAP, SS_CONFIG_LOAD, SS_STATE_SEED, SS_SUBSYSTEMS_INIT,
                       SS_RUNTIME_START, SS_RUN_LOOP, SS_SHUTDOWN } SsStage;
typedef struct StructuralSimApp {
    int argc; char **argv;
    unsigned completed; bool shutdown; bool trace;
    const char *command, *file, *thermal_file;
    char input_root[SS_PATH_CAPACITY], path[SS_PATH_CAPACITY];
    StructuralSimSession session;
    CoreStructuralModel *candidate;
    struct SsDynamicRuntime *dynamic;
    CoreStructuralDiagnostic diagnostic;
    int exit_code;
    uint64_t input_fingerprint;
} StructuralSimApp;
bool ss_run_stdio(StructuralSimApp *app, bool mcp);
char *ss_frame_result_text(const CoreStructuralFrameResult *, uint64_t, uint64_t);
bool ss_stage(StructuralSimApp *app, SsStage stage);
bool structural_sim_app_bootstrap(StructuralSimApp *app);
bool structural_sim_app_config_load(StructuralSimApp *app);
bool structural_sim_app_state_seed(StructuralSimApp *app);
bool structural_sim_app_subsystems_init(StructuralSimApp *app);
bool structural_sim_runtime_start(StructuralSimApp *app);
bool structural_sim_app_run_loop(StructuralSimApp *app);
void structural_sim_app_shutdown(StructuralSimApp *app);
void ss_print_error(const CoreStructuralDiagnostic *diagnostic);
void ss_print_frame_result(const CoreStructuralFrameResult *result, uint64_t revision, uint64_t fingerprint);
#endif
