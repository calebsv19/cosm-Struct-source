#include "../runtime/dynamic_session_internal.h"
#define _XOPEN_SOURCE 700
#include "app_internal.h"
#include "core_base.h"
#include "../document/document_internal.h"
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static bool fail(StructuralSimApp *a, const char *message) {
    a->diagnostic.status = CORE_STRUCTURAL_INVALID_ARGUMENT;
    (void)snprintf(a->diagnostic.message, sizeof(a->diagnostic.message), "%s", message);
    return false;
}
bool ss_stage(StructuralSimApp *a, SsStage stage) {
    const char *const names[] = {"bootstrap", "config_load", "state_seed", "subsystems_init", "runtime_start", "run_loop", "shutdown"};
    if (!a || (unsigned)stage > SS_SHUTDOWN) return false;
    if (stage == SS_SHUTDOWN) {
        if (a->shutdown) return false;
        a->shutdown = true;
    } else {
        if (a->shutdown || a->completed != (unsigned)stage) return fail(a, "Lifecycle predecessor missing");
        ++a->completed;
    }
    if (a->trace) (void)fprintf(stderr, "structural_sim.stage=%s\n", names[stage]);
    return true;
}
bool structural_sim_app_bootstrap(StructuralSimApp *a) {
    /* Trace flag is observed before parsing so failed startup is also visible. */
    for (int i = 1; i < a->argc; ++i) if (strcmp(a->argv[i], "--trace-lifecycle") == 0) a->trace = true;
    if (!ss_stage(a, SS_BOOTSTRAP)) return false;
    for (int i = 1; i < a->argc; ++i) {
        const char *arg = a->argv[i];
        if (strcmp(arg, "--trace-lifecycle") == 0) continue;
        if(!strcmp(arg,"--thermal-input")){if(++i==a->argc||a->thermal_file||strlen(a->argv[i])>=SS_PATH_CAPACITY)return fail(a,"--thermal-input requires one confined sidecar path");a->thermal_file=a->argv[i];continue;}
        if (strcmp(arg, "--input-root") == 0) {
            if (++i == a->argc || a->input_root[0] || a->argv[i][0] != '/' || strlen(a->argv[i]) >= sizeof(a->input_root))
                return fail(a, "--input-root requires one absolute directory");
            (void)snprintf(a->input_root, sizeof(a->input_root), "%s", a->argv[i]);
        } else if (!a->command) a->command = arg;
        else if (!a->file) a->file = arg;
        else return fail(a, "Unexpected argument");
    }
    if (!a->command) a->command = "help";
    if(a->thermal_file&&strcmp(a->command,"spatial-solve"))return fail(a,"--thermal-input is supported only by spatial-solve");
    bool input = strcmp(a->command,"spatial-dynamic-baseline")==0 || strcmp(a->command,"spatial-solve")==0 || strcmp(a->command,"spatial-inspect")==0 || strcmp(a->command,"spatial-validate")==0 || strcmp(a->command, "inspect") == 0 || strcmp(a->command, "validate") == 0 || strcmp(a->command, "solve-static") == 0 || strcmp(a->command,"mesh-inspect") == 0 || strcmp(a->command,"frame-operators") == 0 || strcmp(a->command,"dynamic-baseline") == 0 || strcmp(a->command,"transient-probe") == 0;
    bool stream = strcmp(a->command,"agent-stdio") == 0 || strcmp(a->command,"mcp-stdio") == 0;
    bool info = stream || strcmp(a->command, "help") == 0 || strcmp(a->command, "--help") == 0 || strcmp(a->command, "capabilities") == 0;
    if ((!input && !info) || (input && !a->file) || (info && a->file)) return fail(a, "Use capabilities, inspect MODEL, validate MODEL, solve-static MODEL, agent-stdio or mcp-stdio");
    return true;
}
bool structural_sim_app_config_load(StructuralSimApp *a) {
    if (!ss_stage(a, SS_CONFIG_LOAD)) return false;
    char root[SS_PATH_CAPACITY];
    if (a->input_root[0]) {
        if (!realpath(a->input_root, root)) return fail(a, "Input root cannot be resolved");
    } else if (!getcwd(root, sizeof(root))) return fail(a, "Working directory cannot be resolved");
    struct stat st;
    if (stat(root, &st) || !S_ISDIR(st.st_mode)) return fail(a, "Input root must be an existing directory");
    memcpy(a->input_root, root, strlen(root) + 1);
    if (a->file && !ss_resolve_model_path(a->input_root,a->file,a->path,&a->diagnostic)) return false;
    return true;
}
bool structural_sim_app_state_seed(StructuralSimApp *a) {
    if (!ss_stage(a, SS_STATE_SEED)) return false;
    structural_sim_session_init(&a->session);
    return true;
}
bool structural_sim_app_subsystems_init(StructuralSimApp *a) {
    if (!ss_stage(a, SS_SUBSYSTEMS_INIT)) return false;
    if (a->file || strcmp(a->command,"agent-stdio")==0 || strcmp(a->command,"mcp-stdio")==0) {
        a->candidate = core_calloc(1, sizeof(*a->candidate));
        if (!a->candidate) return fail(a, "Model allocation failed");
    }
    return true;
}
void structural_sim_app_shutdown(StructuralSimApp *a) {
    if (!ss_stage(a, SS_SHUTDOWN)) return;
    structural_sim_session_destroy(&a->session);
    ss_dynamic_destroy(a->dynamic);a->dynamic=NULL;
    core_free(a->candidate); a->candidate = NULL;
}
