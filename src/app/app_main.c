#include "structural_sim/app.h"
#include "app_internal.h"
#include <string.h>

int structural_sim_app_main(int argc, char **argv) {
    StructuralSimApp app;
    memset(&app, 0, sizeof(app)); app.argc = argc; app.argv = argv;
    app.exit_code = 2;
    bool ok = structural_sim_app_bootstrap(&app) && structural_sim_app_config_load(&app) &&
        structural_sim_app_state_seed(&app) && structural_sim_app_subsystems_init(&app) &&
        structural_sim_runtime_start(&app) && structural_sim_app_run_loop(&app);
    if (!ok) ss_print_error(&app.diagnostic);
    structural_sim_app_shutdown(&app);
    return app.exit_code;
}
