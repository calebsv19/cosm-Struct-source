#include "../app/app_internal.h"
#include "../document/document_internal.h"
#include "command_internal.h"
#include <string.h>

#ifndef STRUCTURAL_SIM_VERSION
#error STRUCTURAL_SIM_VERSION must come from VERSION
#endif
void ss_print_error(const CoreStructuralDiagnostic *d) {
    /* Diagnostics contain fixed messages and core-validated ASCII IDs only. */
    (void)fprintf(stderr, "{\"status\":\"%s\",\"entity_id\":\"%s\",\"message\":\"%s\"",
                  core_structural_status_name(d->status), d->entity_id, d->message);
    if (d->has_attempt_metrics)
        (void)fprintf(stderr,",\"attempt\":{\"accepted\":false,\"free_coordinates\":%zu,\"geometric_rank\":%zu,"
            "\"minimum_scaled_pivot\":%.17g,\"relative_residual\":%.17g,\"force_balance_n\":%.17g,\"moment_balance_nm\":%.17g}",
            d->attempt_free_coordinates,d->attempt_geometric_rank,d->attempt_minimum_scaled_pivot,
            d->attempt_relative_residual,d->attempt_force_balance_n,d->attempt_moment_balance_nm);
    (void)fputs("}\n",stderr);
}
bool structural_sim_runtime_start(StructuralSimApp *a) { return ss_stage(a, SS_RUNTIME_START); }
bool structural_sim_app_run_loop(StructuralSimApp *a) {
    if (!ss_stage(a, SS_RUN_LOOP)) return false;
    if (!strcmp(a->command,"agent-stdio") || !strcmp(a->command,"mcp-stdio"))
        return ss_run_stdio(a,!strcmp(a->command,"mcp-stdio"));
    if (strcmp(a->command, "capabilities") == 0) {
        cJSON *capabilities=ss_capabilities_json();char *text=capabilities?cJSON_PrintUnformatted(capabilities):NULL;
        if(!text){cJSON_Delete(capabilities);return false;}(void)puts(text);cJSON_free(text);cJSON_Delete(capabilities);
    } else if (!a->file) {
        (void)puts("structural_sim [--input-root ABSOLUTE_DIR] [--trace-lifecycle] capabilities|spatial-dynamic-baseline MODEL|spatial-solve MODEL [--thermal-input SIDECAR]|spatial-inspect MODEL|spatial-validate MODEL|inspect MODEL|validate MODEL|solve-static MODEL|mesh-inspect MODEL|frame-operators MODEL|dynamic-baseline MODEL|transient-probe MODEL|agent-stdio|mcp-stdio\nSS3 implementation: frames, plane-stress membranes and rectangular MITC4 plates; qualified cases and mesh limits are documented in plate_qualification.md.");
    } else {
        cJSON *arguments=cJSON_CreateObject(),*result=NULL;
        if(!arguments) return false;
        cJSON_AddStringToObject(arguments,"path",a->path);if(a->thermal_file)cJSON_AddStringToObject(arguments,"thermal_path",a->thermal_file);cJSON_AddNumberToObject(arguments,"expected_revision",0);
        CoreStructuralStatus status;
        if(!strcmp(a->command,"spatial-solve")||!strcmp(a->command,"spatial-inspect")||!strcmp(a->command,"spatial-validate")){cJSON_DeleteItemFromObjectCaseSensitive(arguments,"expected_revision");status=ss_command_execute(a,!strcmp(a->command,"spatial-solve")?"spatial_solve":!strcmp(a->command,"spatial-inspect")?"spatial_inspect":"spatial_validate",arguments,&result,&a->diagnostic);}
        else if(!strcmp(a->command,"transient-probe")){cJSON_DeleteItemFromObjectCaseSensitive(arguments,"expected_revision");status=ss_command_execute(a,"transient_probe",arguments,&result,&a->diagnostic);}
        else if(!strcmp(a->command,"dynamic-baseline")||!strcmp(a->command,"spatial-dynamic-baseline")){if(!strcmp(a->command,"spatial-dynamic-baseline"))cJSON_AddBoolToObject(arguments,"spatial",true);cJSON_DeleteItemFromObjectCaseSensitive(arguments,"expected_revision");status=ss_command_execute(a,"dynamic_baseline",arguments,&result,&a->diagnostic);}
        else if(!strcmp(a->command,"frame-operators")){cJSON_DeleteItemFromObjectCaseSensitive(arguments,"expected_revision");status=ss_command_execute(a,"frame_operators",arguments,&result,&a->diagnostic);}
        else if(!strcmp(a->command,"mesh-inspect")){cJSON_DeleteItemFromObjectCaseSensitive(arguments,"expected_revision");status=ss_command_execute(a,"mesh_inspect",arguments,&result,&a->diagnostic);}
        else status=ss_command_execute(a,"apply_model",arguments,&result,&a->diagnostic);
        cJSON_Delete(arguments);
        if(status==CORE_STRUCTURAL_OK && !strcmp(a->command,"solve-static")) {
            cJSON_Delete(result);result=NULL;arguments=cJSON_CreateObject();
            if(!arguments) return false;
            cJSON_AddNumberToObject(arguments,"expected_revision",(double)a->session.revision);
            status=ss_command_execute(a,"solve_static",arguments,&result,&a->diagnostic);cJSON_Delete(arguments);
        }
        if(status!=CORE_STRUCTURAL_OK) {
            cJSON_Delete(result);
            if(!strcmp(a->command,"solve-static") && a->session.analysis) a->exit_code=status==CORE_STRUCTURAL_UNSUPPORTED ? 3 : 4;
            return false;
        }
        char *text=cJSON_PrintUnformatted(result);cJSON_Delete(result);
        if(!text) return false;
        (void)puts(text);cJSON_free(text);
    }
    a->exit_code = 0;
    return true;
}
