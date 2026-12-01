#ifndef STRUCTURAL_SIM_COMMAND_INTERNAL_H
#define STRUCTURAL_SIM_COMMAND_INTERNAL_H
#include "../app/app_internal.h"
#include "../document/document_internal.h"
#include "core_structural_dynamic_system.h"
#include "core_structural_spatial_dynamic.h"
CoreStructuralStatus ss_spatial_dynamic_build(StructuralSimApp *,const cJSON *,CoreStructuralSpatialDynamic **,uint64_t *,CoreStructuralDiagnostic *);
cJSON *ss_spatial_result_json(const CoreStructuralSpatialStaticResult *);
CoreStructuralStatus ss_scene_bundle_verify(StructuralSimApp *,const cJSON *,cJSON **,CoreStructuralDiagnostic *);
#define SS_JSON_INTEGER_MAX 9007199254740991ULL
const char *ss_command_name(size_t index);
const char *ss_command_description(size_t index);
bool ss_command_arguments(const char *name, const cJSON *arguments);
cJSON *ss_command_schema(const char *name);
cJSON *ss_membrane_mesh_json(const CoreStructuralMembraneMesh *);
cJSON *ss_membrane_result_json(const CoreStructuralMembraneResult *,uint64_t,uint64_t);
cJSON *ss_plate_result_json(const CoreStructuralPlateResult *,uint64_t,uint64_t);
cJSON *ss_capabilities_json(void);
cJSON *ss_diagnostic_json(const CoreStructuralDiagnostic *diagnostic);
CoreStructuralStatus ss_dynamic_baseline_arguments(const cJSON *);
cJSON *ss_dynamic_baseline_schema(void);
CoreStructuralStatus ss_dynamic_baseline_command(StructuralSimApp *,const cJSON *,cJSON **,CoreStructuralDiagnostic *);
CoreStructuralStatus ss_frame_operators_command(StructuralSimApp *,const cJSON *,cJSON **,CoreStructuralDiagnostic *);
CoreStructuralStatus ss_command_execute(StructuralSimApp *app, const char *name,
    const cJSON *arguments, cJSON **result, CoreStructuralDiagnostic *diagnostic);
CoreStructuralStatus ss_dynamic_history(const cJSON *,CoreStructuralHistory *,double,CoreStructuralHistorySample *,CoreStructuralDiagnostic *);
CoreStructuralStatus ss_transient_probe_command(StructuralSimApp *,const cJSON *,cJSON **,CoreStructuralDiagnostic *);
bool ss_transient_probe_arguments(const cJSON *);
cJSON *ss_transient_probe_schema(void);
bool ss_dynamic_session_arguments(const char *,const cJSON *);
cJSON *ss_dynamic_session_schema(const char *);
CoreStructuralStatus ss_dynamic_session_command(StructuralSimApp *,const char *,const cJSON *,cJSON **,CoreStructuralDiagnostic *);
CoreStructuralStatus ss_spatial_solve_command(StructuralSimApp *,const cJSON *,cJSON **,CoreStructuralDiagnostic *);
CoreStructuralStatus ss_spatial_command(StructuralSimApp *,const cJSON *,cJSON **,CoreStructuralDiagnostic *);
CoreStructuralStatus ss_elastic_vibration_command(StructuralSimApp *,const cJSON *,bool,cJSON **,CoreStructuralDiagnostic *);
#endif

CoreStructuralStatus ss_experiment_command(StructuralSimApp *,const cJSON *,cJSON **,CoreStructuralDiagnostic *);

CoreStructuralStatus ss_softening_command(StructuralSimApp *,const cJSON *,cJSON **,CoreStructuralDiagnostic *);

CoreStructuralStatus ss_softening_beam_command(StructuralSimApp *,const cJSON *,cJSON **,CoreStructuralDiagnostic *);
