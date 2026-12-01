#include "document_internal.h"
#include "core_base.h"
#include "core_units.h"
#include <stdio.h>
#include <string.h>
static bool error(CoreStructuralDiagnostic *d,CoreStructuralStatus status,const char *message){if(d){memset(d,0,sizeof(*d));d->status=status;snprintf(d->message,sizeof(d->message),"%s",message);}return false;}
bool ss_document_model(const cJSON *root,CoreStructuralModel *out,CoreStructuralDiagnostic *d){
    const char *const keys[] = {"schema", "profile", "length_unit", "gravity_m_s2", "nodes",
        "materials", "sections", "members", "panels", "supports", "connections", "loads", "regions", "region_supports", "attachments"};
    char schema[CORE_STRUCTURAL_ID_CAPACITY], profile[CORE_STRUCTURAL_ID_CAPACITY], units[CORE_STRUCTURAL_ID_CAPACITY];
    CoreUnitKind unit;
    CoreStructuralStatus failure_status = CORE_STRUCTURAL_INVALID_MODEL;
    bool ok = ss_json_optional_object(root, keys, 12, sizeof(keys)/sizeof(keys[0])) &&
        ss_json_id(root, "schema", schema) && strcmp(schema, "structural_sim_model_v1") == 0 &&
        ss_json_id(root, "profile", profile) && ss_json_id(root, "length_unit", units) &&
        core_units_parse_kind(units, &unit).code == CORE_OK && strcmp(units, "m") == 0;
    CoreStructuralModel *candidate = core_calloc(1, sizeof(*candidate));
    if (!candidate) { return error(d, CORE_STRUCTURAL_ALLOCATION_FAILED, "Model allocation failed"); }
    if (ok) {
        if (strcmp(profile, "frame_2d") == 0) candidate->profile = CORE_STRUCTURAL_FRAME_2D;
        else if (strcmp(profile, "membrane_2d") == 0) candidate->profile = CORE_STRUCTURAL_MEMBRANE_2D;
        else if (strcmp(profile, "plate_2d") == 0) candidate->profile = CORE_STRUCTURAL_PLATE_2D;
        else { ok = false; failure_status = CORE_STRUCTURAL_UNSUPPORTED; }
    }
    const char *const arrays[] = {"nodes", "materials", "sections", "members", "panels", "supports", "connections", "loads"};
    const size_t limits[] = {CORE_STRUCTURAL_NODE_CAPACITY, CORE_STRUCTURAL_MATERIAL_CAPACITY,
        CORE_STRUCTURAL_SECTION_CAPACITY, CORE_STRUCTURAL_MEMBER_CAPACITY, CORE_STRUCTURAL_PANEL_CAPACITY,
        CORE_STRUCTURAL_SUPPORT_CAPACITY, CORE_STRUCTURAL_CONNECTION_CAPACITY, CORE_STRUCTURAL_LOAD_CAPACITY};
    for (size_t i = 0; ok && i < sizeof(limits)/sizeof(limits[0]); ++i) {
        const cJSON *array = cJSON_GetObjectItemCaseSensitive(root, arrays[i]);
        if (!cJSON_IsArray(array)) ok = false;
        else if ((size_t)cJSON_GetArraySize(array) > limits[i]) { ok = false; failure_status = CORE_STRUCTURAL_CAPACITY; }
    }
    const char *const extra[]={"regions","region_supports","attachments"};
    const size_t caps[]={CORE_STRUCTURAL_REGION_CAPACITY,CORE_STRUCTURAL_REGION_SUPPORT_CAPACITY,CORE_STRUCTURAL_ATTACHMENT_CAPACITY};
    for(size_t i=0;ok&&i<3;++i){const cJSON *v=cJSON_GetObjectItemCaseSensitive(root,extra[i]);if(v){if(!cJSON_IsArray(v))ok=false;else if((size_t)cJSON_GetArraySize(v)>caps[i]){ok=false;failure_status=CORE_STRUCTURAL_CAPACITY;}}}
    if (ok) ok = ss_json_vector(root, "gravity_m_s2", candidate->gravity_m_s2, 3) && ss_json_records(root, candidate);
    if (ok) { *out = *candidate; }
    core_free(candidate);
    if (!ok) return error(d, failure_status, "Document schema, field type, profile, unit or capacity rejected");
    if (d) { memset(d, 0, sizeof(*d)); (void)snprintf(d->message, sizeof(d->message), "Document decoded"); }
    return true;
}
