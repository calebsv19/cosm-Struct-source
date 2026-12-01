#include "document_internal.h"
#include <math.h>
#include <string.h>

bool ss_json_object(const cJSON *object, const char *const *keys, size_t count) {
    if (!cJSON_IsObject(object)) return false;
    size_t seen = 0;
    for (const cJSON *v = object->child; v; v = v->next) {
        if (!v->string) return false;
        bool known = false;
        for (size_t i = 0; i < count; ++i) if (strcmp(v->string, keys[i]) == 0) known = true;
        if (!known) return false;
        for (const cJSON *p = object->child; p != v; p = p->next)
            if (strcmp(p->string, v->string) == 0) return false;
        ++seen;
    }
    return seen == count;
}
bool ss_json_id(const cJSON *object, const char *key, char out[CORE_STRUCTURAL_ID_CAPACITY]) {
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(object, key);
    if (!cJSON_IsString(v) || !v->valuestring) return false;
    size_t len = strlen(v->valuestring);
    if (!len || len >= CORE_STRUCTURAL_ID_CAPACITY) return false;
    memcpy(out, v->valuestring, len + 1);
    return true;
}
bool ss_json_number(const cJSON *object, const char *key, double *out) {
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(object, key);
    if (!cJSON_IsNumber(v) || !isfinite(v->valuedouble)) return false;
    *out = v->valuedouble;
    return true;
}
bool ss_json_vector(const cJSON *object, const char *key, double *out, size_t count) {
    const cJSON *a = cJSON_GetObjectItemCaseSensitive(object, key);
    if (!cJSON_IsArray(a) || cJSON_GetArraySize(a) != (int)count) return false;
    for (size_t i = 0; i < count; ++i) {
        const cJSON *v = cJSON_GetArrayItem(a, (int)i);
        if (!cJSON_IsNumber(v) || !isfinite(v->valuedouble)) return false;
        out[i] = v->valuedouble;
    }
    return true;
}
bool ss_json_mask(const cJSON *object, uint32_t *mask) {
    double value;
    if (!ss_json_number(object, "dof_mask", &value) || value < 1 || value > 63 || floor(value) != value) return false;
    *mask = (uint32_t)value;
    return true;
}

bool ss_json_optional_object(const cJSON *object, const char *const *keys, size_t required, size_t total) {
    const char *present[32]; size_t count = required;
    if (total > 32 || required > total) return false;
    for (size_t i = 0; i < required; ++i) present[i] = keys[i];
    for (size_t i = required; i < total; ++i)
        if (cJSON_GetObjectItemCaseSensitive(object,keys[i])) present[count++] = keys[i];
    return ss_json_object(object,present,count);
}
