#ifndef STRUCTURAL_SIM_DOCUMENT_INTERNAL_H
#define STRUCTURAL_SIM_DOCUMENT_INTERNAL_H
#include "core_structural.h"
#include "core_structural_dynamic.h"
#include "cJSON.h"

#define STRUCTURAL_SIM_INPUT_LIMIT (1024u * 1024u)
bool ss_json_inertia(const cJSON *,CoreStructuralFrameInertia *);
bool ss_json_optional_object(const cJSON *, const char *const *, size_t, size_t);
bool ss_json_object(const cJSON *object, const char *const *keys, size_t count);
bool ss_json_id(const cJSON *object, const char *key, char out[CORE_STRUCTURAL_ID_CAPACITY]);
bool ss_json_number(const cJSON *object, const char *key, double *out);
bool ss_json_vector(const cJSON *object, const char *key, double *out, size_t count);
bool ss_json_mask(const cJSON *object, uint32_t *mask);
bool ss_json_optional_bool(const cJSON *,const char *,bool *);
bool ss_json_panel_controls(const cJSON *,CoreStructuralPanel *);
bool ss_json_orthotropic(const cJSON *,CoreStructuralMaterial *);
bool ss_json_membrane_records(const cJSON *,CoreStructuralModel *);
bool ss_json_records(const cJSON *root, CoreStructuralModel *model);
bool ss_resolve_model_path(const char *, const char *, char *, CoreStructuralDiagnostic *);
bool ss_document_model(const cJSON *,CoreStructuralModel *,CoreStructuralDiagnostic *);
bool ss_document_read(const char *path, CoreStructuralModel *out, uint64_t *fingerprint, CoreStructuralDiagnostic *d);
bool ss_json_lexical(const unsigned char *data, size_t size);
#endif
