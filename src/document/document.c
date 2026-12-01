#include "document_internal.h"
#include "core_base.h"
#include "core_io.h"
#include "core_units.h"
#include <stdio.h>
#include <string.h>

static size_t read_stream(void *user, void *dst, size_t bytes) { return fread(dst, 1, bytes, user); }
static bool error(CoreStructuralDiagnostic *d, CoreStructuralStatus status, const char *message) {
    if (d) {
        memset(d, 0, sizeof(*d)); d->status = status;
        (void)snprintf(d->message, sizeof(d->message), "%s", message);
    }
    return false;
}
bool ss_document_read(const char *path, CoreStructuralModel *out, uint64_t *fingerprint, CoreStructuralDiagnostic *d) {
    if (!path || !out) return error(d, CORE_STRUCTURAL_INVALID_ARGUMENT, "Missing document path/output");
    FILE *f = fopen(path, "rb");
    if (!f) return error(d, CORE_STRUCTURAL_INVALID_ARGUMENT, "Cannot open model input");
    unsigned char *bytes = core_alloc(STRUCTURAL_SIM_INPUT_LIMIT + 2u);
    if (!bytes) { fclose(f); return error(d, CORE_STRUCTURAL_ALLOCATION_FAILED, "Input allocation failed"); }
    CoreReader reader = {f, read_stream};
    size_t n = reader.read(reader.user, bytes, STRUCTURAL_SIM_INPUT_LIMIT + 1u);
    bool failed = ferror(f) != 0; fclose(f);
    if (failed || !n || n > STRUCTURAL_SIM_INPUT_LIMIT || !ss_json_lexical(bytes, n)) {
        core_free(bytes);
        return error(d, n > STRUCTURAL_SIM_INPUT_LIMIT ? CORE_STRUCTURAL_CAPACITY : CORE_STRUCTURAL_INVALID_MODEL,
                     "Input exceeds bound or is not strict UTF-8 JSON");
    }
    bytes[n] = '\0';
    uint64_t input_fingerprint = core_hash64_fnv1a(bytes,n);
    const char *end = NULL;
    cJSON *root = cJSON_ParseWithLengthOpts((const char *)bytes, n + 1u, &end, 1);
    core_free(bytes);
    if (!root) return error(d, CORE_STRUCTURAL_INVALID_MODEL, "Invalid JSON syntax or trailing content");
    bool ok=ss_document_model(root,out,d);cJSON_Delete(root);if(ok&&fingerprint)*fingerprint=input_fingerprint;return ok;
}
