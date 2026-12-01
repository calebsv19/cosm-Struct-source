#define _XOPEN_SOURCE 700
#include "document_internal.h"
#include "../app/app_internal.h"
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

bool ss_resolve_model_path(const char *root, const char *file, char *out, CoreStructuralDiagnostic *d) {
    char joined[SS_PATH_CAPACITY], candidate[SS_PATH_CAPACITY]; struct stat st;
    const char *error = NULL;
    if (!root || !file || !*file || !out) error = "Missing model path/root/output";
    else {
        int n = snprintf(joined,sizeof(joined),file[0]=='/' ? "%s%s" : "%s/%s",file[0]=='/' ? "" : root,file);
        if (n < 0 || (size_t)n >= sizeof(joined) || !realpath(joined,candidate)) error = "Model path cannot be resolved";
        else {
            size_t len = strlen(root);
            if (strcmp(root,"/") && (strncmp(candidate,root,len) || candidate[len]!='/')) error = "Model path escapes the input root";
            else if (stat(candidate,&st) || !S_ISREG(st.st_mode)) error = "Model input must be a regular file";
        }
    }
    if (error) {
        if (d) { memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;(void)snprintf(d->message,sizeof(d->message),"%s",error); }
        return false;
    }
    memcpy(out,candidate,strlen(candidate)+1);return true;
}
