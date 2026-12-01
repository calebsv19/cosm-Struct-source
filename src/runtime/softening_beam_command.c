#include "command_internal.h"
#include "../materials/beam_document.h"
#include "../softening_beam/document.h"
CoreStructuralStatus ss_softening_beam_command(StructuralSimApp *a,const cJSON *args,cJSON **out,CoreStructuralDiagnostic *d){
 char resolved[SS_PATH_CAPACITY];const char *path=cJSON_GetObjectItemCaseSensitive(args,"path")->valuestring;if(!ss_resolve_model_path(a->input_root,path,resolved,d))return d->status;cJSON *root=ss_experiment_read_json(resolved,d);SSSofteningBeamDocument doc;bool ok=root&&ss_sb_decode(root,&doc,d);cJSON_Delete(root);if(!ok)return d->status;cJSON *result=ss_sb_run(&doc,cJSON_GetObjectItemCaseSensitive(args,"history"),d);if(!result)return d->status;*out=result;return CORE_STRUCTURAL_OK;
}
