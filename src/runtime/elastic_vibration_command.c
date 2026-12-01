#include "command_internal.h"
#include "../elastic_vibration/experiment.h"
#include <stdlib.h>
CoreStructuralStatus ss_elastic_vibration_command(StructuralSimApp *a,const cJSON *args,bool run,cJSON **out,CoreStructuralDiagnostic *d){
 char path[SS_PATH_CAPACITY];if(!ss_resolve_model_path(a->input_root,cJSON_GetObjectItemCaseSensitive(args,"path")->valuestring,path,d))return d->status;cJSON *root=ss_experiment_read_json(path,d);SSElasticVibration *s=calloc(1,sizeof(*s));if(!s)d->status=CORE_STRUCTURAL_ALLOCATION_FAILED;bool ok=root&&s&&ss_ev_decode(root,s,d);if(ok)*out=ss_ev_result(s,run,d);cJSON_Delete(root);free(s);return ok&&*out?CORE_STRUCTURAL_OK:d->status;
}
