#include "command_internal.h"
#include "../scene_lab/scene.h"
#include "../scene_lab/vibration.h"
#include <stdlib.h>
#include "../plastic_frame/document.h"
#include "../materials/beam_document.h"
CoreStructuralStatus ss_experiment_command(StructuralSimApp *a,const cJSON *args,cJSON **out,CoreStructuralDiagnostic *d){
 const char *path=cJSON_GetObjectItemCaseSensitive(args,"path")->valuestring;char resolved[SS_PATH_CAPACITY];if(!ss_resolve_model_path(a->input_root,path,resolved,d))return d->status;
 if(cJSON_HasObjectItem(args,"factors")){SSPlasticFrameDocument doc;cJSON *root=ss_experiment_read_json(resolved,d);bool ok=root&&ss_pf_decode(root,&doc,d);if(ok)*out=ss_pf_run(&doc,cJSON_GetObjectItemCaseSensitive(args,"factors"),d);cJSON_Delete(root);return ok&&*out?CORE_STRUCTURAL_OK:d->status;}
 if(cJSON_HasObjectItem(args,"commands")){SSMaterialBeam beam;cJSON *root=ss_experiment_read_json(resolved,d);bool ok=root&&ss_material_beam_decode(root,&beam,d);if(ok)*out=ss_material_beam_run(&beam,cJSON_GetObjectItemCaseSensitive(args,"commands"),d);cJSON_Delete(root);return ok&&*out?CORE_STRUCTURAL_OK:d->status;}
 SSScene *s=calloc(1,sizeof(*s));SSSceneResult *r=calloc(1,sizeof(*r));if(!s||!r){free(s);free(r);d->status=CORE_STRUCTURAL_ALLOCATION_FAILED;return d->status;}
 cJSON *root=ss_scene_read(resolved,s,d);if(root&&!cJSON_GetObjectItemCaseSensitive(args,"force_n")){SSVibrationRun *run=NULL;bool ok=s->vibration&&ss_vibration_run(s,&run,NULL,NULL,d);if(ok)*out=ss_vibration_json(s,run);else if(!s->vibration)d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;free(run);cJSON_Delete(root);free(s);free(r);return ok?CORE_STRUCTURAL_OK:d->status;}if(root&&s->vibration){d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;cJSON_Delete(root);free(s);free(r);return d->status;}double force=0,position=0,y=0;bool surface_args=cJSON_GetObjectItemCaseSensitive(args,"x")!=NULL;ss_json_number(args,"force_n",&force);ss_json_number(args,surface_args?"x":"position",&position);if(surface_args)ss_json_number(args,"y",&y);if(root&&s->surface!=surface_args){d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;cJSON_Delete(root);free(s);free(r);return d->status;}if(root&&surface_args)s->position_y=y;bool ok=root&&ss_scene_solve(s,force,position,r,d);if(ok){*out=ss_scene_result_json(r);if(!*out){ok=false;d->status=CORE_STRUCTURAL_ALLOCATION_FAILED;}}cJSON_Delete(root);free(s);free(r);return ok?CORE_STRUCTURAL_OK:d->status;
}
