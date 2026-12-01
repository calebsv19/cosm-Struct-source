#include "beam_document.h"
#include "../document/document_internal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
bool ss_material_beam_controls(const cJSON *v,unsigned support,double *force,double *temperature,double *gradient){const char *keys[]={"force_n","temperature_c","gradient_k"};return ss_json_object(v,keys,3)&&ss_json_number(v,keys[0],force)&&ss_json_number(v,keys[1],temperature)&&ss_json_number(v,keys[2],gradient)&&*force>=0&&*force<=32000&&*temperature>=-100&&*temperature<=200&&fabs(*gradient)<=(support==2?160:40);}
bool ss_material_beam_decode(const cJSON *root,SSMaterialBeam *out,CoreStructuralDiagnostic *d){
 const char *keys[]={"schema","title","support","material_profiles","material_assignments","controls"};const cJSON *schema=cJSON_GetObjectItemCaseSensitive(root,"schema"),*title=cJSON_GetObjectItemCaseSensitive(root,"title"),*support=cJSON_GetObjectItemCaseSensitive(root,"support");SSMaterialBeam b={0};
 bool ok=ss_json_object(root,keys,6)&&cJSON_IsString(schema)&&!strcmp(schema->valuestring,"structural_sim_plastic_experiment_v1")&&cJSON_IsString(title)&&title->valuestring[0]&&strlen(title->valuestring)<80&&cJSON_IsString(support)&&(!strcmp(support->valuestring,"cantilever")||!strcmp(support->valuestring,"restrained"));
 if(ok){b.support=!strcmp(support->valuestring,"restrained")?2:0;ok=ss_material_assignment(root,"beam",true,&b.profile,d)&&ss_material_beam_controls(cJSON_GetObjectItemCaseSensitive(root,"controls"),b.support,&b.force,&b.temperature,&b.gradient);}
 if(ok){snprintf(b.title,80,"%s",title->valuestring);*out=b;return true;}d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"Plastic experiment requires fixed beam support, explicit compatible material assignment and bounded controls");return false;
}
