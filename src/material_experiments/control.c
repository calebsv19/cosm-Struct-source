#include "../plastic_frame/lab.h"
#include "../beam_lab/lab.h"
#include <math.h>
#include <stdio.h>
bool ss_material_beam_edit(SSLab *lab,const char *key,double delta){
 SSPlasticFrameLab *s=lab->plastic_frame;if(!s||!s->doc.comparison||s->requested_revision!=s->settled_revision)return false;cJSON *root=cJSON_Duplicate(s->document,true),*g=cJSON_GetObjectItemCaseSensitive(root,"geometry"),*v=cJSON_GetObjectItemCaseSensitive(g,key);if(!cJSON_IsNumber(v)||!isfinite(delta)){cJSON_Delete(root);return false;}cJSON_SetNumberValue(v,v->valuedouble+delta);cJSON_SetNumberValue(cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(root,"controls"),"force_n"),0);bool ok=ss_pf_open_json(lab,root,s->path);if(!ok)snprintf(s->error,sizeof(s->error),"%s",lab->error);cJSON_Delete(root);return ok;
}
