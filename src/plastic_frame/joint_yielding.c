#include "document.h"
#include "../document/document_internal.h"
#include <stdio.h>
bool ss_pf_joint_yield_decode(const cJSON *comparison,SSPlasticFrameDocument *s,CoreStructuralDiagnostic *d){
 const cJSON *v=cJSON_GetObjectItemCaseSensitive(comparison,"yielding");if(!v)return true;
 const char *keys[]={"moderate_yield_moment_nm","flexible_yield_moment_nm","moderate_hardening_nm_per_rad","flexible_hardening_nm_per_rad"};
 bool ok=ss_json_object(v,keys,4)&&ss_json_number(v,keys[0],&s->joint_yield[0])&&ss_json_number(v,keys[1],&s->joint_yield[1])&&ss_json_number(v,keys[2],&s->joint_hardening[0])&&ss_json_number(v,keys[3],&s->joint_hardening[1]);
 for(unsigned i=0;i<2;i++)ok=ok&&s->joint_yield[i]>0&&s->joint_yield[i]<=1e12&&s->joint_hardening[i]>=1&&s->joint_hardening[i]<=s->joint_stiffness[i];
 if(!ok){d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"Joint yielding needs finite positive moments and1<=hardening<=stiffness for both cases; no failure law");return false;}s->joint_yielding=true;return true;
}
