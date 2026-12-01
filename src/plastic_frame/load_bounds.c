/* App-level signed-load admission; mechanics stay in the existing core. */
#include "document.h"
#include "../document/document_internal.h"
bool ss_pf_load_bounds_decode(const cJSON *controls,SSPlasticFrameDocument *s){
 const char *fields[]={"load_factor","maximum_load_factor","minimum_load_factor"};
 bool explicit_min=cJSON_GetObjectItemCaseSensitive(controls,fields[2])!=NULL;
 s->minimum=0;
 return ss_json_object(controls,fields,explicit_min?3:2)&&
  ss_json_number(controls,fields[0],&s->factor)&&ss_json_number(controls,fields[1],&s->maximum)&&
  (!explicit_min||ss_json_number(controls,fields[2],&s->minimum))&&
  s->minimum>=-10&&s->minimum<=0&&s->maximum>0&&s->maximum<=10&&
  s->factor>=s->minimum&&s->factor<=s->maximum;
}
bool ss_pf_signed_bounds_compatible(const SSPlasticFrameDocument *s){
 return s->minimum==0||(!s->model.corotational&&!s->failure&&!s->motion&&!s->joint_compare&&
  !s->progressive&&!s->joint_failure&&!s->comparison&&!s->model.joints&&!s->limits.initiation);
}
