/* Rectangular-section authoring only. The existing core owns all history
 * and equilibrium; this immutable rule changes its explicit y/area inputs.
 * Lobatto includes both surfaces, with positive weights exact through degree5 on each of five surface-refined depth panels.
 */
#include "document.h"
#include <string.h>
static const double location[16] = {-1,-0.93090169943749479,-0.81909830056250521,-0.75,-0.68090169943749479,-0.56909830056250521,-0.5,-0.22360679774997896,0.22360679774997896,0.5,0.56909830056250521,0.68090169943749479,0.75,0.81909830056250521,0.93090169943749479,1};
static const double weight[16] = {0.020833333333333332,0.10416666666666667,0.10416666666666667,0.041666666666666664,0.10416666666666667,0.10416666666666667,0.10416666666666667,0.41666666666666669,0.41666666666666669,0.10416666666666667,0.10416666666666667,0.10416666666666667,0.041666666666666664,0.10416666666666667,0.10416666666666667,0.020833333333333332};
bool ss_pf_section_decode(const cJSON *member,SSPlasticFrameDocument *s,size_t e,double width,double height){
 const cJSON *rule=cJSON_GetObjectItemCaseSensitive(member,"section_integration");
 if(rule&&(!cJSON_IsString(rule)||(strcmp(rule->valuestring,"midpoint16")&&strcmp(rule->valuestring,"composite_lobatto16"))))return false;
 s->surface_integration[e]=rule&&!strcmp(rule->valuestring,"composite_lobatto16");
 for(unsigned f=0;f<16;f++){
  s->model.member[e].fiber_y_m[f]=s->surface_integration[e]?height*location[f]/2:height*((f+.5)/16-.5);
  s->model.member[e].fiber_area_m2[f]=s->surface_integration[e]?width*height*weight[f]/2:width*height/16;
 }
 return true;
}
