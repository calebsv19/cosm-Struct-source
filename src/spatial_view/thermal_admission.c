/* Thermal presentation admission protects the native inspector's required fields.
   Source/receipt integrity remains owned by the Python frozen-study reader. */
#include "view.h"
#include <math.h>
#include <string.h>
static bool text(const cJSON *r,const char *key){const cJSON *v=cJSON_GetObjectItemCaseSensitive(r,key);return cJSON_IsString(v)&&v->valuestring[0]&&strlen(v->valuestring)<64;}
static bool finite_fields(const cJSON *r,const char **keys,size_t n){for(size_t i=0;i<n;i++){const cJSON *x=cJSON_GetObjectItemCaseSensitive(r,keys[i]);if(!cJSON_IsNumber(x)||!isfinite(x->valuedouble))return false;}return true;}
static const cJSON *find(const cJSON *rows,const char *id){const cJSON *r;cJSON_ArrayForEach(r,rows)if(!strcmp(ss_string(r,"id"),id))return r;return NULL;}
bool s3_thermal_frame_valid(const cJSON *f){
 const cJSON *model=cJSON_GetObjectItemCaseSensitive(f,"model"),*result=cJSON_GetObjectItemCaseSensitive(f,"result"),*cells=cJSON_GetObjectItemCaseSensitive(f,"cells");
 if(strcmp(ss_string(model,"profile"),"frame_3d")||strcmp(ss_string(result,"schema"),"structural_sim_spatial_static_v1"))return false;
 const char *summary[]={"max_translation_m","max_compression_pa","max_tension_pa","max_support_reaction_n"};if(!finite_fields(cJSON_GetObjectItemCaseSensitive(f,"summary"),summary,4))return false;
 const char *numbers[]={"begin_m","end_m","temperature_k","stress_free_temperature_k","expansion_per_k","delta_temperature_k","thermal_strain","elastic_strain","total_strain","axial_stress_pa","axial_force_n"};const char *ids[]={"cell_id","layer_id","member","node_a","node_b","material","section"};const cJSON *c,*other;
 cJSON_ArrayForEach(c,cells){if(!cJSON_IsObject(c)||!finite_fields(c,numbers,11))return false;for(unsigned i=0;i<7;i++)if(!text(c,ids[i]))return false;
  for(other=cells->child;other!=c;other=other->next)if(!strcmp(ss_string(other,"cell_id"),ss_string(c,"cell_id"))||!strcmp(ss_string(other,"member"),ss_string(c,"member")))return false;
  const cJSON *member=find(cJSON_GetObjectItemCaseSensitive(model,"members"),ss_string(c,"member")),*accepted=find(cJSON_GetObjectItemCaseSensitive(result,"members"),ss_string(c,"member"));if(!member||!accepted||!cJSON_Compare(accepted,cJSON_GetObjectItemCaseSensitive(c,"member_result"),1))return false;
  if(strcmp(ss_string(member,"node_a"),ss_string(c,"node_a"))||strcmp(ss_string(member,"node_b"),ss_string(c,"node_b"))||strcmp(ss_string(member,"material"),ss_string(c,"material"))||strcmp(ss_string(member,"section"),ss_string(c,"section")))return false;
 }
 if(cJSON_HasObjectItem(f,"assembly"))return s3_assembly_frame_valid(f);
 if(cJSON_GetArraySize(cells)!=cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(model,"members")))return false;
 return true;
}
