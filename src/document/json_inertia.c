#include "document_internal.h"
bool ss_json_inertia(const cJSON *list,CoreStructuralFrameInertia *out){
    if(!out)return false;CoreStructuralFrameInertia candidate={0};if(!list){*out=candidate;return true;}
    if(!cJSON_IsArray(list)||cJSON_GetArraySize(list)>128)return false;const char *keys[]={"id","node","mass_kg","inertia_kg_m2"};
    for(const cJSON *v=list->child;v;v=v->next){CoreStructuralAttachedMass *m=&candidate.masses[candidate.count++];
        if(!ss_json_optional_object(v,keys,3,4)||!ss_json_id(v,"id",m->id)||!ss_json_id(v,"node",m->node)||!ss_json_number(v,"mass_kg",&m->mass_kg))return false;
        if(cJSON_HasObjectItem(v,"inertia_kg_m2")&&!ss_json_number(v,"inertia_kg_m2",&m->inertia_kg_m2))return false;
    }*out=candidate;return true;
}
