#include "command_internal.h"
#include "core_structural_dynamic_system.h"
#include <string.h>
static CoreStructuralStatus fail(CoreStructuralDiagnostic *d,const char *message){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;(void)snprintf(d->message,sizeof(d->message),"%s",message);return d->status;}
CoreStructuralStatus ss_dynamic_history(const cJSON *h,CoreStructuralHistory *out,double time,CoreStructuralHistorySample *value,CoreStructuralDiagnostic *d){
    CoreStructuralHistory history={0};CoreStructuralHistorySample sample={.value=1};
    if(h){const char *keys[]={"knots","interpolation","outside"};const cJSON *knots=cJSON_GetObjectItemCaseSensitive(h,"knots"),*interpolation=cJSON_GetObjectItemCaseSensitive(h,"interpolation"),*outside=cJSON_GetObjectItemCaseSensitive(h,"outside");
        if(!ss_json_optional_object(h,keys,1,3)||!cJSON_IsArray(knots)||cJSON_GetArraySize(knots)<2||cJSON_GetArraySize(knots)>128)return fail(d,"Invalid history knots");history.outside=CORE_STRUCTURAL_HISTORY_REJECT;
        if(interpolation){if(!cJSON_IsString(interpolation))return fail(d,"Invalid history interpolation");if(!strcmp(interpolation->valuestring,"smooth"))history.interpolation=CORE_STRUCTURAL_HISTORY_SMOOTH;else if(strcmp(interpolation->valuestring,"linear"))return fail(d,"Unknown history interpolation");}
        if(outside){if(!cJSON_IsString(outside))return fail(d,"Invalid history endpoint policy");if(!strcmp(outside->valuestring,"hold"))history.outside=CORE_STRUCTURAL_HISTORY_HOLD;else if(strcmp(outside->valuestring,"reject"))return fail(d,"Unknown history endpoint policy");}
        const char *fields[]={"time_s","value"};for(const cJSON *v=knots->child;v;v=v->next){size_t i=history.count++;if(!ss_json_object(v,fields,2)||!ss_json_number(v,"time_s",&history.time[i])||!ss_json_number(v,"value",&history.value[i]))return fail(d,"Invalid history knot fields");}
        CoreStructuralStatus status=core_structural_history_evaluate(&history,time,&sample,d);if(status!=CORE_STRUCTURAL_OK)return status;
    }
    *out=history;*value=sample;return CORE_STRUCTURAL_OK;
}
