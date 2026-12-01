#include "command_internal.h"
#include <string.h>

bool ss_request_id(const cJSON *);
static cJSON *envelope(const cJSON *id) {
    cJSON *r=cJSON_CreateObject();if(!r)return NULL;
    cJSON_AddStringToObject(r,"jsonrpc","2.0");cJSON_AddItemToObject(r,"id",ss_request_id(id)?cJSON_Duplicate(id,true):cJSON_CreateNull());return r;
}
static cJSON *error(const cJSON *id,int code,const char *message) {
    cJSON *r=envelope(id);if(!r)return NULL;cJSON *e=cJSON_AddObjectToObject(r,"error");
    cJSON_AddNumberToObject(e,"code",code);cJSON_AddStringToObject(e,"message",message);return r;
}
static cJSON *catalog(void) {
    cJSON *result=cJSON_CreateObject();if(!result)return NULL;cJSON *tools=cJSON_AddArrayToObject(result,"tools");
    for(size_t i=0;ss_command_name(i);++i) {
        const char *name=ss_command_name(i);cJSON *tool=cJSON_CreateObject();
        cJSON_AddStringToObject(tool,"name",name);cJSON_AddStringToObject(tool,"description",ss_command_description(i));
        cJSON_AddItemToObject(tool,"inputSchema",ss_command_schema(name));
        cJSON *annotations=cJSON_AddObjectToObject(tool,"annotations");
        cJSON_AddBoolToObject(annotations,"readOnlyHint",strcmp(name,"apply_model")&&strcmp(name,"solve_static")&&strcmp(name,"dynamic_open")&&strcmp(name,"dynamic_advance")&&strcmp(name,"dynamic_time")&&strcmp(name,"dynamic_restore")&&strcmp(name,"dynamic_close"));
        cJSON_AddBoolToObject(annotations,"destructiveHint",false);cJSON_AddBoolToObject(annotations,"openWorldHint",false);
        cJSON_AddItemToArray(tools,tool);
    }
    return result;
}
bool ss_mcp_message(StructuralSimApp *a,const cJSON *message,bool *started,bool *ready,cJSON **out) {
    if(!message){*out=error(NULL,-32700,"Parse error or request exceeds input bound");return *out!=NULL;}
    const char *const keys[]={"jsonrpc","method","id","params"};
    const cJSON *id=cJSON_GetObjectItemCaseSensitive(message,"id"),*method=cJSON_GetObjectItemCaseSensitive(message,"method"),
        *version=cJSON_GetObjectItemCaseSensitive(message,"jsonrpc"),*params=cJSON_GetObjectItemCaseSensitive(message,"params");
    if(!ss_json_optional_object(message,keys,2,4)||!cJSON_IsString(version)||strcmp(version->valuestring,"2.0")||!cJSON_IsString(method)||
        (id&&!ss_request_id(id))) { *out=error(NULL,-32600,"Invalid JSON-RPC request");return *out!=NULL; }
    if(!id) {
        if(!strcmp(method->valuestring,"notifications/initialized")&&*started&&(!params||ss_json_object(params,NULL,0)))*ready=true;
        return true; /* Notifications cannot invoke tools or mutate the owner. */
    }
    const char *name=method->valuestring;cJSON *result=NULL;
    if(!strcmp(name,"ping")) {
        if(params&&!ss_json_object(params,NULL,0)){*out=error(id,-32602,"Invalid ping params");return *out!=NULL;}
        result=cJSON_CreateObject();
    } else if(!strcmp(name,"initialize")) {
        const char *const init_keys[]={"protocolVersion","capabilities","clientInfo"};
        const cJSON *protocol=cJSON_GetObjectItemCaseSensitive(params,"protocolVersion"),*caps=cJSON_GetObjectItemCaseSensitive(params,"capabilities"),
            *client=cJSON_GetObjectItemCaseSensitive(params,"clientInfo");
        if(*started||!ss_json_object(params,init_keys,3)||!cJSON_IsString(protocol)||!cJSON_IsObject(caps)||!cJSON_IsObject(client)||
            !cJSON_IsString(cJSON_GetObjectItemCaseSensitive(client,"name"))||!cJSON_IsString(cJSON_GetObjectItemCaseSensitive(client,"version"))) {
            *out=error(id,-32602,"Invalid or repeated initialize");return *out!=NULL;
        }
        result=cJSON_Parse("{\"protocolVersion\":\"2025-11-25\",\"capabilities\":{\"tools\":{\"listChanged\":false}},\"serverInfo\":{\"name\":\"structural_sim\"}}");
        if(result)cJSON_AddStringToObject(cJSON_GetObjectItemCaseSensitive(result,"serverInfo"),"version",STRUCTURAL_SIM_VERSION);
        *started=true;
    } else if(!*ready) { *out=error(id,-32002,"Initialize and initialized notification required");return *out!=NULL; }
    else if(!strcmp(name,"tools/list")) {
        if(params&&!ss_json_object(params,NULL,0)){*out=error(id,-32602,"Invalid tools/list params");return *out!=NULL;}
        result=catalog();
    } else if(!strcmp(name,"tools/call")) {
        const char *const call_keys[]={"name","arguments"};
        const cJSON *tool=cJSON_GetObjectItemCaseSensitive(params,"name"),*args=cJSON_GetObjectItemCaseSensitive(params,"arguments");
        cJSON *empty=args?NULL:cJSON_CreateObject();if(!args)args=empty;
        if(!ss_json_optional_object(params,call_keys,1,2)||!cJSON_IsString(tool)||!ss_command_arguments(tool->valuestring,args)) {
            cJSON_Delete(empty);*out=error(id,-32602,"Unknown tool or invalid tool arguments");return *out!=NULL;
        }
        CoreStructuralDiagnostic diagnostic={0};cJSON *payload=NULL;
        CoreStructuralStatus status=ss_command_execute(a,tool->valuestring,args,&payload,&diagnostic);cJSON_Delete(empty);
        if(status!=CORE_STRUCTURAL_OK)payload=ss_diagnostic_json(&diagnostic);
        if(!payload)return false;
        char *text=cJSON_PrintUnformatted(payload);if(!text){cJSON_Delete(payload);return false;}
        result=cJSON_CreateObject();if(!result){cJSON_free(text);cJSON_Delete(payload);return false;}
        cJSON_AddBoolToObject(result,"isError",status!=CORE_STRUCTURAL_OK);cJSON_AddItemToObject(result,"structuredContent",payload);
        cJSON *content=cJSON_AddArrayToObject(result,"content"),*item=cJSON_CreateObject();
        cJSON_AddStringToObject(item,"type","text");cJSON_AddStringToObject(item,"text",text);cJSON_free(text);cJSON_AddItemToArray(content,item);
    } else { *out=error(id,-32601,"Method not found");return *out!=NULL; }
    if(!result)return false;
    *out=envelope(id);if(!*out){cJSON_Delete(result);return false;}
    cJSON_AddItemToObject(*out,"result",result);return true;
}
