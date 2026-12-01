#include "command_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>

bool ss_mcp_message(StructuralSimApp *, const cJSON *, bool *, bool *, cJSON **);
static bool unique_tree(const cJSON *value) {
    if(cJSON_IsNumber(value)&&!isfinite(value->valuedouble))return false;
    for(const cJSON *v=value->child;v;v=v->next) {
        if(cJSON_IsObject(value))for(const cJSON *previous=value->child;previous!=v;previous=previous->next)
            if(!strcmp(v->string,previous->string))return false;
        if(!unique_tree(v))return false;
    }
    return true;
}
bool ss_request_id(const cJSON *id) {
    return (cJSON_IsString(id)&&id->valuestring[0]) || (cJSON_IsNumber(id)&&isfinite(id->valuedouble)&&
        id->valuedouble>=0&&id->valuedouble<=(double)SS_JSON_INTEGER_MAX&&floor(id->valuedouble)==id->valuedouble);
}
static cJSON *agent_message(StructuralSimApp *a,const cJSON *message) {
    const char *const keys[]={"id","command","arguments"};
    const cJSON *id=cJSON_GetObjectItemCaseSensitive(message,"id"),*command=cJSON_GetObjectItemCaseSensitive(message,"command"),*args=cJSON_GetObjectItemCaseSensitive(message,"arguments");
    CoreStructuralDiagnostic diagnostic={0};cJSON *payload=NULL;
    CoreStructuralStatus status=CORE_STRUCTURAL_INVALID_ARGUMENT;
    if(ss_json_object(message,keys,3)&&ss_request_id(id)&&cJSON_IsString(command))
        status=ss_command_execute(a,command->valuestring,args,&payload,&diagnostic);
    else { diagnostic.status=status;(void)snprintf(diagnostic.message,sizeof(diagnostic.message),"Invalid typed command envelope"); }
    cJSON *response=cJSON_CreateObject();if(!response){cJSON_Delete(payload);return NULL;}
    cJSON_AddItemToObject(response,"id",ss_request_id(id)?cJSON_Duplicate(id,true):cJSON_CreateNull());
    cJSON_AddBoolToObject(response,"ok",status==CORE_STRUCTURAL_OK);cJSON_AddNumberToObject(response,"revision",(double)a->session.revision);
    cJSON_AddItemToObject(response,status==CORE_STRUCTURAL_OK?"result":"error",status==CORE_STRUCTURAL_OK?payload:ss_diagnostic_json(&diagnostic));
    return response;
}
bool ss_run_stdio(StructuralSimApp *a,bool mcp) {
    unsigned char *line=core_alloc(STRUCTURAL_SIM_INPUT_LIMIT+1u);
    if(!line) { a->diagnostic.status=CORE_STRUCTURAL_ALLOCATION_FAILED;(void)snprintf(a->diagnostic.message,sizeof(a->diagnostic.message),"Stdio input allocation failed");return false; }
    bool started=false,ready=false,ok=true;
    for(;;) {
        size_t length=0;bool over=false;int value;
        while((value=fgetc(stdin))!=EOF&&value!='\n') {
            if(length<STRUCTURAL_SIM_INPUT_LIMIT)line[length++]=(unsigned char)value;else over=true;
        }
        if(!length&&!over&&value==EOF)break;
        line[length]=0;
        cJSON *message=NULL,*response=NULL;
        if(!over&&ss_json_lexical(line,length)) {
            message=cJSON_ParseWithLengthOpts((const char *)line,length+1,NULL,1);
            if(message&&!unique_tree(message)){cJSON_Delete(message);message=NULL;}
        }
        if(mcp)ok=ss_mcp_message(a,message,&started,&ready,&response);
        else response=agent_message(a,message);
        cJSON_Delete(message);
        if(response) {
            char *text=cJSON_PrintUnformatted(response);cJSON_Delete(response);
            if(!text){ok=false;break;}
            bool written=fputs(text,stdout)>=0&&fputc('\n',stdout)!=EOF&&fflush(stdout)==0;cJSON_free(text);
            if(!written){ok=false;break;}
        } else if(!mcp||!ok) {ok=false;break;}
        if(value==EOF)break;
    }
    if(ferror(stdin))ok=false;
    core_free(line);
    if(!ok){a->diagnostic.status=CORE_STRUCTURAL_INVALID_ARGUMENT;(void)snprintf(a->diagnostic.message,sizeof(a->diagnostic.message),"Stdio transport I/O or serialization failed");return false;}
    a->exit_code=0;return true;
}
