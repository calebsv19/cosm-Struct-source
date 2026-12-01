#define _DARWIN_C_SOURCE
#define _XOPEN_SOURCE 700
#include "../src/runtime/command_internal.h"
#include "core_base.h"
#include <stdlib.h>
#include <string.h>
static int failure_at, allocation_index;
static void *fault_malloc(size_t size) { return allocation_index++==failure_at ? NULL : malloc(size); }
static CoreStructuralStatus fault_apply(StructuralSimSession *s,const CoreStructuralModel *m,uint64_t expected,CoreStructuralDiagnostic *d) {
    CoreStructuralStatus status=structural_sim_session_apply(s,m,expected,d);
    if(status==CORE_STRUCTURAL_OK) { allocation_index=0;cJSON_Hooks hooks={fault_malloc,free};cJSON_InitHooks(&hooks); }
    return status;
}
#define structural_sim_session_apply fault_apply
#define ss_command_execute fault_command_execute
#include "../src/runtime/command_dispatch.c"
#undef ss_command_execute
#undef structural_sim_session_apply
#define CHECK(x) do { if(!(x)){fprintf(stderr,"command completion line %d allocation %d\n",__LINE__,failure_at);return 1;} }while(0)
int main(int argc,char **argv) {
    CHECK(argc==2);
    unsigned refused=0,complete=0;
    for(failure_at=0;failure_at<90;failure_at++) {
        StructuralSimApp a={0};CoreStructuralDiagnostic d={0};cJSON *out=NULL;
        CHECK(realpath(argv[1],a.input_root));a.candidate=core_calloc(1,sizeof(*a.candidate));CHECK(a.candidate);
        cJSON *args=cJSON_CreateObject();cJSON_AddStringToObject(args,"path","examples/frame.json");cJSON_AddNumberToObject(args,"expected_revision",0);
        CoreStructuralStatus status=fault_command_execute(&a,"apply_model",args,&out,&d);cJSON_InitHooks(NULL);
        CHECK(a.session.analysis&&a.session.revision==1);
        if(status==CORE_STRUCTURAL_OK) {
            CHECK(out&&cJSON_GetArraySize(out)==11);
            CHECK(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(out,"counts"))==11);
            CHECK(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(out,"bounds_m"))==4);complete++;
        } else { CHECK(status==CORE_STRUCTURAL_ALLOCATION_FAILED&&!out&&strstr(d.message,"accepted"));refused++; }
        cJSON_Delete(out);out=NULL;
        CHECK(ss_command_execute(&a,"apply_model",args,&out,&d)==CORE_STRUCTURAL_INVALID_ARGUMENT&&a.session.revision==1);
        cJSON_Delete(args);args=cJSON_CreateObject();
        CHECK(ss_command_execute(&a,"session_state",args,&out,&d)==CORE_STRUCTURAL_OK);
        CHECK(cJSON_GetObjectItemCaseSensitive(out,"revision")->valuedouble==1);
        CHECK(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(out,"has_model")));
        CHECK(cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(out,"has_result")));
        cJSON_Delete(out);cJSON_Delete(args);structural_sim_session_destroy(&a.session);core_free(a.candidate);
    }
    CHECK(refused&&complete);printf("Command completion: %u serialization refusals, %u complete replies; accepted owner and stale retry/readback preserved\n",refused,complete);return 0;
}
