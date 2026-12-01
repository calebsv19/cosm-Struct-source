#define _DARWIN_C_SOURCE
#include "../src/spatial_view/session.h"
#include "../src/results/history.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
static unsigned checks;
#define CHECK(x) do{assert(x);checks++;}while(0)
static void apply(S3View *v,const char *s){cJSON *r=ss_inspection_parse(s,strlen(s));CHECK(s3_control(v,r));cJSON_Delete(r);}
static void unchanged(S3View *v,const cJSON *before){cJSON *now=s3_display(v);CHECK(cJSON_Compare(before,now,1));cJSON_Delete(now);}
int main(int argc,char **argv){CHECK(argc==3);cJSON *root=s3_json_read(argv[1],32u*1024u*1024u);CHECK(root);char *raw=ss_history_print(root);S3View v;s3_init(&v);CHECK(s3_replace(&v,raw,strlen(raw)));free(raw);v.x=16;v.y=96;v.w=830;v.h=534;v.ready=true;CHECK(s3_fit(&v));apply(&v,"{\"operation\":\"comparison\",\"value\":true}");apply(&v,"{\"operation\":\"sample\",\"value\":40}");
 cJSON *before=s3_display(&v),*bad=cJSON_Duplicate(before,1);cJSON_ReplaceItemInObjectCaseSensitive(bad,"active_study",cJSON_CreateString("free-64-cycle"));CHECK(!s3_restore(&v,bad));unchanged(&v,before);cJSON_Delete(bad);
 /* Displayed active B retains its exact own provenance in native readback/session. */
 cJSON *readback=s3_readback(&v);CHECK(!strcmp(ss_string(cJSON_GetObjectItemCaseSensitive(readback,"active_provenance"),"request_id"),"restrained-64-cycle"));cJSON_Delete(readback);
 for(int k=0;k<4;k++){bad=cJSON_Duplicate(root,1);cJSON *f=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(bad,"frames"),0),*cell=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(f,"cells"),0);if(k==0)cJSON_DeleteItemFromObjectCaseSensitive(cell,"temperature_k");if(k==1)cJSON_ReplaceItemInObjectCaseSensitive(cell,"thermal_strain",cJSON_CreateNull());if(k==2)cJSON_DeleteItemFromObjectCaseSensitive(f,"summary");if(k==3)cJSON_ReplaceItemInObjectCaseSensitive(cell,"member",cJSON_CreateString("nonexistent"));raw=ss_history_print(bad);CHECK(!s3_replace(&v,raw,strlen(raw)));unchanged(&v,before);free(raw);cJSON_Delete(bad);}
 S3Session session;CHECK(s3_session_start(&session,&v,argv[2],"audit"));char pending[8256],response[8320];snprintf(pending,sizeof(pending),"%s/pending.json",session.root);snprintf(response,sizeof(response),"%s/responses/request.json",session.root);
 cJSON *request=cJSON_CreateObject();cJSON_AddStringToObject(request,"session_id","audit");cJSON_AddStringToObject(request,"request_id","request");cJSON_AddNumberToObject(request,"expected_revision",session.revision);cJSON_AddStringToObject(request,"content_sha256",ss_string(v.root,"content_sha256"));cJSON *cmd=cJSON_AddObjectToObject(request,"command");cJSON_AddStringToObject(cmd,"operation","magnification");cJSON_AddNumberToObject(cmd,"value",200.0);CHECK(s3_json_write(pending,request));size_t n;char *first=s3_json_bytes(pending,16384,&n);CHECK(first);CHECK(s3_session_poll(&session,&v));cJSON *reply=s3_json_read(response,65536);CHECK(reply);CHECK(!strcmp(ss_string(reply,"request_bytes"),first));CHECK(!strcmp(ss_string(cJSON_GetObjectItemCaseSensitive(reply,"active_provenance"),"request_id"),"restrained-64-cycle"));cJSON_Delete(reply);
 unsigned processed=session.commands;CHECK(s3_json_write(pending,request));CHECK(s3_session_poll(&session,&v));CHECK(session.commands==processed);
 /* Same values with changed whitespace are different bytes, not another effect. */
 FILE *file=fopen(pending,"wb");CHECK(file);fputs(first,file);fputs(" ",file);fclose(file);CHECK(s3_session_poll(&session,&v));CHECK(session.commands==processed+1);CHECK(v.magnification==200);reply=s3_json_read(response,65536);CHECK(!strcmp(ss_string(reply,"request_bytes"),first));cJSON_Delete(reply);
 free(first);cJSON_Delete(request);cJSON_Delete(before);cJSON_Delete(root);s3_session_close(&session,&v);s3_destroy(&v);printf("CP3.8 native secondary audit PASS %u checks\n",checks);return 0;}
