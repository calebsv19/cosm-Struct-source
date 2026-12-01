#include "../src/spatial_view/view.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"Assembly native failure line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static bool command(S3View *v,const char *op,const char *value){cJSON *r=cJSON_CreateObject();cJSON_AddStringToObject(r,"operation",op);if(value)cJSON_AddItemToObject(r,"value",cJSON_Parse(value));bool ok=s3_control(v,r);cJSON_Delete(r);return ok;}
static char *bytes(cJSON *r){return cJSON_PrintUnformatted(r);}
int main(int argc,char **argv){CHECK(argc==2);FILE *file=fopen(argv[1],"rb");CHECK(file);fseek(file,0,SEEK_END);long n=ftell(file);rewind(file);char *raw=malloc((size_t)n+1);CHECK(raw&&fread(raw,1,(size_t)n,file)==(size_t)n);fclose(file);raw[n]=0;S3View v;s3_init(&v);CHECK(s3_replace(&v,raw,(size_t)n));CHECK(s3_assembly(v.root));CHECK(command(&v,"case","2"));CHECK(!command(&v,"sample","40"));CHECK(v.frame==2);CHECK(!command(&v,"case","true"));CHECK(!command(&v,"case","63"));
 char label[512];s3_thermal_label(&v,label,sizeof(label));CHECK(strstr(label,"Assembly case 2"));CHECK(!strstr(label,"TS9 sample"));
 CHECK(command(&v,"parent_member","\"brace\""));const cJSON *p=s3_selected(&v);CHECK(p);CHECK(cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(p,"thermal_available")));CHECK(!cJSON_HasObjectItem(cJSON_GetObjectItemCaseSensitive(p,"fields"),"temperature_k"));CHECK(cJSON_IsNumber(cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(p,"fields"),"axial_force_n")));
 cJSON *linked=s3_linked(&v);CHECK(!strcmp(ss_string(cJSON_GetObjectItemCaseSensitive(linked,"member_classification"),"mode"),"mechanical_only"));CHECK(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(linked,"cells"))==0);cJSON_Delete(linked);
 CHECK(command(&v,"source","\"cool\""));linked=s3_linked(&v);CHECK(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(linked,"source_cells"))==4);const cJSON *cell=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(linked,"cells"),0);CHECK(cJSON_GetObjectItemCaseSensitive(cell,"source_sample")->valueint==80);CHECK(!strcmp(ss_string(cell,"parent_member"),"column"));cJSON_Delete(linked);
 CHECK(command(&v,"comparison","true"));CHECK(!strcmp(ss_string(s3_active_provenance(&v),"request_id"),"assembly-compare"));CHECK(command(&v,"quantity","\"axial_force_n\""));cJSON *display=s3_display(&v);CHECK(!strcmp(ss_string(display,"schema"),"structural_sim_thermal_assembly_display_v1"));CHECK(cJSON_HasObjectItem(display,"case_index")&&!cJSON_HasObjectItem(display,"sample"));CHECK(s3_restore(&v,display));
 cJSON *bad=cJSON_Duplicate(display,1);cJSON_ReplaceItemInObjectCaseSensitive(bad,"case_index",cJSON_CreateNumber(63));CHECK(!s3_restore(&v,bad));cJSON_Delete(bad);cJSON *after=s3_display(&v);CHECK(cJSON_Compare(display,after,1));cJSON_Delete(after);cJSON_Delete(display);
 cJSON *original=cJSON_Parse(raw);CHECK(original);
 for(unsigned fault=0;fault<4;fault++){bad=cJSON_Duplicate(original,1);cJSON *frame=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(bad,"frames"),0),*a=cJSON_GetObjectItemCaseSensitive(frame,"assembly");
  if(fault==0)cJSON_DeleteItemFromObjectCaseSensitive(a,"members");
  if(fault==1)cJSON_ReplaceItemInObjectCaseSensitive(cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(frame,"cells"),0),"source_sample",cJSON_CreateNumber(99));
  if(fault==2)cJSON_ReplaceItemInObjectCaseSensitive(cJSON_GetObjectItemCaseSensitive(a,"global_case"),"case_index",cJSON_CreateNumber(55));
  if(fault==3){cJSON *point;cJSON_ArrayForEach(point,cJSON_GetObjectItemCaseSensitive(frame,"points"))if(!strcmp(ss_string(point,"kind"),"members")&&cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(point,"thermal_available")))cJSON_AddNumberToObject(cJSON_GetObjectItemCaseSensitive(point,"fields"),"temperature_k",0);}
  char *b=bytes(bad);CHECK(b);CHECK(!s3_replace(&v,b,strlen(b)));CHECK(v.frame==2&&v.comparison);free(b);cJSON_Delete(bad);
 }
 cJSON_Delete(original);s3_destroy(&v);free(raw);printf("Assembly native inspection/control/admission PASS %u checks\n",checks);return 0;}
