/* CP4.11 independent malformed-identity/control admission; no solver calls. */
#include "../src/spatial_view/view.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"Assembly audit line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static bool command(S3View *v,const char *value){cJSON *r=cJSON_CreateObject();cJSON_AddStringToObject(r,"operation","source");cJSON_AddItemToObject(r,"value",cJSON_Parse(value));bool ok=s3_control(v,r);cJSON_Delete(r);return ok;}
static cJSON *member_point(cJSON *f,bool mapped){cJSON *p;cJSON_ArrayForEach(p,cJSON_GetObjectItemCaseSensitive(f,"points"))if(!strcmp(ss_string(p,"kind"),"members")&&cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(p,"thermal_available"))==mapped)return p;return NULL;}
/* Stable IDs are scoped by entity kind; a node and a member may share text. */
static void rename_node(cJSON *r){cJSON *v;cJSON_ArrayForEach(v,r){if(cJSON_IsString(v)&&v->string&&(!strcmp(v->string,"id")||!strcmp(v->string,"node")||!strcmp(v->string,"node_a")||!strcmp(v->string,"node_b"))&&!strcmp(v->valuestring,"a"))cJSON_SetValuestring(v,"brace");else if(cJSON_IsArray(v)||cJSON_IsObject(v))rename_node(v);}}
static void unchanged(S3View *v,cJSON *before){cJSON *after=s3_display(v);CHECK(cJSON_Compare(before,after,1));cJSON_Delete(after);}
int main(int argc,char **argv){
 CHECK(argc==2);FILE *file=fopen(argv[1],"rb");CHECK(file);fseek(file,0,SEEK_END);long n=ftell(file);rewind(file);char *raw=malloc((size_t)n+1);CHECK(raw&&fread(raw,1,(size_t)n,file)==(size_t)n);fclose(file);raw[n]=0;
 S3View v;s3_init(&v);CHECK(s3_replace(&v,raw,(size_t)n));CHECK(command(&v,"\"cool\""));cJSON *before=s3_display(&v);CHECK(before);
 const char *invalid[]={"null","false","true","0","[]","{}","\"\"","\"unknown-source\""};
 for(unsigned i=0;i<sizeof invalid/sizeof *invalid;i++){CHECK(!command(&v,invalid[i]));unchanged(&v,before);}
 cJSON *original=cJSON_Parse(raw);CHECK(original);
 for(unsigned fault=0;fault<12;fault++){
  cJSON *bad=cJSON_Duplicate(original,1),*f=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(bad,"frames"),0),*a=cJSON_GetObjectItemCaseSensitive(f,"assembly"),*classes=cJSON_GetObjectItemCaseSensitive(a,"members"),*mapped=member_point(f,true),*neutral=member_point(f,false),*cell=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(f,"cells"),0);
  CHECK(mapped&&neutral&&cell);
  switch(fault){
   case 0:cJSON_ReplaceItemInObjectCaseSensitive(mapped,"source_id",cJSON_CreateString("cool"));break;
   case 1:cJSON_ReplaceItemInObjectCaseSensitive(mapped,"thermal_mode",cJSON_CreateString("mechanical_only"));break;
   case 2:cJSON_ReplaceItemInObjectCaseSensitive(neutral,"source_id",cJSON_CreateString("hot"));break;
   case 3:cJSON_ReplaceItemInObjectCaseSensitive(cJSON_GetArrayItem(classes,1),"member",cJSON_CreateString(ss_string(cJSON_GetArrayItem(classes,0),"member")));break;
   case 4:cJSON_ReplaceItemInObjectCaseSensitive(cJSON_GetArrayItem(classes,0),"thermal_fields_available",cJSON_CreateFalse());break;
   case 5:cJSON_DeleteItemFromObjectCaseSensitive(cJSON_GetObjectItemCaseSensitive(neutral,"fields"),"axial_force_n");break;
   case 6:cJSON_ReplaceItemInObjectCaseSensitive(cJSON_GetObjectItemCaseSensitive(mapped,"fields"),"temperature_k",cJSON_CreateNumber(0));break;
   case 7:cJSON_ReplaceItemInObjectCaseSensitive(cell,"material",cJSON_CreateString("wrong-material"));break;
   case 8:cJSON_ReplaceItemInObjectCaseSensitive(cell,"section",cJSON_CreateString("wrong-section"));break;
   case 9:cJSON_ReplaceItemInObjectCaseSensitive(mapped,"source_id",cJSON_CreateNull());break;
   case 10:cJSON_ReplaceItemInObjectCaseSensitive(cJSON_GetObjectItemCaseSensitive(neutral,"fields"),"elastic_strain",cJSON_CreateNull());break;
   case 11:cJSON_ReplaceItemInObjectCaseSensitive(cJSON_GetArrayItem(classes,0),"member",cJSON_CreateString(""));break;
  }
  char *bytes=cJSON_PrintUnformatted(bad);CHECK(bytes);CHECK(!s3_replace(&v,bytes,strlen(bytes)));unchanged(&v,before);free(bytes);cJSON_Delete(bad);
 }
 cJSON *alias=cJSON_Duplicate(original,1);rename_node(alias);char *aliased=cJSON_PrintUnformatted(alias);CHECK(aliased);CHECK(s3_replace(&v,aliased,strlen(aliased)));snprintf(v.selected_id,sizeof(v.selected_id),"brace");snprintf(v.selected_kind,sizeof(v.selected_kind),"nodes");v.selected_index=0;CHECK(s3_selected(&v));cJSON *linked=s3_linked(&v);CHECK(!cJSON_HasObjectItem(linked,"member_classification"));CHECK(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(linked,"parent_cells"))==0);CHECK(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(linked,"cells"))>0);cJSON_Delete(linked);cJSON_Delete(alias);free(aliased);
 cJSON_Delete(before);cJSON_Delete(original);s3_destroy(&v);free(raw);printf("CP4.11 native identity/admission audit PASS %u checks\n",checks);return 0;
}
