#include "../src/beam_view/history.h"
#include "../src/inspection/snapshot.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks,calls;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
CoreStructuralStatus tracked_step(CoreStructuralFiberBeam *o,uint64_t step,const CoreStructuralFiberBeamTarget *t,const CoreStructuralFiberTemperature *temperature,size_t max,CoreStructuralFiberBeamCancel c,void *ctx,CoreStructuralFiberBeamResult *r,CoreStructuralDiagnostic *d){calls++;return core_structural_fiber_beam_step_thermal(o,step,t,temperature,max,c,ctx,r,d);}
static bool cancel(void *p){unsigned *n=p;return ++*n>=30;}
static char *read_file(const char *path){FILE *f=fopen(path,"rb");CHECK(f);CHECK(!fseek(f,0,SEEK_END));long n=ftell(f);CHECK(n>0);rewind(f);char *s=calloc((size_t)n+1,1);CHECK(s);CHECK(fread(s,1,(size_t)n,f)==(size_t)n);fclose(f);return s;}
int main(int argc,char **argv){CHECK(argc==3);char *doc=read_file(argv[1]);SSBeamHistory *h=NULL;char error[192];CHECK(ss_beam_replace(&h,doc,strlen(doc),error));CHECK(h->count>30);SSBeamHistory *accepted=h,*copy=malloc(sizeof(*h));CHECK(copy);memcpy(copy,h,sizeof(*h));unsigned n=0;
 CHECK(!ss_beam_replace_cancel(&h,doc,strlen(doc),cancel,&n,error));CHECK(n>=30);CHECK(h==accepted&&!memcmp(h,copy,sizeof(*h)));
 cJSON *bad=ss_inspection_parse(doc,strlen(doc)),*steps=cJSON_GetObjectItemCaseSensitive(bad,"steps"),*last=cJSON_GetArrayItem(steps,cJSON_GetArraySize(steps)-1),*load=cJSON_GetObjectItemCaseSensitive(last,"load");cJSON_ReplaceItemInArray(load,cJSON_GetArraySize(load)-1,cJSON_CreateNumber(1e20));char *raw=ss_beam_print(bad);CHECK(raw);CHECK(!ss_beam_replace(&h,raw,strlen(raw),error));CHECK(h==accepted&&!memcmp(h,copy,sizeof(*h)));free(raw);cJSON_Delete(bad);
 SSBeamHistory *frozen=NULL;unsigned before=calls;CHECK(ss_beam_open(&frozen,argv[2],error));CHECK(calls==before&&frozen->frozen&&frozen->count==h->count);
 for(size_t i=0;i<h->count;i++){
  cJSON *a=ss_beam_result_json(h,i),*b=ss_beam_result_json(frozen,i);const char *extra[]={"frozen","physical_time_advance","source_sample","time_num","time_den","provenance"};for(unsigned k=0;k<6;k++)cJSON_DeleteItemFromObjectCaseSensitive(b,extra[k]);char *x=ss_beam_print(a),*y=ss_beam_print(b);CHECK(x&&y&&!strcmp(x,y));free(x);free(y);cJSON_Delete(a);cJSON_Delete(b);CHECK(frozen->sample[i]==i&&frozen->time_den[i]>0);CHECK(!memcmp(&h->result[i],&frozen->result[i],sizeof(h->result[i])));
 }
 char *bytes=read_file(argv[2]);char *sha=strstr(bytes,"payload_sha256");CHECK(sha);char *value=strchr(sha,':');CHECK(value);while(*value&&(*value<'a'||*value>'f')&&(*value<'0'||*value>'9'))value++;CHECK(*value);*value=*value=='a'?'b':'a';accepted=frozen;CHECK(!ss_beam_replace(&frozen,bytes,strlen(bytes),error));CHECK(frozen==accepted&&calls==before);free(bytes);free(copy);free(h);free(frozen);free(doc);printf("PASS thermal plastic atomic/frozen checks=%u; frozen step calls=0\n",checks);return 0;}
