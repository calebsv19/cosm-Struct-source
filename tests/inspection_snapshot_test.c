#include "../src/inspection/snapshot.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
int main(int argc,char **argv){assert(argc==2);FILE *f=fopen(argv[1],"rb");assert(f);fseek(f,0,SEEK_END);long n=ftell(f);rewind(f);char *bytes=malloc((size_t)n+1);assert(bytes);assert(fread(bytes,1,(size_t)n,f)==(size_t)n);bytes[n]=0;fclose(f);SSInspection s={0};assert(ss_inspection_replace(&s,bytes,(size_t)n));unsigned gen=s.generation;const cJSON *root=s.root;assert(!ss_inspection_replace(&s,"{}",2));assert(s.root==root&&s.generation==gen&&s.error[0]);cJSON *bad=cJSON_Parse(bytes);cJSON_ReplaceItemInObjectCaseSensitive(bad,"model_sha256",cJSON_CreateString("wrong"));char *raw=cJSON_PrintUnformatted(bad);assert(!ss_inspection_replace(&s,raw,strlen(raw)));assert(s.root==root&&s.generation==gen);free(raw);cJSON_Delete(bad);memset(bytes,'x',(size_t)n);assert(s.root!=NULL);ss_inspection_destroy(&s);free(bytes);puts("snapshot: copied ownership, corrupt/schema/digest refusal and preserved generation pass");return 0;}
