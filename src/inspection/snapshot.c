#include "snapshot.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
const char *ss_string(const cJSON *v,const char *key){const cJSON *x=cJSON_GetObjectItemCaseSensitive(v,key);return cJSON_IsString(x)?x->valuestring:"unavailable";}
static bool finite_tree(const cJSON *v,unsigned depth){if(depth>16)return false;for(;v;v=v->next){if(cJSON_IsNumber(v)&&!isfinite(v->valuedouble))return false;if(cJSON_IsObject(v)){unsigned fields=0;for(const cJSON *x=v->child;x;x=x->next)if(++fields>128)return false;for(const cJSON *x=v->child;x;x=x->next)for(const cJSON *y=v->child;y!=x;y=y->next)if(!strcmp(x->string,y->string))return false;}if(v->child&&!finite_tree(v->child,depth+1))return false;}return true;}
static bool utf8(const unsigned char *s,size_t n){for(size_t i=0;i<n;){unsigned c=s[i++];if(c<128)continue;unsigned more;unsigned value;if(c>=194&&c<=223){more=1;value=c&31;}else if(c>=224&&c<=239){more=2;value=c&15;}else if(c>=240&&c<=244){more=3;value=c&7;}else return false;if(i+more>n)return false;unsigned count=more;while(more--){c=s[i++];if((c&192)!=128)return false;value=(value<<6)|(c&63);}if((count==2&&value<2048)||(count==3&&value<65536)||value>1114111||(value>=55296&&value<=57343))return false;}return true;}
cJSON *ss_inspection_parse(const char *bytes,size_t size){if(!bytes||!size||size>32u*1024u*1024u||memchr(bytes,0,size)||!utf8((const unsigned char *)bytes,size))return NULL;for(size_t i=0;i+1<size;i++)if(bytes[i]==92){if(i+5<size&&!memcmp(bytes+i,"\\u0000",6))return NULL;i++;}char *copy=malloc(size+1);if(!copy)return NULL;memcpy(copy,bytes,size);copy[size]=0;const char *end=NULL;cJSON *r=cJSON_ParseWithLengthOpts(copy,size+1,&end,1);free(copy);if(r&&!finite_tree(r,0)){cJSON_Delete(r);r=NULL;}return r;}
static bool hash_valid(const char *h){if(strlen(h)!=64)return false;for(size_t i=0;i<64;i++)if(!((h[i]>='0'&&h[i]<='9')||(h[i]>='a'&&h[i]<='f')))return false;return true;}
static bool profile_valid(const char *p){return !strcmp(p,"frame_2d")||!strcmp(p,"membrane_2d")||!strcmp(p,"plate_2d");}
bool ss_inspection_replace(SSInspection *s,const char *bytes,size_t size){
 cJSON *r=ss_inspection_parse(bytes,size);
 const cJSON *m=cJSON_GetObjectItemCaseSensitive(r,"model"),*c=cJSON_GetObjectItemCaseSensitive(r,"case");
 if(!r||!finite_tree(r,0)||!profile_valid(ss_string(r,"profile"))||!hash_valid(ss_string(r,"model_sha256"))||!cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(r,"physical_time_advance"))||!cJSON_IsString(cJSON_GetObjectItemCaseSensitive(r,"request_id"))||!cJSON_IsString(cJSON_GetObjectItemCaseSensitive(r,"case_id"))||strcmp(ss_string(r,"case_status"),ss_string(c,"status"))||strcmp(ss_string(r,"schema"),"structural_sim_inspection_v1")||!cJSON_IsObject(m)||!cJSON_IsArray(cJSON_GetObjectItemCaseSensitive(m,"nodes"))||!cJSON_IsObject(c)||strcmp(ss_string(r,"profile"),ss_string(m,"profile"))||strcmp(ss_string(r,"model_sha256"),ss_string(c,"model_sha256"))){cJSON_Delete(r);snprintf(s->error,sizeof(s->error),"Invalid inspection bundle; previous snapshot retained");return false;}
 cJSON_Delete(s->root);s->root=r;s->generation++;s->error[0]=0;return true;
}
void ss_inspection_destroy(SSInspection *s){cJSON_Delete(s->root);s->root=NULL;}
