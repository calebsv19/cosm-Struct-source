#include "../src/beam_view/view.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static char *readfile(const char *path){FILE *f=fopen(path,"rb");CHECK(f);CHECK(!fseek(f,0,SEEK_END));long n=ftell(f);CHECK(n>0);rewind(f);char *s=calloc((size_t)n+1,1);CHECK(s);CHECK(fread(s,1,(size_t)n,f)==(size_t)n);fclose(f);return s;}
static void refuse(SSBeamView *v,const char *bytes,size_t length){
 SSBeamHistory *before=v->history,*copy=malloc(sizeof(*copy));CHECK(copy);memcpy(copy,before,sizeof(*copy));
 CHECK(!ss_beam_replace(&v->history,bytes,length,v->notice));CHECK(before==v->history);CHECK(!memcmp(copy,v->history,sizeof(*copy)));free(copy);
}
static void key(SSBeamView *v,SDL_Keycode code){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=code;CHECK(ss_beam_event(v,&e));}
int main(int argc,char **argv){CHECK(argc==4);SSBeamView v;ss_beam_view_init(&v);
 for(int example=1;example<4;example++){
  CHECK(ss_beam_view_open(&v,argv[example]));CHECK(v.history->count==10);CHECK(strlen(v.history->sha256)==64);
  const CoreStructuralFiberBeamResult *last=&v.history->result[9];double q=0;
  for(size_t p=0;p<2*v.history->model.elements*v.history->model.fibers;p++)q=fmax(q,last->material[p].accumulated_plastic_strain);CHECK(q>0);
  if(example<3)CHECK(fabs(last->displacement[3*v.history->model.elements+1])>1e-7);else CHECK(last->material[0].stress_pa>1e8);
  SSBeamHistory *frozen=malloc(sizeof(*frozen));CHECK(frozen);memcpy(frozen,v.history,sizeof(*frozen));
  for(unsigned i=0;i<10;i++){
   key(&v,SDLK_RIGHTBRACKET);key(&v,SDLK_DOWN);key(&v,SDLK_PAGEDOWN);key(&v,SDLK_END);
   bool available;double value=ss_beam_value(&v,v.frame,v.section,v.fiber,&available);double low,high;ss_beam_range(&v,&low,&high);
   CHECK(isfinite(value)&&isfinite(low)&&isfinite(high));CHECK(!available||(value>=low-1e-9&&value<=high+1e-9));
   cJSON *out=ss_beam_readback(&v);CHECK(out);CHECK(cJSON_GetObjectItemCaseSensitive(out,"accepted_step")->valuedouble==10);CHECK(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(out,"points"))==(int)(2*v.history->model.elements*v.history->model.fibers));cJSON_Delete(out);
   key(&v,SDLK_HOME);key(&v,SDLK_SPACE);ss_beam_advance(&v,.25);CHECK(v.frame==1);key(&v,SDLK_SPACE);key(&v,SDLK_LEFT);CHECK(v.frame==0);
  }
  for(unsigned i=0;i<1000;i++){ss_beam_advance(&v,NAN);ss_beam_advance(&v,-1);}
  CHECK(!memcmp(frozen,v.history,sizeof(*frozen)));free(frozen);
 }
 char *text=readfile(argv[2]);refuse(&v,text,SS_BEAM_INPUT_BYTES+1);refuse(&v,"{}",2);refuse(&v,"{",1);refuse(&v,"{\"x\":1,\"x\":2}",13);refuse(&v,text,strlen(text)-2);
 cJSON *root=cJSON_Parse(text);CHECK(root);const cJSON *originalsteps=cJSON_GetObjectItemCaseSensitive(root,"steps");cJSON *first=cJSON_GetArrayItem(originalsteps,0);
 cJSON_AddNumberToObject(root,"unknown",1);char *bad=cJSON_PrintUnformatted(root);refuse(&v,bad,strlen(bad));free(bad);cJSON_DeleteItemFromObjectCaseSensitive(root,"unknown");
 cJSON_ReplaceItemInArray(cJSON_GetObjectItemCaseSensitive(first,"temperature_k"),0,cJSON_CreateNumber(-1));bad=cJSON_PrintUnformatted(root);refuse(&v,bad,strlen(bad));free(bad);
 cJSON_Delete(root);root=cJSON_Parse(text);cJSON *steps=cJSON_GetObjectItemCaseSensitive(root,"steps");
 cJSON_DeleteItemFromArray(steps,9);for(int i=9;i<65;i++)cJSON_AddItemToArray(steps,cJSON_Duplicate(cJSON_GetArrayItem(steps,8),1));
 bad=cJSON_PrintUnformatted(root);refuse(&v,bad,strlen(bad));free(bad);cJSON_DeleteItemFromArray(steps,64);
 bad=cJSON_PrintUnformatted(root);CHECK(ss_beam_replace(&v.history,bad,strlen(bad),v.notice));CHECK(v.history->count==64);free(bad);cJSON_Delete(root);
 /* Later numerical refusal must preserve all previously opened history bytes. */
 root=cJSON_Parse(text);steps=cJSON_GetObjectItemCaseSensitive(root,"steps");cJSON *load=cJSON_GetObjectItemCaseSensitive(cJSON_GetArrayItem(steps,9),"load");cJSON_ReplaceItemInArray(load,cJSON_GetArraySize(load)-1,cJSON_CreateNumber(1e100));bad=cJSON_PrintUnformatted(root);refuse(&v,bad,strlen(bad));CHECK(strstr(v.notice,"Increment 10 refused"));free(bad);cJSON_Delete(root);free(text);
 SSBeamHistory *before=v.history;CHECK(!ss_beam_open(&v.history,"/dev/null",v.notice));CHECK(before==v.history);CHECK(!ss_beam_open(&v.history,"/does-not-exist",v.notice));CHECK(before==v.history);
 ss_beam_view_destroy(&v);printf("Beam history integration PASS %u checks\n",checks);return 0;
}
