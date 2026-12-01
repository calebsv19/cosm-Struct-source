#define _DARWIN_C_SOURCE 1
#define _POSIX_C_SOURCE 200809L
#include "../src/beam_lab/lab.h"
#include "../src/plastic_frame/lab.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"yield controller line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static void settle(SSPlasticFrameLab *s){for(unsigned i=0;i<10000;i++){ss_pf_poll(s);if(s->settled_revision==s->requested_revision&&s->accepted_revision)return;SDL_Delay(1);}CHECK(false);}
void ss_test_yield_region_controller(void){
 SSLab lab;CHECK(ss_lab_init(&lab));CHECK(ss_pf_open(&lab,SS_GUI_SOURCE_ROOT "/examples/yield_region_plastic.json"));SSPlasticFrameLab *s=lab.plastic_frame;settle(s);
 CHECK(s->doc.surface_integration[0]);CHECK(s->doc.model.x_m[1]==.005);
 for(unsigned i=1;i<=8;i++)CHECK(ss_pf_request(s,i/8.,false));CHECK(ss_pf_request(s,0,false));settle(s);
 CHECK(s->accepted_factor==0);CHECK(s->accepted.state.displacement[25]>.00048&&s->accepted.state.displacement[25]<.00052);
 /* A rejected duplicate rule must preserve the entire decoded destination. */
 cJSON *bad=cJSON_Duplicate(s->document,true);cJSON *member=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(bad,"members"),0);cJSON_AddStringToObject(member,"section_integration","midpoint16");
 SSPlasticFrameDocument *out=malloc(sizeof(*out)),*before=malloc(sizeof(*before));CHECK(out&&before);memset(out,0x5a,sizeof(*out));memcpy(before,out,sizeof(*out));CoreStructuralDiagnostic d={0};CHECK(!ss_pf_decode(bad,out,&d));CHECK(!memcmp(out,before,sizeof(*out)));cJSON_Delete(bad);free(out);free(before);
 char scratch[]="/private/tmp/ss-yield-save-XXXXXX";CHECK(mkdtemp(scratch));char path[256];snprintf(path,sizeof(path),"%s/saved.json",scratch);CHECK(ss_pf_save(s,path));CHECK(!ss_pf_save(s,path));
 CoreStructuralPlasticFrameModel model=s->doc.model;CHECK(ss_pf_open(&lab,path));s=lab.plastic_frame;settle(s);CHECK(!memcmp(&model,&s->doc.model,sizeof(model)));CHECK(s->accepted.state.displacement[25]==0);CHECK(s->doc.surface_integration[7]);
 CHECK(unlink(path)==0);CHECK(rmdir(scratch)==0);ss_lab_destroy(&lab);printf("Yield-region controller PASS %u checks; live load/unload, rejected decode atomicity, Save Copy/virgin reopen\n",checks);
}
