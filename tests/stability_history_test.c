#include "../src/plastic_frame/document.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"static history line%d: %s\n",__LINE__,#x);exit(1);}}while(0)
void ss_test_static_stability_history(void){
 CoreStructuralDiagnostic d={0};SSPlasticFrameDocument s;
 cJSON *root;
 /* Decode the same scene as ordinary JSON/MCP. Controller tests run at repo root. */
 root=ss_experiment_read_json(SS_GUI_SOURCE_ROOT "/examples/stability_imperfect_column.json",&d);
 CHECK(root&&ss_pf_decode(root,&s,&d));cJSON_Delete(root);
 CoreStructuralPlasticFrame *owner=NULL;
 CHECK(core_structural_plastic_frame_create(&s.model,&owner,&d)==CORE_STRUCTURAL_OK);
 CoreStructuralPlasticFrameTarget target={0};CoreStructuralPlasticFrameResult before,after,refused,sentinel;
 CHECK(core_structural_plastic_frame_read(owner,&before,&d)==CORE_STRUCTURAL_OK);
 for(size_t i=0;i<27;i++)target.load[i]=.5*s.load[i];
 memset(&refused,0x5a,sizeof(refused));sentinel=refused;
 CoreStructuralStatus status=core_structural_plastic_frame_step(owner,0,&target,1,NULL,NULL,&refused,&d);
 CHECK(status==CORE_STRUCTURAL_NONCONVERGENCE&&!memcmp(&refused,&sentinel,sizeof(refused)));
 CoreStructuralDiagnostic reason=d;cJSON *history=cJSON_CreateObject();cJSON_AddArrayToObject(history,"frames");
 CHECK(ss_pf_static_stop(&s,owner,history,.5,0,2,status,&reason));
 CHECK(!strcmp(cJSON_GetObjectItemCaseSensitive(history,"stop_classification")->valuestring,"nonconvergence"));
 CHECK(!cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(history,"stopped_at_stability_limit")));
 CHECK(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(history,"stopped_at_solver_limit")));
 CHECK(!strcmp(cJSON_GetObjectItemCaseSensitive(history,"stop_reason")->valuestring,reason.message));
 CHECK(cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(history,"final_frame"),"step")->valuedouble==0);
 CHECK(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(history,"frames"))==0);
 CHECK(core_structural_plastic_frame_read(owner,&after,&d)==CORE_STRUCTURAL_OK&&!memcmp(&before,&after,sizeof(before)));
 cJSON_Delete(history);
 for(unsigned i=0;i<2;i++){
  history=cJSON_CreateObject();CHECK(!ss_pf_static_stop(&s,owner,history,.5,0,2,i?CORE_STRUCTURAL_CANCELLED:CORE_STRUCTURAL_INVALID_ARGUMENT,&reason));CHECK(cJSON_GetArraySize(history)==0);cJSON_Delete(history);
 }
 s.model.corotational=false;history=cJSON_CreateObject();CHECK(!ss_pf_static_stop(&s,owner,history,.5,0,2,status,&reason));CHECK(cJSON_GetArraySize(history)==0);cJSON_Delete(history);
 core_structural_plastic_frame_destroy(owner);
 /* Preserve every serialized field at a committed plastic yield corner,
  * including its accepted algorithmic tangent rather than a held re-trial. */
 root=ss_experiment_read_json(SS_GUI_SOURCE_ROOT "/examples/large_rotation_frame.json",&d);
 CHECK(root&&ss_pf_decode(root,&s,&d));cJSON_Delete(root);
 for(size_t e=0;e<s.model.members;e++)for(size_t f=0;f<s.model.fibers;f++)s.model.member[e].material[f].yield_stress_pa=2.5e8;
 owner=NULL;CHECK(core_structural_plastic_frame_create(&s.model,&owner,&d)==CORE_STRUCTURAL_OK);
 memset(&before,0,sizeof(before));for(unsigned k=1;k<=20;k++){
  for(size_t i=0;i<27;i++)target.load[i]=.5*k/20*s.load[i];
  CHECK(core_structural_plastic_frame_step(owner,before.state.step,&target,64,NULL,NULL,&before,&d)==CORE_STRUCTURAL_OK);
 }
 CHECK(before.state.material[0].accumulated_plastic_strain>0);
 for(size_t i=0;i<27;i++)target.load[i]=.6*s.load[i];
 status=core_structural_plastic_frame_step(owner,before.state.step,&target,1,NULL,NULL,&refused,&d);
 CHECK(status==CORE_STRUCTURAL_NONCONVERGENCE);reason=d;history=cJSON_CreateObject();
 CHECK(ss_pf_static_stop(&s,owner,history,.6,.5,0,status,&reason));
 cJSON *expected=ss_pf_result_json(&s,&before,.5);
 CHECK(cJSON_Compare(expected,cJSON_GetObjectItemCaseSensitive(history,"final_frame"),true));
 cJSON_Delete(expected);cJSON_Delete(history);core_structural_plastic_frame_destroy(owner);
 printf("Static stability history PASS %u checks; nonconvergence retention, virgin state, cancellation/invalid/default exclusions\n",checks);
}
