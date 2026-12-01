#include "document.h"
#include "../document/document_internal.h"
#include <string.h>
#include <stdio.h>
bool ss_pf_failure_decode(const cJSON *root,SSPlasticFrameDocument *s,CoreStructuralDiagnostic *d){
 const cJSON *f=cJSON_GetObjectItemCaseSensitive(root,"failure");if(!f)return true;const char *keys[]={"member","load_factor","source","notes"},*strain_keys[]={"member","plastic_strain","source","notes"};bool strain=cJSON_GetObjectItemCaseSensitive(f,"plastic_strain")!=NULL;char member[48];const cJSON *source=cJSON_GetObjectItemCaseSensitive(f,"source"),*notes=cJSON_GetObjectItemCaseSensitive(f,"notes");
 bool ok=ss_json_object(f,strain?strain_keys:keys,4)&&ss_json_id(f,"member",member)&&(strain?(ss_json_number(f,"plastic_strain",&s->failure_plastic_strain)&&s->failure_plastic_strain>0&&s->failure_plastic_strain<=.01):(ss_json_number(f,"load_factor",&s->failure_factor)&&s->failure_factor>0&&s->failure_factor<=s->maximum))&&cJSON_IsString(source)&&source->valuestring[0]&&strlen(source->valuestring)<256&&cJSON_IsString(notes)&&notes->valuestring[0]&&strlen(notes->valuestring)<256&&!s->comparison&&!s->limits.initiation;size_t at=8;
 for(size_t e=0;ok&&e<s->model.members;e++)if(!strcmp(member,s->member_id[e]))at=e;
 if(!ok||at==8){d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"Member loss needs one existing member, factor in(0,maximum] or plastic strain(0,0.01], source and notes; no combined onset/comparison");return false;}
 s->failure=true;s->failure_member=at;snprintf(s->failure_source,256,"%s",source->valuestring);snprintf(s->failure_notes,256,"%s",notes->valuestring);return true;
}
CoreStructuralStatus ss_pf_failure_create(const SSPlasticFrameDocument *s,CoreStructuralRedundantFrame **out,CoreStructuralDiagnostic *d){CoreStructuralRedundantFrameModel m={0};m.frame=s->model;m.failed_member=s->failure_member;m.failure_factor=s->failure_factor;m.failure_plastic_strain=s->failure_plastic_strain;memcpy(m.load,s->load,sizeof(m.load));return core_structural_redundant_frame_create(&m,out,d);}
cJSON *ss_pf_failure_run(const SSPlasticFrameDocument *s,const cJSON *factors,CoreStructuralDiagnostic *d){
 CoreStructuralRedundantFrame *o=NULL;if(ss_pf_failure_create(s,&o,d)!=CORE_STRUCTURAL_OK)return NULL;cJSON *result=cJSON_CreateObject(),*frames=cJSON_AddArrayToObject(result,"frames");cJSON_AddStringToObject(result,"schema","structural_sim_plastic_frame_history_v1");cJSON_AddBoolToObject(result,"physical_time_advance",false);uint64_t step=0;
 for(int i=0;i<cJSON_GetArraySize(factors);i++){CoreStructuralPlasticFrameResult r;double factor=cJSON_GetArrayItem(factors,i)->valuedouble;CoreStructuralStatus status=core_structural_redundant_frame_step(o,step,factor,64,NULL,NULL,&r,d);if(status!=CORE_STRUCTURAL_OK){core_structural_redundant_frame_destroy(o);cJSON_Delete(result);return NULL;}step=r.state.step;cJSON_AddItemToArray(frames,ss_pf_result_json(s,&r,factor));}
 core_structural_redundant_frame_destroy(o);return result;
}
