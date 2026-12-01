/* File/profile lifecycle only. Opening a setup intentionally starts a virgin owner. */
#include "lab.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
bool ss_lab_material_open(SSLab *lab,const char *path){
 if(!path||strlen(path)>=sizeof(lab->material_path)||lab->requested.epoch==UINT64_MAX)return false;
 char selected[4096];snprintf(selected,sizeof(selected),"%s",path);path=selected;
 CoreStructuralDiagnostic d={0};SSMaterialBeam beam;cJSON *root=ss_experiment_read_json(path,&d);bool ok=root&&ss_material_beam_decode(root,&beam,&d);cJSON *commands=cJSON_CreateArray(),*preview=NULL;
 if(ok){cJSON_AddItemToArray(commands,cJSON_Duplicate(cJSON_GetObjectItemCaseSensitive(root,"controls"),true));preview=ss_material_beam_run(&beam,commands,&d);ok=preview!=NULL;}cJSON_Delete(commands);cJSON_Delete(preview);
 SSBeamHistory *history=ok?calloc(1,sizeof(*history)):NULL;if(ok&&!history)ok=false;
 SSLabParameters p={0};uint64_t revision=0;if(ok){p=(SSLabParameters){.support=beam.support,.load_n=beam.force,.position=.5,.temperature_c=beam.temperature,.gradient_k=beam.gradient,.plastic=true,.epoch=lab->requested.epoch+1,.material_profile=beam.profile};revision=ss_lab_worker_request(&lab->worker,p);ok=revision!=0;}
 if(!ok){snprintf(lab->error,sizeof(lab->error),"Material setup refused: %.160s",d.message);cJSON_Delete(root);free(history);return false;}
 free(lab->view.history);lab->view.history=history;lab->view.frame=lab->view.fiber=lab->view.section=0;lab->view.zoom=1;lab->view.pan_x=lab->view.pan_y=0;lab->view.deformed=true;lab->view.magnification=10;
 cJSON_Delete(lab->material_document);lab->material_document=root;snprintf(lab->material_path,sizeof(lab->material_path),"%s",path);snprintf(lab->material_title,80,"%s",beam.title);
 lab->plastic_frame_mode=false;lab->requested=p;lab->requested_revision=lab->minimum_revision=revision;lab->accepted_revision=0;lab->requests++;lab->browser=lab->history_mode=lab->scene_mode=lab->ramping=false;lab->slider=lab->plastic_ramp=0;lab->selected_preset=beam.support==2?7:6;lab->refused=0;lab->peak_load=0;lab->error[0]=lab->refusal[0]=0;return true;
}
bool ss_lab_material_save(SSLab *lab,const char *path){
 if(!lab->material_document||lab->browser||lab->scene_mode||lab->history_mode||!lab->accepted_revision||lab->requested_revision!=lab->accepted_revision||lab->error[0])return false;
 cJSON *root=cJSON_Duplicate(lab->material_document,true),*controls=cJSON_GetObjectItemCaseSensitive(root,"controls");cJSON_SetNumberValue(cJSON_GetObjectItemCaseSensitive(controls,"force_n"),lab->accepted.load_n);cJSON_SetNumberValue(cJSON_GetObjectItemCaseSensitive(controls,"temperature_c"),lab->accepted.temperature_c);cJSON_SetNumberValue(cJSON_GetObjectItemCaseSensitive(controls,"gradient_k"),lab->accepted.gradient_k);char *bytes=cJSON_PrintUnformatted(root);FILE *f=bytes?fopen(path,"wx"):NULL;bool ok=false;if(f){ok=fputs(bytes,f)>=0;if(fclose(f))ok=false;}free(bytes);cJSON_Delete(root);return ok;
}
