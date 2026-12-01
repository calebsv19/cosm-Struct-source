#include "study_controller.h"
#include "study_presentation.h"
#include "../ui/controls.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static bool launch(SSStudyController *c,SSAsyncProcess *p,const char *workspace,const char *op,const char *subject,const char *hash){char *argv[]={"/usr/bin/env","python3","-B",c->helper,"--workspace",(char *)workspace,"--native",c->native,"--operation",(char *)op,"--subject",(char *)subject,"--sha256",(char *)hash,NULL};return ss_async_start(p,argv);}
void ss_study_controller_init(SSStudyController *c,const char *helper,const char *native){memset(c,0,sizeof(*c));snprintf(c->helper,sizeof(c->helper),"%s",helper);snprintf(c->native,sizeof(c->native),"%s",native);}
void ss_study_controller_open(SSStudyController *c,SSWorkbenchView *v,const char *workspace,const char *subject,const char *op){c->epoch++;c->validated_sha[0]=0;snprintf(c->workspace,sizeof(c->workspace),"%s",workspace);snprintf(c->subject,sizeof(c->subject),"%s",subject);snprintf(c->operation,sizeof(c->operation),"%s",op);c->study_path[0]=0;if(!strcmp(op,"validate"))snprintf(c->study_path,sizeof(c->study_path),"%s",subject);c->request[0]=0;if(!strcmp(op,"read"))snprintf(c->request,sizeof(c->request),"%s",subject);c->pending=true;if(c->reader.pid>0)ss_async_cancel(&c->reader,false);snprintf(v->job_status,sizeof(v->job_status),"Loading asynchronously; previous view retained");}
void ss_study_controller_history_opened(SSStudyController *c, SSWorkbenchView *v) {
    /* History was admitted synchronously. Reap any older reply without publishing it. */
    c->epoch++;
    c->pending = false;
    c->workspace[0] = c->subject[0] = c->operation[0] = 0;
    c->study_path[0] = c->request[0] = c->validated_sha[0] = c->accepted_workspace[0] = 0;
    ss_workbench_ui_cancel(v);
    ss_study_destroy(&v->study);
    v->show_cases = v->show_comparison = v->diagnostics = false;
    v->case_scroll = v->inspector_scroll = v->study_action = 0;
    v->physical.results = true;
    v->job_status[0] = v->notice[0] = 0;
}

void ss_study_controller_action(SSStudyController *c,SSWorkbenchView *v,SSInspection *s){int action=v->study_action;v->study_action=0;if(!action||c->closing)return;int count=cJSON_GetArraySize(ss_study_cases(&v->study));
 if(action==1||action==2){if(count){unsigned next=(v->study.selected+(action==1?1:(unsigned)count-1))%(unsigned)count;bool old=v->study.baseline_mode;v->study.baseline_mode=false;if(!ss_study_show_case(v,s,next))v->study.baseline_mode=old;}return;}
 if(action==3){if(count){bool old=v->study.baseline_mode;v->study.baseline_mode=!old;if(!ss_study_show_case(v,s,v->study.baseline_mode?0:v->study.selected))v->study.baseline_mode=old;}return;}
 if(action==4){v->study.shared=!v->study.shared;return;}if(action==5){if(ss_study_governing(s,&v->selection))v->inspector_scroll=0;return;}
 if(action>=100&&action<164){bool old=v->study.baseline_mode;v->study.baseline_mode=false;if(!ss_study_show_case(v,s,(unsigned)(action-100)))v->study.baseline_mode=old;return;}
 if(action==6){if(c->reader.pid>0||c->reader.out_fd>2)return;if(c->study_path[0]){snprintf(c->operation,sizeof(c->operation),"validate");snprintf(c->subject,sizeof(c->subject),"%s",c->study_path);c->validated_sha[0]=0;c->pending=true;snprintf(v->job_status,sizeof(v->job_status),"Validating study descriptors asynchronously");}else snprintf(v->notice,sizeof(v->notice),"Open a study request JSON before validating");return;}

 if(action==7){if(c->worker.pid>0||c->worker.out_fd>2||c->worker.err_fd>2||c->reader.pid>0||c->pending||!c->validated_sha[0]||!c->study_path[0]){snprintf(v->notice,sizeof(v->notice),"Run requires an unchanged validated study; duplicate run ignored");return;}snprintf(c->worker_workspace,sizeof(c->worker_workspace),"%s",c->workspace);snprintf(c->worker_request,sizeof(c->worker_request),"%s",c->request);c->worker_epoch=c->epoch;if(launch(c,&c->worker,c->workspace,"run",c->study_path,c->validated_sha))snprintf(v->job_status,sizeof(v->job_status),"Owned worker %s starting; cancel at case boundary",c->worker_request);else snprintf(v->job_status,sizeof(v->job_status),"Worker launch failed");return;}
 if(action==8){if(c->worker.pid>0){ss_async_cancel(&c->worker,true);snprintf(v->job_status,sizeof(v->job_status),"Cancel requested for owned %s; current case may finish",c->worker_request);}else snprintf(v->notice,sizeof(v->notice),"No GUI-owned active worker to cancel; unrelated jobs untouched");return;}
 if(action==9){if(c->request[0]){snprintf(c->operation,sizeof(c->operation),"read");snprintf(c->subject,sizeof(c->subject),"%s",c->request);c->pending=true;}else if(c->subject[0])c->pending=true;return;}
}
void ss_study_controller_poll(SSStudyController *c,SSWorkbenchView *v,SSInspection *s){ss_async_poll(&c->reader);ss_async_poll(&c->worker);
 if(c->worker.done){
  bool current=!c->closing&&c->epoch==c->worker_epoch&&!strcmp(c->workspace,c->worker_workspace);
  if(current){const char *bytes=ss_async_json(&c->worker);cJSON *result=cJSON_Parse(bytes);
   snprintf(v->job_status,sizeof(v->job_status),"Owned %s: %s (exit %d)",c->worker_request,result?ss_string(result,"status"):"worker exited / inspect artifacts",c->worker.exit_code);
   if(c->worker.exit_code==2||c->worker.overflow)snprintf(v->notice,sizeof(v->notice),"Worker refused/exited: %.95s; inspect same request before retry",c->worker.err?c->worker.err:"bounded output failure");
   if(c->worker.ready){snprintf(c->subject,sizeof(c->subject),"%s",c->worker_request);snprintf(c->request,sizeof(c->request),"%s",c->worker_request);snprintf(c->operation,sizeof(c->operation),"read");c->pending=true;}
   cJSON_Delete(result);
  }else c->discarded_completions++;
  ss_async_dispose(&c->worker);
 }
 if(c->reader.done){if(c->closing||c->reader_epoch!=c->epoch){c->discarded_completions++;}else if(c->reader.exit_code||c->reader.overflow){snprintf(v->job_status,sizeof(v->job_status),"Read/validation refused; prior view retained");snprintf(v->notice,sizeof(v->notice),"Read/validation refused: %.90s; prior view retained",c->reader.err?c->reader.err:"output exceeds bound");}else{const char *bytes=ss_async_json(&c->reader);size_t length=c->reader.out?c->reader.out_size-(size_t)(bytes-c->reader.out):0;cJSON *root=ss_inspection_parse(bytes,length);if(!strcmp(ss_string(root,"schema"),"structural_sim_gui_validation_v1")){snprintf(c->validated_sha,sizeof(c->validated_sha),"%s",ss_string(root,"study_sha256"));const cJSON *request=cJSON_GetObjectItemCaseSensitive(root,"request");snprintf(c->request,sizeof(c->request),"%s",ss_string(request,"request_id"));snprintf(v->job_status,sizeof(v->job_status),"Validated %s; Enter Run | X Cancel owned worker",c->request);c->accepted_completions++;}else if(!strcmp(ss_string(root,"schema"),"structural_sim_study_inspection_v1")){
  bool same_workspace = !strcmp(c->accepted_workspace, c->workspace);
  if (ss_study_publish(v, s, bytes, length, root, c->subject, same_workspace)) {
      c->accepted_completions++;
      snprintf(c->accepted_workspace, sizeof(c->accepted_workspace), "%s", c->workspace);
  }
 }else{bool changed=strcmp(ss_string(s->root,"model_sha256"),ss_string(root,"model_sha256"))!=0;if(ss_inspection_replace(s,bytes,length)){ss_history_destroy(&v->history);bool was_study=v->study.root!=NULL;ss_study_destroy(&v->study);v->show_cases=false;if(changed||was_study){v->show_comparison=false;v->diagnostics=false;v->inspector_scroll=0;}if(changed){ss_view_fit(&v->view,cJSON_GetObjectItemCaseSensitive(s->root,"model"));v->physical.results=ss_result(s)!=NULL;}unsigned n=ss_quantity_count(ss_string(s->root,"profile"));if(n)v->physical.quantity%=n;c->accepted_completions++;c->accepted_workspace[0]=0;
  v->notice[0]=0;snprintf(v->job_status,sizeof(v->job_status),"Model ready for inspection");
 }else snprintf(v->job_status,sizeof(v->job_status),"Invalid reader completion; prior view retained");}cJSON_Delete(root);}ss_async_dispose(&c->reader);}
 if(!c->closing&&c->worker.pid>0&&c->epoch==c->worker_epoch&&!strcmp(c->workspace,c->worker_workspace))snprintf(v->job_status,sizeof(v->job_status),"Owned %s: %s | X cancel at case boundary",c->worker_request,c->worker.cancel_pending?"cancellation pending":"running");
 if(c->pending&&!c->closing&&c->reader.pid==0&&c->reader.out_fd<=2&&c->reader.err_fd<=2){c->pending=false;c->reader_epoch=c->epoch;if(!launch(c,&c->reader,c->workspace,c->operation,c->subject,""))snprintf(v->notice,sizeof(v->notice),"Cannot start asynchronous reader");}
}
bool ss_study_controller_close(SSStudyController *c,SSWorkbenchView *v,SSInspection *s){c->closing=true;c->pending=false;ss_async_shutdown(&c->reader,false);ss_async_shutdown(&c->worker,true);ss_study_controller_poll(c,v,s);if(c->reader.pid>0||c->worker.pid>0||c->reader.out_fd>2||c->reader.err_fd>2||c->worker.out_fd>2||c->worker.err_fd>2){snprintf(v->job_status,sizeof(v->job_status),"Closing: stopping and reaping owned processes");return false;}return true;}
void ss_study_controller_destroy(SSStudyController *c){ss_async_dispose(&c->reader);ss_async_dispose(&c->worker);}
