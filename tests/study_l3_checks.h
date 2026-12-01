/* Terminal statuses belong to the same selection lifetime as result data. */
static void study_l3_checks(SSStudyController *c,SSWorkbenchView *v,SSInspection *s){
 for(int fail=0;fail<2;fail++){
  strcpy(v->job_status,"current selection");strcpy(v->notice,"current notice");unsigned discarded=c->discarded_completions;
  c->worker=(SSAsyncProcess){.active=true,.done=true,.ready=true,.out_fd=-1,.err_fd=-1,.exit_code=fail?2:0};
  c->worker.out=strdup("{\"status\":\"old completion\"}");c->worker.err=strdup("old failure");c->worker_epoch=c->epoch-1;strcpy(c->worker_workspace,c->workspace);
  ss_study_controller_poll(c,v,s);CHECK(!strcmp(v->job_status,"current selection"));CHECK(!strcmp(v->notice,"current notice"));CHECK(c->discarded_completions==discarded+1);CHECK(!c->pending&&!c->worker.out);
 }
 unsigned generation=s->generation;char old_sha[65];strcpy(old_sha,c->validated_sha);c->closing=true;
 c->reader=(SSAsyncProcess){.active=true,.done=true,.out_fd=-1,.err_fd=-1};c->reader.out=strdup("{\"schema\":\"structural_sim_gui_validation_v1\",\"study_sha256\":\"closed\",\"request\":{\"request_id\":\"closed\"}}");c->reader.out_size=strlen(c->reader.out);c->reader_epoch=c->epoch;
 ss_study_controller_poll(c,v,s);CHECK(s->generation==generation&&!strcmp(old_sha,c->validated_sha));CHECK(!c->reader.out);c->closing=false;
}
