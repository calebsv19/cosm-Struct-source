#include "lab.h"
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
typedef struct Cancel {SSSceneLab *s;uint64_t revision;} Cancel;
static bool cancelled(void *p){Cancel *c=p;pthread_mutex_lock(&c->s->mutex);bool stop=c->s->stopping||c->revision!=c->s->requested_revision;pthread_mutex_unlock(&c->s->mutex);return stop;}
static void *run(void *context){
 SSSceneLab *s=context;SSScene *job=s->worker_scene;SSSceneResult *result=s->worker_result;
 pthread_mutex_lock(&s->mutex);while(!s->stopping){while(!s->pending&&!s->stopping)pthread_cond_wait(&s->changed,&s->mutex);if(s->stopping)break;
 *job=s->job_scene;uint64_t revision=s->job_revision;double force=job->force,position=job->position;s->pending=false;pthread_mutex_unlock(&s->mutex);CoreStructuralDiagnostic d={0};SSVibrationRun *vibration=NULL;Cancel cancel={s,revision};bool ok=job->vibration?ss_vibration_run(job,&vibration,cancelled,&cancel,&d):ss_scene_solve(job,force,position,result,&d);if(ok&&vibration)ss_vibration_present(job,&vibration->frames[0],result);pthread_mutex_lock(&s->mutex);
 if(!s->stopping){free(s->completed_vibration);s->completed_vibration=vibration;vibration=NULL;s->completed_ok=ok;s->completed_revision=revision;s->completed_scene=*job;if(ok)s->completed=*result;snprintf(s->completed_error,sizeof(s->completed_error),"%s",d.message);s->ready=true;}free(vibration);
 }pthread_mutex_unlock(&s->mutex);return NULL;
}
static void free_owner(SSSceneLab *s){free(s->worker_scene);free(s->worker_result);free(s);}
SSSceneLab *ss_scene_lab_create(void){
 SSSceneLab *s=calloc(1,sizeof(*s));if(!s)return NULL;
 /* Admission owns all worker scratch before a live owner can escape. */
 s->worker_scene=malloc(sizeof(*s->worker_scene));s->worker_result=malloc(sizeof(*s->worker_result));
 if(!s->worker_scene||!s->worker_result){free_owner(s);return NULL;}
 s->magnification=1000;
 if(pthread_mutex_init(&s->mutex,NULL)){free_owner(s);return NULL;}
 if(pthread_cond_init(&s->changed,NULL)){pthread_mutex_destroy(&s->mutex);free_owner(s);return NULL;}
 if(pthread_create(&s->thread,NULL,run,s)){pthread_cond_destroy(&s->changed);pthread_mutex_destroy(&s->mutex);free_owner(s);return NULL;}
 s->started=true;return s;
}
void ss_scene_lab_destroy(SSSceneLab *s){if(!s)return;pthread_mutex_lock(&s->mutex);s->stopping=true;pthread_cond_signal(&s->changed);pthread_mutex_unlock(&s->mutex);pthread_join(s->thread,NULL);pthread_cond_destroy(&s->changed);pthread_mutex_destroy(&s->mutex);cJSON_Delete(s->document);free(s->completed_vibration);free(s->vibration_run);free_owner(s);}
bool ss_scene_lab_set(SSSceneLab *s,double force,double position){return ss_scene_lab_set_xy(s,force,position,s?s->position_y:0);}
bool ss_scene_lab_set_xy(SSSceneLab *s,double force,double position,double y){
 if(!s||!s->document||!isfinite(force)||force<0||force>s->requested_scene.maximum||!isfinite(position)||position<0||position>1||!isfinite(y)||y<0||y>1)return false;
 pthread_mutex_lock(&s->mutex);s->requested_scene.force=force;s->requested_scene.position=position;s->requested_scene.position_y=y;s->job_scene=s->requested_scene;s->job_revision=++s->requested_revision;s->pending=true;pthread_cond_signal(&s->changed);pthread_mutex_unlock(&s->mutex);s->force=force;s->position=position;s->position_y=y;return true;
}
void ss_scene_lab_poll(SSSceneLab *s){if(!s)return;pthread_mutex_lock(&s->mutex);if(s->ready){
 if(s->completed_revision>s->accepted_revision&&s->completed_revision<=s->requested_revision){
  /* Loaded files form a presentation epoch: prior-file results cannot publish. */
  if(s->completed_ok&&s->completed_revision>=s->minimum_revision){s->accepted=s->completed;s->accepted_scene=s->completed_scene;s->accepted_revision=s->completed_revision;s->has_result=true;free(s->vibration_run);s->vibration_run=s->completed_vibration;s->completed_vibration=NULL;if(s->vibration_run){s->playback_time=s->requested_scene.position*s->vibration_run->frames[s->vibration_run->count-1].time;s->playing=false;ss_vibration_display(s);}s->published++;s->error[0]=0;
   if(s->collecting&&s->completed_revision>=s->sweep_minimum){s->sweep_samples++;if(s->accepted.assessment.available&&(!s->has_peak_serviceability||s->accepted.assessment.maximum>s->peak_serviceability)){s->has_peak_serviceability=true;s->peak_serviceability=s->accepted.assessment.maximum;s->peak_serviceability_position=s->accepted.position;s->peak_serviceability_y=s->accepted.position_y;s->peak_serviceability_force=s->accepted.force;}if(s->accepted.max_stress>s->peak_stress){s->peak_stress=s->accepted.max_stress;s->peak_position=s->accepted.position;}s->peak_displacement=fmax(s->peak_displacement,s->accepted.max_displacement);if(s->accepted.position==1&&!s->sweeping&&s->accepted_revision==s->requested_revision){s->collecting=false;s->sweep_complete=true;}}}
  else if(!s->completed_ok&&s->completed_revision==s->requested_revision)snprintf(s->error,sizeof(s->error),"%s",s->completed_error);
 }s->ready=false;
 }pthread_mutex_unlock(&s->mutex);}
