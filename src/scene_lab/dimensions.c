#include "lab.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
bool ss_scene_lab_thickness(SSSceneLab *s,double thickness){
 if(!s||!s->document||!s->requested_scene.surface||!isfinite(thickness)||thickness<.006||thickness>.03)return false;
 SSScene *candidate=malloc(sizeof(*candidate));if(!candidate)return false;*candidate=s->requested_scene;candidate->model.panels[0].thickness_m=thickness;CoreStructuralDiagnostic d={0};if(core_structural_validate(&candidate->model,&d)!=CORE_STRUCTURAL_OK){free(candidate);return false;}
 pthread_mutex_lock(&s->mutex);s->requested_scene=*candidate;s->job_scene=*candidate;s->job_revision=++s->requested_revision;s->pending=true;pthread_cond_signal(&s->changed);pthread_mutex_unlock(&s->mutex);free(candidate);s->sweeping=s->collecting=s->sweep_complete=false;s->sweep_samples=0;s->has_peak_serviceability=false;s->peak_stress=s->peak_displacement=0;return true;
}
