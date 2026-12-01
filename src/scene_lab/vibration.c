#include "vibration.h"
#include "../document/document_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
static bool fail(CoreStructuralDiagnostic *d,const char *msg){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"%s",msg);return false;}
bool ss_vibration_decode(const cJSON *root,SSScene *out,CoreStructuralDiagnostic *d){
 const char *keys[]={"schema","title","model","path","controls","dynamics"},*dynamic[]={"dt_s","crossing_s","ringdown_s","alpha_m_per_s","beta_k_s"};const cJSON *config=cJSON_GetObjectItemCaseSensitive(root,"dynamics");if(!ss_json_object(root,keys,6)||!ss_json_object(config,dynamic,5))return fail(d,"Expected strict vibration scene and dynamics");
 cJSON *base=cJSON_Duplicate(root,true);if(!base)return fail(d,"Vibration allocation failed");cJSON_DeleteItemFromObjectCaseSensitive(base,"dynamics");cJSON_ReplaceItemInObjectCaseSensitive(base,"schema",cJSON_CreateString("structural_sim_experiment_v1"));SSScene *s=calloc(1,sizeof(*s));bool ok=s&&ss_scene_decode(base,s,d);cJSON_Delete(base);
 if(ok)ok=ss_json_number(config,"dt_s",&s->dt)&&ss_json_number(config,"crossing_s",&s->crossing)&&ss_json_number(config,"ringdown_s",&s->ringdown)&&ss_json_number(config,"alpha_m_per_s",&s->alpha_m)&&ss_json_number(config,"beta_k_s",&s->beta_k)&&s->dt>=.00025&&s->dt<=.01&&s->crossing>=.5&&s->crossing<=8&&s->ringdown>=.5&&s->ringdown<=8&&s->crossing+s->ringdown<=12&&ceil((s->crossing+s->ringdown)/s->dt)<=16384&&s->alpha_m>=0&&s->alpha_m<=20&&s->beta_k>=0&&s->beta_k<=.05;
 if(ok)ok=s->model.node_count<=64&&s->model.member_count<=64&&!s->model.connection_count&&!s->model.load_count&&s->model.gravity_m_s2[0]==0&&s->model.gravity_m_s2[1]==0&&s->model.gravity_m_s2[2]==0;
 if(ok)for(size_t i=0;i<s->model.member_count;i++)if(s->model.members[i].release_a||s->model.members[i].release_b)ok=false;
 if(ok){s->vibration=true;*out=*s;}free(s);return ok?true:fail(d,"Vibration needs fixed rigid-joint frame <=64 nodes/members, zero authored loads/gravity, dt .00025.. .01, crossing/ringdown .5..8 s, total <=12 s/16384 ticks and passive bounded damping");
}
double ss_vibration_crossing_max(const SSScene *s){return fmin(8,fmin(12-s->ringdown,16384*s->dt-s->ringdown));}
typedef struct Forcing {const SSScene *scene;const CoreStructuralDynamicView *view;} Forcing;
static CoreStructuralStatus force(const void *ptr,double time,double *full,size_t count,CoreStructuralDiagnostic *d){
 const Forcing *f=ptr;const SSScene *s=f->scene;if(time>s->crossing)return CORE_STRUCTURAL_OK;
 double distance=fmin(1,fmax(0,time/s->crossing))*s->total,offset=0;size_t p=0;for(;p+1<s->count&&distance>offset+s->length[p];p++)offset+=s->length[p];const CoreStructuralMember *m=&s->model.members[s->member[p]];double t=fmin(1,fmax(0,(distance-offset)/s->length[p]));
 for(size_t i=0;i<count;i++)if(f->view->order[i].kind==0&&f->view->order[i].component==1){if(!strcmp(f->view->order[i].id,m->node_a))full[i]-=s->force*(1-t);if(!strcmp(f->view->order[i].id,m->node_b))full[i]-=s->force*t;}(void)d;return CORE_STRUCTURAL_OK;
}
static bool sample(const SSScene *s,CoreStructuralTransient *owner,SSVibrationFrame *r,CoreStructuralDiagnostic *d){
 const CoreStructuralTransientState *state=core_structural_transient_state(owner);const CoreStructuralDynamicView *view=core_structural_transient_operators(owner);CoreStructuralTransientForces forces;CoreStructuralTransientFields *fields=calloc(1,sizeof(*fields));if(!fields)return fail(d,"Field allocation failed");bool ok=core_structural_transient_forces(owner,&forces,d)==CORE_STRUCTURAL_OK&&core_structural_transient_fields(owner,fields,d)==CORE_STRUCTURAL_OK;
 if(ok){r->tick=state->tick;r->time=state->physical.time;r->position=fmin(1,r->time/s->crossing);r->force=r->time>s->crossing?0:s->force;r->strain=state->physical.strain_energy_j;r->kinetic=state->physical.kinetic_energy_j;r->work=state->external_work_j;r->dissipated=state->dissipated_work_j;r->balance=state->energy_balance_j;r->residual=state->physical.relative_residual;
  double distance=r->position*s->total,offset=0;size_t p=0;for(;p+1<s->count&&distance>offset+s->length[p];p++)offset+=s->length[p];const CoreStructuralMember *path=&s->model.members[s->member[p]];double t=(distance-offset)/s->length[p];
  for(size_t n=0;n<s->model.node_count;n++){const CoreStructuralNode *node=&s->model.nodes[n];if(!strcmp(node->id,path->node_a)){r->x+=(1-t)*node->x_m;r->y+=(1-t)*node->y_m;}if(!strcmp(node->id,path->node_b)){r->x+=t*node->x_m;r->y+=t*node->y_m;}for(size_t i=0;i<forces.count;i++)if(view->order[i].kind==0&&!strcmp(view->order[i].id,node->id)&&view->order[i].component<3){unsigned c=view->order[i].component;r->u[n][c]=forces.u[i];r->v[n][c]=forces.v[i];r->a[n][c]=forces.a[i];if(c==1){r->reaction_y+=forces.constraint[i];r->inertia_y+=forces.inertial[i];r->damping_y+=forces.damping[i];}}r->max_displacement=fmax(r->max_displacement,hypot(r->u[n][0],r->u[n][1]));}
  for(size_t m=0;m<s->model.member_count;m++){size_t j=0;while(j<fields->count&&strcmp(fields->id[j],s->model.members[m].id))j++;if(j==fields->count){ok=false;break;}memcpy(r->local[m],fields->frame_local_u[j],6*sizeof(double));memcpy(r->end[m],fields->frame_end_force[j],6*sizeof(double));const CoreStructuralSection *sec=NULL;for(size_t k=0;k<s->model.section_count;k++)if(!strcmp(s->model.sections[k].id,s->model.members[m].section))sec=&s->model.sections[k];double area=sec->width_m*sec->height_m,I=area*sec->height_m*sec->height_m/12;for(unsigned end=0;end<2;end++)r->stress[m]=fmax(r->stress[m],fabs(r->end[m][end*3])/area+fabs(r->end[m][end*3+2])*sec->height_m/(2*I));r->max_stress=fmax(r->max_stress,r->stress[m]);}
 }free(fields);return ok;
}
bool ss_vibration_run(const SSScene *s,SSVibrationRun **out,SSVibrationCancel cancel,void *context,CoreStructuralDiagnostic *d){
 if(!s->vibration)return fail(d,"Expected vibration scene");SSVibrationRun *r=calloc(1,sizeof(*r));if(!r)return fail(d,"Vibration run allocation failed");
 CoreStructuralTransient *owner=NULL;CoreStructuralDynamicSystem *system=NULL;bool ok=core_structural_dynamic_build(&s->model,NULL,&system,d)==CORE_STRUCTURAL_OK;Forcing forcing={s,core_structural_dynamic_view(system)};uint64_t ticks=(uint64_t)ceil((s->crossing+s->ringdown)/s->dt);size_t stride=(size_t)((ticks+SS_VIBRATION_SAMPLES-2)/(SS_VIBRATION_SAMPLES-1));CoreStructuralTransientSettings settings={s->dt,s->alpha_m,s->beta_k,ticks};
 if(ok)ok=core_structural_transient_create_forced(&s->model,NULL,&settings,CORE_STRUCTURAL_INITIAL_ZERO,0,1,NULL,NULL,0,force,&forcing,&owner,d)==CORE_STRUCTURAL_OK;
 for(uint64_t tick=0;ok&&tick<=ticks;tick++){
  if(cancel&&cancel(context)){d->status=CORE_STRUCTURAL_CANCELLED;snprintf(d->message,sizeof(d->message),"Superseded vibration run");ok=false;break;}
  if(tick)ok=core_structural_transient_step(owner,tick-1,1,d)==CORE_STRUCTURAL_OK;
  if(ok&&(tick%stride==0||tick==ticks)){if(r->count>=SS_VIBRATION_SAMPLES){ok=fail(d,"Sample capacity exceeded");break;}ok=sample(s,owner,&r->frames[r->count++],d);}
 }
 core_structural_transient_destroy(owner);core_structural_dynamic_destroy(system);if(ok){free(*out);*out=r;}else free(r);return ok;
}
