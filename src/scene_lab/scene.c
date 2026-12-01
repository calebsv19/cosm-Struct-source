#include "../materials/beam_document.h"
#include "scene.h"
#include "../document/document_internal.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
static bool refuse(CoreStructuralDiagnostic *d,const char *message){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"%s",message);return false;}
static size_t node(const CoreStructuralModel *m,const char *id){for(size_t i=0;i<m->node_count;i++)if(!strcmp(id,m->nodes[i].id))return i;return m->node_count;}
bool ss_scene_decode(const cJSON *root,SSScene *out,CoreStructuralDiagnostic *d){
 const cJSON *vk=cJSON_GetObjectItemCaseSensitive(root,"schema");if(cJSON_IsString(vk)&&!strcmp(vk->valuestring,"structural_sim_vibration_experiment_v1"))return ss_vibration_decode(root,out,d);
 const cJSON *kind=cJSON_GetObjectItemCaseSensitive(root,"schema");if(cJSON_IsString(kind)&&!strcmp(kind->valuestring,"structural_sim_surface_experiment_v1"))return ss_surface_decode(root,out,d);
 const char *keys[]={"schema","title","model","path","controls","assessment"},*controls[]={"force_n","position","maximum_force_n"};
 const cJSON *schema=cJSON_GetObjectItemCaseSensitive(root,"schema"),*title=cJSON_GetObjectItemCaseSensitive(root,"title"),*path=cJSON_GetObjectItemCaseSensitive(root,"path"),*control=cJSON_GetObjectItemCaseSensitive(root,"controls");
 if(!ss_json_object(root,keys,cJSON_HasObjectItem(root,"assessment")?6:5)||!cJSON_IsString(schema)||strcmp(schema->valuestring,"structural_sim_experiment_v1")||!cJSON_IsString(title)||!title->valuestring[0]||strlen(title->valuestring)>=96||!cJSON_IsArray(path)||cJSON_GetArraySize(path)<1||(unsigned)cJSON_GetArraySize(path)>SS_SCENE_PATH||!ss_json_object(control,controls,3))return refuse(d,"Expected bounded structural_sim_experiment_v1 scene, model, path and controls");
 SSScene *s=calloc(1,sizeof(*s));if(!s)return refuse(d,"Scene allocation failed");bool ok=ss_document_model(cJSON_GetObjectItemCaseSensitive(root,"model"),&s->model,d);
 if(ok)ok=s->model.profile==CORE_STRUCTURAL_FRAME_2D&&s->model.load_count<=CORE_STRUCTURAL_LOAD_CAPACITY-2&&!s->model.panel_count;
 if(ok)ok=ss_json_number(control,"force_n",&s->force)&&ss_json_number(control,"position",&s->position)&&ss_json_number(control,"maximum_force_n",&s->maximum)&&s->maximum>0&&s->maximum<=1e6&&s->force>=0&&s->force<=s->maximum&&s->position>=0&&s->position<=1;
 if(ok)ok=core_structural_validate(&s->model,d)==CORE_STRUCTURAL_OK;
 /* Reserved generated IDs cannot collide with authored objects. */
 if(ok)for(size_t i=0;i<s->model.node_count;i++)if(!strncmp(s->model.nodes[i].id,"ss_move_",8))ok=false;
 if(ok)for(size_t i=0;i<s->model.member_count;i++)if(!strncmp(s->model.members[i].id,"ss_move_",8))ok=false;
 if(ok)for(size_t i=0;i<s->model.load_count;i++)if(!strncmp(s->model.loads[i].id,"ss_move_",8))ok=false;
 s->count=(size_t)cJSON_GetArraySize(path);
 for(size_t i=0;ok&&i<s->count;i++){
  const cJSON *id=cJSON_GetArrayItem(path,(int)i);size_t found=s->model.member_count;if(cJSON_IsString(id))for(size_t j=0;j<s->model.member_count;j++)if(!strcmp(id->valuestring,s->model.members[j].id))found=j;
  if(found==s->model.member_count){ok=false;break;}for(size_t j=0;j<i;j++)if(s->member[j]==found)ok=false;
  const CoreStructuralMember *m=&s->model.members[found];if(i&&strcmp(s->model.members[s->member[i-1]].node_b,m->node_a))ok=false;
  s->member[i]=found;size_t a=node(&s->model,m->node_a),b=node(&s->model,m->node_b);s->length[i]=hypot(s->model.nodes[b].x_m-s->model.nodes[a].x_m,s->model.nodes[b].y_m-s->model.nodes[a].y_m);s->total+=s->length[i];
 }
 if(ok)ok=isfinite(s->total)&&s->total>1e-6;
 if(ok)ok=ss_assessment_decode(root,s,d);
 if(ok){snprintf(s->title,sizeof(s->title),"%s",title->valuestring);*out=*s;}free(s);if(!ok)return refuse(d,"Invalid frame/path/controls; use unique connected forward members, bounded force, no reserved ss_move_ IDs");return true;
}
cJSON *ss_scene_read(const char *path,SSScene *out,CoreStructuralDiagnostic *d){
 cJSON *root=ss_experiment_read_json(path,d);if(root&&!ss_scene_decode(root,out,d)){cJSON_Delete(root);return NULL;}return root;
}

bool ss_scene_map(const SSScene *s,double force,double position,CoreStructuralModel *out,double *x,double *y,CoreStructuralDiagnostic *d){
 if(!isfinite(force)||force<0||force>s->maximum||!isfinite(position)||position<0||position>1)return refuse(d,"Force or path position outside scene bounds");
 CoreStructuralModel *m=malloc(sizeof(*m));if(!m)return refuse(d,"Model allocation failed");*m=s->model;double distance=position*s->total,offset=0;size_t p=0;for(;p+1<s->count&&distance>offset+s->length[p];p++)offset+=s->length[p];
 size_t index=s->member[p];CoreStructuralMember original=m->members[index];size_t a=node(m,original.node_a),b=node(m,original.node_b);double t=fmax(0,fmin(1,(distance-offset)/s->length[p]));
 if(t<=1e-8){t=0;}else if(t>=1-1e-8){t=1;}
 *x=m->nodes[a].x_m+t*(m->nodes[b].x_m-m->nodes[a].x_m);*y=m->nodes[a].y_m+t*(m->nodes[b].y_m-m->nodes[a].y_m);
 /* Conservative piecewise nodal force transfer. Fixed topology avoids tiny
  * split-element pivots; accuracy is explicitly mesh dependent. */
 for(unsigned end=0;end<2;end++){CoreStructuralLoad *load=&m->loads[m->load_count++];memset(load,0,sizeof(*load));snprintf(load->id,48,"ss_move_load%u",end);snprintf(load->target,48,"%s",end?m->nodes[b].id:m->nodes[a].id);load->kind=CORE_STRUCTURAL_NODAL;load->components[1]=-force*(end?t:1-t);}
 *out=*m;free(m);return true;
}
bool ss_scene_solve(const SSScene *s,double force,double position,SSSceneResult *out,CoreStructuralDiagnostic *d){
 if(s->surface)return ss_surface_solve(s,force,position,s->position_y,out,d);
 SSSceneResult *r=calloc(1,sizeof(*r));if(!r)return refuse(d,"Result allocation failed");bool ok=ss_scene_map(s,force,position,&r->model,&r->x,&r->y,d);CoreStructuralAnalysis *owner=NULL;
 if(ok)ok=core_structural_analysis_create(&r->model,&owner,d)==CORE_STRUCTURAL_OK;if(ok)ok=core_structural_analysis_solve_static(owner,d)==CORE_STRUCTURAL_OK;if(ok)ok=core_structural_analysis_read_result(owner,&r->result,d)==CORE_STRUCTURAL_OK;core_structural_analysis_destroy(owner);
 if(ok){r->force=force;r->position=position;r->max_displacement=r->result.max_nodal_translation_m;for(size_t i=0;i<r->result.member_count;i++){double v=fmax(r->result.members[i].max_tension_pa,r->result.members[i].max_compression_pa);if(v>r->max_stress){r->max_stress=v;snprintf(r->governing,48,"%s",r->result.members[i].id);}}ok=ss_assessment_frame(s,r,d);if(ok)*out=*r;}free(r);return ok;
}
