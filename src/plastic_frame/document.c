#include "document.h"
#include "../document/document_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
static int find(char ids[][48],size_t n,const char *id){for(size_t i=0;i<n;i++)if(!strcmp(ids[i],id))return (int)i;return -1;}
bool ss_pf_decode(const cJSON *root,SSPlasticFrameDocument *out,CoreStructuralDiagnostic *d){
 const cJSON *kind=cJSON_GetObjectItemCaseSensitive(root,"schema");if(cJSON_IsString(kind)&&!strcmp(kind->valuestring,"structural_sim_material_beam_experiment_v1"))return ss_comparison_beam_decode(root,out,d);
 const char *keys[12]={"schema","title","nodes","members","material_profiles","material_assignments","loads","controls"};size_t key_count=8;for(unsigned i=0;i<4;i++){const char *optional[]={"failure","dynamics","joint_comparison","geometry"};if(cJSON_GetObjectItemCaseSensitive(root,optional[i]))keys[key_count++]=optional[i];}const cJSON *schema=cJSON_GetObjectItemCaseSensitive(root,"schema"),*title=cJSON_GetObjectItemCaseSensitive(root,"title"),*nodes=cJSON_GetObjectItemCaseSensitive(root,"nodes"),*members=cJSON_GetObjectItemCaseSensitive(root,"members"),*profiles=cJSON_GetObjectItemCaseSensitive(root,"material_profiles"),*assignments=cJSON_GetObjectItemCaseSensitive(root,"material_assignments"),*loads=cJSON_GetObjectItemCaseSensitive(root,"loads"),*controls=cJSON_GetObjectItemCaseSensitive(root,"controls");
 SSPlasticFrameDocument *s=calloc(1,sizeof(*s));if(!s){d->status=CORE_STRUCTURAL_ALLOCATION_FAILED;return false;}bool ok=ss_json_object(root,keys,key_count)&&cJSON_IsString(schema)&&!strcmp(schema->valuestring,"structural_sim_plastic_frame_experiment_v1")&&cJSON_IsString(title)&&title->valuestring[0]&&strlen(title->valuestring)<80;
 size_t n=(size_t)cJSON_GetArraySize(nodes),m=(size_t)cJSON_GetArraySize(members),np=(size_t)cJSON_GetArraySize(profiles),nl=(size_t)cJSON_GetArraySize(loads);ok=ok&&cJSON_IsArray(nodes)&&n>=2&&n<=9&&cJSON_IsArray(members)&&m>=1&&m<=8&&cJSON_IsArray(profiles)&&np>=1&&np<=8&&cJSON_IsArray(assignments)&&(size_t)cJSON_GetArraySize(assignments)==m&&cJSON_IsArray(loads)&&nl>=1&&nl<=9;
 s->model.nodes=n;s->model.members=m;s->model.fibers=16;SSMaterialProfile library[8]={0};
 for(size_t i=0;ok&&i<np;i++){ok=ss_material_profile_decode(cJSON_GetArrayItem(profiles,(int)i),&library[i])&&library[i].steel;for(size_t j=0;j<i;j++)if(!strcmp(library[i].id,library[j].id))ok=false;}
 for(size_t i=0;ok&&i<n;i++){
  const char *fields[]={"id","x_m","y_m","fixed"};const cJSON *v=cJSON_GetArrayItem(nodes,(int)i),*fixed=cJSON_GetObjectItemCaseSensitive(v,"fixed");ok=ss_json_object(v,fields,4)&&ss_json_id(v,"id",s->node_id[i])&&ss_json_number(v,"x_m",&s->model.x_m[i])&&ss_json_number(v,"y_m",&s->model.y_m[i])&&fabs(s->model.x_m[i])<=1e4&&fabs(s->model.y_m[i])<=1e4&&cJSON_IsArray(fixed)&&cJSON_GetArraySize(fixed)==3;
  for(size_t j=0;j<i;j++)if(!strcmp(s->node_id[j],s->node_id[i]))ok=false;
  for(unsigned j=0;ok&&j<3;j++){const cJSON *f=cJSON_GetArrayItem(fixed,(int)j);ok=cJSON_IsBool(f);s->model.fixed[3*i+j]=cJSON_IsTrue(f);}
 }
 for(size_t i=0;ok&&i<m;i++){
  const char *fields[]={"id","node_a","node_b","width_m","height_m","section_integration"};const cJSON *v=cJSON_GetArrayItem(members,(int)i);char a[48],b[48];double width=0,height=0;ok=ss_json_object(v,fields,cJSON_GetObjectItemCaseSensitive(v,"section_integration")?6:5)&&ss_json_id(v,"id",s->member_id[i])&&ss_json_id(v,"node_a",a)&&ss_json_id(v,"node_b",b)&&ss_json_number(v,"width_m",&width)&&ss_json_number(v,"height_m",&height)&&width>0&&width<=100&&height>0&&height<=100;
  for(size_t j=0;j<i;j++)if(!strcmp(s->member_id[j],s->member_id[i]))ok=false;
  if(!ok)break;int ia=find(s->node_id,n,a),ib=find(s->node_id,n,b);if(ia<0||ib<0||ia==ib){ok=false;break;}s->model.member[i].node_a=(size_t)ia;s->model.member[i].node_b=(size_t)ib;
  ok=ss_pf_section_decode(v,s,i,width,height);
 }
 bool selected[8]={0};for(size_t i=0;ok&&i<m;i++){
  const char *fields[]={"target","profile"};const cJSON *v=cJSON_GetArrayItem(assignments,(int)i);char target[48],id[48];ok=ss_json_object(v,fields,2)&&ss_json_id(v,"target",target)&&ss_json_id(v,"profile",id);if(!ok)break;int member=find(s->member_id,m,target),profile=-1;for(size_t p=0;p<np;p++)if(!strcmp(library[p].id,id))profile=(int)p;
  if(member<0||profile<0||selected[member]){ok=false;break;}selected[member]=true;s->profile[member]=library[profile];snprintf(s->profile[member].target,48,"%s",target);for(unsigned f=0;f<16;f++)s->model.member[member].material[f]=library[profile].uniaxial;
 }
 bool loaded[9]={0};for(size_t i=0;ok&&i<nl;i++){
  const char *fields[]={"node","fx_n","fy_n","mz_nm"};const cJSON *v=cJSON_GetArrayItem(loads,(int)i);char node[48];double values[3];ok=ss_json_object(v,fields,4)&&ss_json_id(v,"node",node);for(unsigned j=0;ok&&j<3;j++)ok=ss_json_number(v,fields[j+1],&values[j])&&fabs(values[j])<=1e9;if(!ok)break;int k=find(s->node_id,n,node);if(k<0||loaded[k]){ok=false;break;}loaded[k]=true;for(unsigned j=0;j<3;j++)s->load[3*(size_t)k+j]=values[j];
 }
 ok=ok&&ss_pf_load_bounds_decode(controls,s);
 if(ok)ok=ss_pf_geometry_decode(root,s,d);
 if(ok)ok=ss_pf_failure_decode(root,s,d);
 if(ok)ok=ss_pf_joint_decode(root,s,d);
 if(ok)ok=ss_pf_motion_decode(root,s,d);
 if(ok&&s->model.corotational&&(s->failure||s->joint_compare||s->comparison))ok=false;
 for(size_t i=0;ok&&i<m;i++)if(s->surface_integration[i]&&(s->model.corotational||s->failure||s->motion||s->joint_compare||s->progressive||s->joint_failure||s->comparison||s->model.joints))ok=false;
 if(ok)ok=ss_pf_signed_bounds_compatible(s);
 CoreStructuralPlasticFrame *owner=NULL;if(ok)ok=core_structural_plastic_frame_create(&s->model,&owner,d)==CORE_STRUCTURAL_OK;core_structural_plastic_frame_destroy(owner);
 if(ok){snprintf(s->title,80,"%s",title->valuestring);*out=*s;}else{d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"Plastic frame requires closed bounded nodes/members/loads, one compatible material assignment per member and connected geometry");}free(s);return ok;
}
cJSON *ss_pf_run(const SSPlasticFrameDocument *s,const cJSON *factors,CoreStructuralDiagnostic *d){
 int n=cJSON_GetArraySize(factors);if(!cJSON_IsArray(factors)||n<1||n>64){d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;return NULL;}
 double previous=0;for(int i=0;i<n;i++){const cJSON *f=cJSON_GetArrayItem(factors,i);if(!cJSON_IsNumber(f)||!isfinite(f->valuedouble)||f->valuedouble<s->minimum||f->valuedouble>s->maximum||(s->limits.initiation&&f->valuedouble<previous)){d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;snprintf(d->message,sizeof(d->message),"Factors outside bounds or nonmonotonic onset history");return NULL;}previous=f->valuedouble;}
 if(s->progressive)return ss_pf_progressive_run(s,factors,d);
 if(s->joint_failure)return ss_pf_jfailure_run(s,factors,d);
 if(s->joint_compare)return ss_pf_joint_run(s,factors,d);
 if(s->motion)return ss_pf_motion_run(s,factors,d);
 if(s->failure)return ss_pf_failure_run(s,factors,d);
 CoreStructuralPlasticFrame *owner=NULL;if(core_structural_plastic_frame_create(&s->model,&owner,d)!=CORE_STRUCTURAL_OK)return NULL;cJSON *result=cJSON_CreateObject(),*frames=cJSON_AddArrayToObject(result,"frames");cJSON_AddStringToObject(result,"schema","structural_sim_plastic_frame_history_v1");cJSON_AddBoolToObject(result,"physical_time_advance",false);uint64_t step=0;
 for(int i=0;i<n;i++){
  double factor=cJSON_GetArrayItem(factors,i)->valuedouble;CoreStructuralPlasticFrameTarget target={0};for(size_t j=0;j<3*s->model.nodes;j++)target.load[j]=factor*s->load[j];CoreStructuralPlasticFrameResult accepted;
  CoreStructuralDamageOnset event={0};CoreStructuralStatus status=s->limits.initiation?core_structural_plastic_frame_step_onset(owner,step,&target,s->limits.initiation,64,NULL,NULL,&accepted,&event,d):core_structural_plastic_frame_step(owner,step,&target,64,NULL,NULL,&accepted,d);
  if(status!=CORE_STRUCTURAL_OK){if(ss_pf_static_stop(s,owner,result,factor,i?cJSON_GetArrayItem(factors,i-1)->valuedouble:0,n-i-1,status,d))break;cJSON_Delete(result);core_structural_plastic_frame_destroy(owner);return NULL;}double old_factor=i?cJSON_GetArrayItem(factors,i-1)->valuedouble:0;double actual=event.reached?old_factor+(factor-old_factor)*event.event_fraction:factor;step=accepted.state.step;cJSON *frame=ss_pf_result_json(s,&accepted,actual);cJSON_AddItemToArray(frames,frame);if(s->limits.initiation){cJSON_AddItemToObject(frame,"onset_event",ss_material_onset_json(&event));cJSON_AddNumberToObject(frame,"requested_load_factor",factor);cJSON_AddNumberToObject(frame,"safe_load_factor",old_factor+(factor-old_factor)*event.safe_fraction);cJSON_AddNumberToObject(frame,"accepted_force_n",-s->load[3*(s->model.nodes-1)+1]*actual);}if(event.reached){cJSON_AddBoolToObject(result,"stopped_at_damage_initiation",true);cJSON_AddNumberToObject(result,"unexecuted_commands",n-i-1);break;}
 }
 core_structural_plastic_frame_destroy(owner);return result;
}
