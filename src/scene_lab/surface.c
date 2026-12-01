#include "scene.h"
#include "../document/document_internal.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
static bool refuse(CoreStructuralDiagnostic *d,const char *message){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"%s",message);return false;}
static const CoreStructuralNode *node(const CoreStructuralModel *m,const char *id){for(size_t i=0;i<m->node_count;i++)if(!strcmp(m->nodes[i].id,id))return &m->nodes[i];return NULL;}
bool ss_surface_decode(const cJSON *root,SSScene *out,CoreStructuralDiagnostic *d){
 const char *keys[]={"schema","title","model","surface","controls","assessment","material_profiles","material_assignments"},*surface_keys[]={"panel_id","patch_size_m"},*controls[]={"force_n","x","y","maximum_force_n"};
 const cJSON *title=cJSON_GetObjectItemCaseSensitive(root,"title"),*surface=cJSON_GetObjectItemCaseSensitive(root,"surface"),*control=cJSON_GetObjectItemCaseSensitive(root,"controls");char panel[48];double size[2];
 if(!ss_json_optional_object(root,keys,5,8)||!cJSON_IsString(title)||!title->valuestring[0]||strlen(title->valuestring)>=96||!ss_json_object(surface,surface_keys,2)||!ss_json_id(surface,"panel_id",panel)||!ss_json_vector(surface,"patch_size_m",size,2)||!ss_json_object(control,controls,4))return refuse(d,"Expected strict surface experiment, panel, finite footprint and X/Y controls");
 SSScene *s=calloc(1,sizeof(*s));if(!s)return refuse(d,"Surface allocation failed");cJSON *model=cJSON_Duplicate(cJSON_GetObjectItemCaseSensitive(root,"model"),true);bool ok=model!=NULL;
 if(ok&&(cJSON_HasObjectItem(root,"material_profiles")||cJSON_HasObjectItem(root,"material_assignments"))){
  const cJSON *raw=cJSON_GetObjectItemCaseSensitive(model,"materials"),*panels=cJSON_GetObjectItemCaseSensitive(model,"panels");
  ok=cJSON_IsArray(raw)&&cJSON_GetArraySize(raw)==0&&cJSON_IsArray(panels)&&cJSON_GetArraySize(panels)==1&&ss_material_assignment(root,panel,false,&s->material_profile,d);
  cJSON *part=cJSON_GetArrayItem(panels,0);const cJSON *id=cJSON_GetObjectItemCaseSensitive(part,"id"),*mat=cJSON_GetObjectItemCaseSensitive(part,"material");
  ok=ok&&cJSON_IsString(id)&&!strcmp(id->valuestring,panel)&&cJSON_IsString(mat)&&!strcmp(mat->valuestring,s->material_profile.id);
  if(ok)cJSON_AddItemToArray(cJSON_GetObjectItemCaseSensitive(model,"materials"),ss_material_panel_json(&s->material_profile));
 }
 if(ok)ok=ss_document_model(model,&s->model,d);cJSON_Delete(model);
 if(ok)ok=s->model.profile==CORE_STRUCTURAL_PLATE_2D&&s->model.panel_count==1&&s->model.member_count==0&&s->model.load_count<CORE_STRUCTURAL_LOAD_CAPACITY&&!strcmp(s->model.panels[0].id,panel);
 if(ok)ok=ss_json_number(control,"force_n",&s->force)&&ss_json_number(control,"x",&s->position)&&ss_json_number(control,"y",&s->position_y)&&ss_json_number(control,"maximum_force_n",&s->maximum)&&s->maximum>0&&s->maximum<=1e6&&s->force>=0&&s->force<=s->maximum&&s->position>=0&&s->position<=1&&s->position_y>=0&&s->position_y<=1;
 if(ok)ok=core_structural_validate(&s->model,d)==CORE_STRUCTURAL_OK;
 if(ok){const CoreStructuralPanel *p=&s->model.panels[0];const CoreStructuralNode *a=node(&s->model,p->nodes[0]),*b=node(&s->model,p->nodes[1]),*c=node(&s->model,p->nodes[2]),*n=node(&s->model,p->nodes[3]);
  s->origin_x=a->x_m;s->origin_y=a->y_m;s->width=b->x_m-a->x_m;s->depth=n->y_m-a->y_m;s->patch_width=size[0];s->patch_depth=size[1];
  ok=s->width>0&&s->depth>0&&fabs(b->y_m-a->y_m)<1e-12&&fabs(n->x_m-a->x_m)<1e-12&&fabs(c->x_m-b->x_m)<1e-12&&fabs(c->y_m-n->y_m)<1e-12&&size[0]>0&&size[0]<=s->width&&size[1]>0&&size[1]<=s->depth&&isfinite(size[0]*size[1])&&size[0]*size[1]>1e-10;
  /* Keep the live dense solve bounded; finer offline profiles stay separate. */
  size_t nx=p->divisions_x?p->divisions_x:1,ny=p->divisions_y?p->divisions_y:1;ok=ok&&nx<=16&&ny<=16&&(nx+1)*(ny+1)<=128;
 }
 if(ok)for(size_t i=0;i<s->model.load_count;i++)if(!strncmp(s->model.loads[i].id,"ss_move_",8))ok=false;
 if(ok){s->surface=true;ok=ss_assessment_decode(root,s,d);}
 if(ok){s->surface=true;snprintf(s->title,sizeof(s->title),"%s",title->valuestring);*out=*s;}free(s);if(!ok)return refuse(d,"Surface requires one axis-aligned rectangular plate, finite on-panel footprint, bounded controls and mesh <=128 nodes");return true;
}
bool ss_surface_solve(const SSScene *s,double force,double x,double y,SSSceneResult *out,CoreStructuralDiagnostic *d){
 if(!s->surface||!isfinite(force)||force<0||force>s->maximum||!isfinite(x)||x<0||x>1||!isfinite(y)||y<0||y>1)return refuse(d,"Surface force/X/Y outside scene bounds");
 SSSceneResult *r=calloc(1,sizeof(*r));if(!r)return refuse(d,"Surface result allocation failed");r->surface=true;r->material_profile=s->material_profile;r->model=s->model;r->force=force;r->position=x;r->position_y=y;
 double u=x*(1-s->patch_width/s->width),v=y*(1-s->patch_depth/s->depth);r->patch[0]=u;r->patch[1]=v;r->patch[2]=fmin(1,u+s->patch_width/s->width);r->patch[3]=fmin(1,v+s->patch_depth/s->depth);r->x=s->origin_x+s->width*(r->patch[0]+r->patch[2])/2;r->y=s->origin_y+s->depth*(r->patch[1]+r->patch[3])/2;r->pressure=-force/(s->patch_width*s->patch_depth);
 CoreStructuralLoad *l=&r->model.loads[r->model.load_count++];memset(l,0,sizeof(*l));snprintf(l->id,48,"ss_move_surface");snprintf(l->target,48,"%s",s->model.panels[0].id);l->kind=CORE_STRUCTURAL_PRESSURE;l->pressure_pa=r->pressure;l->has_patch=true;memcpy(l->patch,r->patch,sizeof(r->patch));
 CoreStructuralAnalysis *owner=NULL;bool ok=core_structural_analysis_create(&r->model,&owner,d)==CORE_STRUCTURAL_OK;if(ok)ok=core_structural_analysis_solve_static(owner,d)==CORE_STRUCTURAL_OK;if(ok)ok=core_structural_analysis_read_plate_result(owner,&r->plate,d)==CORE_STRUCTURAL_OK;core_structural_analysis_destroy(owner);
 if(ok){for(size_t n=0;n<r->plate.mesh.node_count;n++)r->max_displacement=fmax(r->max_displacement,fabs(r->plate.nodes[n].w_m));for(size_t c=0;c<r->plate.mesh.cell_count;c++)for(size_t p=0;p<4;p++)for(size_t k=0;k<2;k++){const double *stress=k?r->plate.cells[c].points[p].bottom_stress_pa:r->plate.cells[c].points[p].top_stress_pa;double middle=(stress[0]+stress[1])/2,radius=hypot((stress[0]-stress[1])/2,stress[2]),value=fmax(fabs(middle+radius),fabs(middle-radius));if(value>r->max_stress){r->max_stress=value;snprintf(r->governing,sizeof(r->governing),"%s",r->plate.mesh.cells[c].id);}}ok=ss_assessment_surface(s,r,d);if(ok)*out=*r;}
 free(r);return ok;
}
