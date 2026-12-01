/* App-authored measurement/reference policy over existing recovered fields. */
#include "scene.h"
#include "../document/document_internal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static bool fail(CoreStructuralDiagnostic *d,const char *s){d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"Assessment: %.170s",s);return false;}
static const CoreStructuralNode *node(const CoreStructuralModel *m,const char *id){for(size_t i=0;i<m->node_count;i++)if(!strcmp(m->nodes[i].id,id))return &m->nodes[i];return NULL;}
bool ss_assessment_decode(const cJSON *root,SSScene *s,CoreStructuralDiagnostic *d){
 const cJSON *v=cJSON_GetObjectItemCaseSensitive(root,"assessment");if(!v)return true;
 const char *frame[]={"schema","id","members","reference_nodes","deflection_limit_m"},*surface[]={"schema","id","bounds_uv","reference_nodes","deflection_limit_m"};SSAssessment *a=&s->assessment;
 if(!ss_json_object(v,s->surface?surface:frame,5)||!ss_json_id(v,"id",a->id)||strcmp(cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(v,"schema"))?cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(v,"schema")):"",s->surface?"structural_sim_surface_assessment_v1":"structural_sim_span_assessment_v1")||!ss_json_number(v,"deflection_limit_m",&a->limit)||a->limit<0||a->limit>1e6)return fail(d,"strict schema/id and nonnegative bounded limit required");
 const cJSON *refs=cJSON_GetObjectItemCaseSensitive(v,"reference_nodes");int n=s->surface?3:2;if(!cJSON_IsArray(refs)||cJSON_GetArraySize(refs)!=n)return fail(d,"explicit reference nodes required");
 for(int i=0;i<n;i++){const cJSON *id=cJSON_GetArrayItem(refs,i);if(!cJSON_IsString(id)||!id->valuestring[0]||strlen(id->valuestring)>=48||!node(&s->model,id->valuestring))return fail(d,"unknown reference node");snprintf(a->reference[i],48,"%s",id->valuestring);for(int j=0;j<i;j++)if(!strcmp(a->reference[j],a->reference[i]))return fail(d,"duplicate reference node");}
 if(s->surface){
  if(!ss_json_vector(v,"bounds_uv",a->bounds,4)||a->bounds[0]<0||a->bounds[1]<0||a->bounds[2]>1||a->bounds[3]>1||a->bounds[0]>=a->bounds[2]||a->bounds[1]>=a->bounds[3])return fail(d,"nonempty on-panel rectangular UV bounds required");
  for(int i=0;i<3;i++){bool corner=false;for(int j=0;j<4;j++)if(!strcmp(a->reference[i],s->model.panels[0].nodes[j]))corner=true;if(!corner)return fail(d,"surface reference locations must be three authored corners");}
 }else{
  const cJSON *members=cJSON_GetObjectItemCaseSensitive(v,"members");int count=cJSON_GetArraySize(members);if(!cJSON_IsArray(members)||count<1||count>64)return fail(d,"select1..64 ordered span members");a->count=(size_t)count;
  const CoreStructuralNode *first=node(&s->model,a->reference[0]),*last=node(&s->model,a->reference[1]);double dx=last->x_m-first->x_m,dy=last->y_m-first->y_m,L=hypot(dx,dy),previous=0;if(L<=1e-6)return fail(d,"nonzero reference chord required");
  for(int i=0;i<count;i++){
   const cJSON *id=cJSON_GetArrayItem(members,i);size_t k=s->model.member_count;if(cJSON_IsString(id))for(size_t j=0;j<s->model.member_count;j++)if(!strcmp(s->model.members[j].id,id->valuestring))k=j;if(k==s->model.member_count)return fail(d,"unknown assessment member");for(int j=0;j<i;j++)if(a->member[j]==k)return fail(d,"duplicate span member");a->member[i]=k;const CoreStructuralMember *m=&s->model.members[k];const CoreStructuralNode *na=node(&s->model,m->node_a),*nb=node(&s->model,m->node_b);
   if((i==0&&strcmp(m->node_a,a->reference[0]))||(i==count-1&&strcmp(m->node_b,a->reference[1]))||(i&&strcmp(s->model.members[a->member[i-1]].node_b,m->node_a)))return fail(d,"span must connect the two reference nodes in forward order");
   double t=((nb->x_m-first->x_m)*dx+(nb->y_m-first->y_m)*dy)/L;
   if(fabs((na->x_m-first->x_m)*dy-(na->y_m-first->y_m)*dx)/L>1e-10*(1+L)||fabs((nb->x_m-first->x_m)*dy-(nb->y_m-first->y_m)*dx)/L>1e-10*(1+L)||t<=previous)return fail(d,"initial span assessment requires a straight forward chain");previous=t;
  }
 }
 a->enabled=true;return true;
}
cJSON *ss_assessment_json(const SSAssessmentResult *a){
 if(!a->available)return NULL;cJSON *o=cJSON_CreateObject();cJSON_AddStringToObject(o,"schema","structural_sim_serviceability_v1");cJSON_AddStringToObject(o,"id",a->id);cJSON_AddStringToObject(o,"reference_kind",a->surface?"authored_corner_plane":"authored_endpoint_chord");cJSON_AddStringToObject(o,"scope",a->surface?"Exact extrema of the represented bilinear displacement minus affine plane on the clipped rectangular region; continuum/mesh error remains":"Stationary points and endpoints of recovered quartic member displacement minus the whole authored reference chord; mesh/load-transfer error remains");
 cJSON *refs=cJSON_AddArrayToObject(o,"reference_nodes");for(unsigned i=0;i<(a->surface?3u:2u);i++)cJSON_AddItemToArray(refs,cJSON_CreateString(a->reference[i]));cJSON_AddItemToObject(o,"reference_displacement_m",cJSON_CreateDoubleArray(a->reference_displacement,a->surface?3:2));
 cJSON_AddNumberToObject(o,"maximum_relative_deflection_m",a->maximum);cJSON_AddNumberToObject(o,"signed_relative_deflection_m",a->signed_value);cJSON_AddNumberToObject(o,"maximum_absolute_normal_displacement_m",a->absolute_maximum);cJSON_AddNumberToObject(o,"reference_displacement_at_governing_m",a->reference_value);cJSON_AddStringToObject(o,"governing_entity",a->entity);cJSON_AddNumberToObject(o,"x_m",a->x);cJSON_AddNumberToObject(o,"y_m",a->y);if(!a->surface)cJSON_AddNumberToObject(o,"span_station_m",a->station);
 cJSON_AddNumberToObject(o,"deflection_limit_m",a->limit);cJSON_AddBoolToObject(o,"limit_assessed",a->limit>0);if(a->limit>0)cJSON_AddNumberToObject(o,"utilization",a->maximum/a->limit);else cJSON_AddNullToObject(o,"utilization");cJSON_AddBoolToObject(o,"limit_exceeded",a->limit>0&&a->maximum>a->limit);return o;
}
