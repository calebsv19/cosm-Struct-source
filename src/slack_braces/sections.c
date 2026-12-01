#include "sections.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static CoreStructuralStatus fail(CoreStructuralDiagnostic *d,const char *message){if(d){memset(d,0,sizeof(*d));d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;snprintf(d->message,sizeof(d->message),"%s",message);}return CORE_STRUCTURAL_INVALID_ARGUMENT;}
static size_t find(const void *records,size_t count,size_t stride,const char *id){for(size_t i=0;i<count;i++)if(!strcmp((const char *)records+i*stride,id))return i;return count;}
static double at(const double *p,size_t n,double s){double v=p[n];while(n)v=v*s+p[--n];return v;}
CoreStructuralStatus ss_sections_init(SsSections *o,const CoreStructuralModel *m,const CoreStructuralDynamicView *v,const CoreStructuralNonlinearFields *fields,const double gravity[2],CoreStructuralDiagnostic *d){
 memset(o,0,sizeof(*o));o->model=m;o->gravity[0]=gravity[0];o->gravity[1]=gravity[1];
 for(size_t e=0;e<m->member_count;e++){
  const CoreStructuralMember *member=&m->members[e];SsSectionMember *item=&o->member[e];size_t a=find(m->nodes,m->node_count,sizeof(m->nodes[0]),member->node_a),b=find(m->nodes,m->node_count,sizeof(m->nodes[0]),member->node_b);
  const CoreStructuralMaterial *material=&m->materials[find(m->materials,m->material_count,sizeof(m->materials[0]),member->material)];
  const CoreStructuralSection *section=&m->sections[find(m->sections,m->section_count,sizeof(m->sections[0]),member->section)];
  item->length=hypot(m->nodes[b].x_m-m->nodes[a].x_m,m->nodes[b].y_m-m->nodes[a].y_m);item->angle=atan2(m->nodes[b].y_m-m->nodes[a].y_m,m->nodes[b].x_m-m->nodes[a].x_m);
  item->area=section->width_m*section->height_m;item->modulus=item->area*section->height_m/6;item->density=material->density_kg_m3*item->area;item->brace=fields->brace_state[e]!=0;
  for(size_t end=0;end<2;end++)for(size_t j=0;j<3;j++){
   const char *node=end?member->node_b:member->node_a;size_t i=0;for(;i<v->coordinates;i++)if(!strcmp(v->order[i].id,node)&&v->order[i].component==j)break;
   if(i==v->coordinates)return fail(d,"Section coordinate map missing");item->dof[3*end+j]=i;
  }
  CoreStructuralSectionMotion motion={.reference_length_m=item->length,.length_m=item->length,.reference_angle_rad=item->angle,.angle_rad=item->angle,.mass_per_reference_length_kg_m=item->density,.gravity_m_s2={gravity[0],gravity[1]},.linear_inertia=item->brace};
  CoreStructuralSectionLoad load;CoreStructuralStatus status=core_structural_section_effective_load(&motion,&load,d);if(status!=CORE_STRUCTURAL_OK)return status;
  /* Explicit provenance: recovery gravity must match the actual held member
   * weights. Payloads and imposed nodal forces remain separate. */
  for(size_t end=0;end<2;end++){
   char id[96];snprintf(id,sizeof(id),"member-g-%s-%c",member->id,end?'b':'a');size_t i=find(m->loads,m->load_count,sizeof(m->loads[0]),id);
   double c=cos(item->angle),s=sin(item->angle),x=load.equivalent[3*end],y=load.equivalent[3*end+1];double expected[3]={c*x-s*y,s*x+c*y,load.equivalent[3*end+2]};
   if(i==m->load_count){if(gravity[0]!=0||gravity[1]!=0)return fail(d,"Missing explicit member-gravity allocation");continue;}
   const CoreStructuralLoad *actual=&m->loads[i];if(actual->kind!=CORE_STRUCTURAL_NODAL||strcmp(actual->target,end?member->node_b:member->node_a))return fail(d,"Invalid member-gravity allocation");
   for(size_t j=0;j<6;j++)if(fabs(actual->components[j]-(j<3?expected[j]:0))>1e-8)return fail(d,"Recovery gravity disagrees with held member weight");
  }
 }
 o->enabled=true;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus ss_sections_update(SsSections *o,const CoreStructuralNonlinearFields *fields,double time,CoreStructuralDiagnostic *d){
 if(!o||!o->enabled)return CORE_STRUCTURAL_OK;
 for(size_t e=0;e<o->model->member_count;e++){
  SsSectionMember *item=&o->member[e];const CoreStructuralMember *member=&o->model->members[e];size_t a=find(o->model->nodes,o->model->node_count,sizeof(o->model->nodes[0]),member->node_a),b=find(o->model->nodes,o->model->node_count,sizeof(o->model->nodes[0]),member->node_b);
  double dx=o->model->nodes[b].x_m-o->model->nodes[a].x_m+fields->forces.u[item->dof[3]]-fields->forces.u[item->dof[0]],dy=o->model->nodes[b].y_m-o->model->nodes[a].y_m+fields->forces.u[item->dof[4]]-fields->forces.u[item->dof[1]],l=hypot(dx,dy);
  CoreStructuralSectionMotion motion={.reference_length_m=item->length,.length_m=l,.reference_angle_rad=item->angle,.angle_rad=atan2(dy,dx),.mass_per_reference_length_kg_m=item->density,.alpha_m=1,.gravity_m_s2={o->gravity[0],o->gravity[1]},.linear_inertia=item->brace};
  for(size_t j=0;j<6;j++){motion.velocity[j]=fields->forces.v[item->dof[j]];motion.acceleration[j]=fields->forces.a[item->dof[j]];}
  CoreStructuralSectionLoad q;CoreStructuralStatus status=core_structural_section_effective_load(&motion,&q,d);if(status!=CORE_STRUCTURAL_OK)return status;
  double N=fields->axial_force_n[e],Ma=fields->end_moment_nm[e][0],Mb=fields->end_moment_nm[e][1],V=(Ma+Mb)/l;
  CoreStructuralSectionInput input={.length_m=l,.area_m2=item->area,.section_modulus_m3=item->modulus,.normal_a_n=N+q.equivalent[0],.shear_a_n=item->brace?0:V-q.equivalent[1],.moment_a_nm=item->brace?0:-Ma+q.equivalent[2],.axial_only=item->brace};
  memcpy(input.axial_n_m,q.axial_n_m,sizeof(input.axial_n_m));if(!item->brace)memcpy(input.transverse_n_m,q.transverse_n_m,sizeof(input.transverse_n_m));
  status=core_structural_section_recover(&input,&item->latest,d);if(status!=CORE_STRUCTURAL_OK)return status;
  const CoreStructuralSectionResult *r=&item->latest;
  if(r->maximum_stress_pa>item->stress_peak){item->stress_peak=r->maximum_stress_pa;item->stress_time=time;item->stress_station=r->stress_station;item->face=r->stress_face;}
  item->raw_peak=fmax(item->raw_peak,fields->max_end_stress_pa[e]);item->normal_peak=fmax(item->normal_peak,r->maximum_normal_n);item->shear_peak=fmax(item->shear_peak,r->maximum_shear_n);item->moment_peak=fmax(item->moment_peak,r->maximum_moment_nm);
  item->force_closure=fmax(item->force_closure,fabs(at(r->normal_n,4,1)-(N-q.equivalent[3])));
  if(!item->brace){item->force_closure=fmax(item->force_closure,fabs(at(r->shear_n,4,1)-(V+q.equivalent[4])));double error=fabs(at(r->moment_nm,5,1)-(Mb-q.equivalent[5]));item->moment_closure=fmax(item->moment_closure,error);item->relative_moment_closure=fmax(item->relative_moment_closure,error/fmax(1.,r->maximum_moment_nm));}
  else {double transverse=0;for(size_t j=0;j<4;j++)transverse+=fabs(q.transverse_n_m[j]);item->transverse_load=fmax(item->transverse_load,transverse);item->axial_warning=item->axial_warning||r->minimum_normal_n< -1e-8||(fields->brace_state[e]==1&&r->maximum_normal_n>1e-8);}
 }
 o->observations++;return CORE_STRUCTURAL_OK;
}
static void array(cJSON *o,const char *name,const double *a,size_t n){cJSON_AddItemToObject(o,name,cJSON_CreateDoubleArray(a,(int)n));}
cJSON *ss_sections_snapshot(const SsSections *o){
 cJSON *list=cJSON_CreateArray();for(size_t e=0;e<o->model->member_count;e++){const SsSectionMember *m=&o->member[e];const CoreStructuralSectionResult *r=&m->latest;cJSON *item=cJSON_CreateObject();cJSON_AddStringToObject(item,"id",o->model->members[e].id);cJSON_AddStringToObject(item,"kind",m->brace?"signed_axial_equilibrium_estimate":"current_chord_equilibrium_reconstruction");array(item,"normal_n",r->normal_n,5);array(item,"shear_n",r->shear_n,5);array(item,"moment_nm",r->moment_nm,6);cJSON_AddNumberToObject(item,"maximum_stress_pa",r->maximum_stress_pa);cJSON_AddNumberToObject(item,"stress_station",r->stress_station);cJSON_AddNumberToObject(item,"stress_face",r->stress_face);cJSON_AddBoolToObject(item,"bending_available",r->bending_available);cJSON_AddNumberToObject(item,"minimum_normal_n",r->minimum_normal_n);cJSON_AddItemToArray(list,item);}return list;
}
cJSON *ss_sections_envelope(const SsSections *o){
 cJSON *out=cJSON_CreateObject(),*members=cJSON_AddArrayToObject(out,"members");cJSON_AddNumberToObject(out,"observations",(double)o->observations);cJSON_AddStringToObject(out,"scope","Spatial polynomial extrema at every accepted public tick including initial state; not between-tick/internal-step extrema. Current-chord moment closure measures fixed-reference inertia inconsistency. Axial brace estimates are not a tension-only constitutive/capacity field.");
 for(size_t e=0;e<o->model->member_count;e++){const SsSectionMember *m=&o->member[e];cJSON *item=cJSON_CreateObject();cJSON_AddStringToObject(item,"id",o->model->members[e].id);cJSON_AddBoolToObject(item,"axial_only",m->brace);cJSON_AddNumberToObject(item,"maximum_stress_pa",m->stress_peak);cJSON_AddNumberToObject(item,"stress_time_s",m->stress_time);cJSON_AddNumberToObject(item,"stress_station",m->stress_station);cJSON_AddNumberToObject(item,"stress_face",m->face);cJSON_AddNumberToObject(item,"raw_constitutive_end_peak_pa",m->raw_peak);cJSON_AddNumberToObject(item,"maximum_normal_n",m->normal_peak);cJSON_AddNumberToObject(item,"maximum_shear_n",m->shear_peak);cJSON_AddNumberToObject(item,"maximum_moment_nm",m->moment_peak);cJSON_AddNumberToObject(item,"force_end_closure_n",m->force_closure);cJSON_AddNumberToObject(item,"moment_end_closure_nm",m->moment_closure);cJSON_AddNumberToObject(item,"maximum_relative_moment_closure",m->relative_moment_closure);cJSON_AddNumberToObject(item,"unresolved_transverse_line_load_coefficient_bound_n_m",m->transverse_load);cJSON_AddBoolToObject(item,"axial_constitutive_warning",m->axial_warning);cJSON_AddItemToArray(members,item);}return out;
}
