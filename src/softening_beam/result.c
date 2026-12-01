#include "document.h"
cJSON *ss_sb_result(const SSSofteningBeamDocument *s,const CoreStructuralSofteningBeamResult *r){
 cJSON *j=cJSON_CreateObject();if(!j)return NULL;
#define N(k,v) cJSON_AddNumberToObject(j,k,v)
 cJSON_AddBoolToObject(j,"separated",r->separated);N("connected_components",r->separated?2:1);N("separation_sag_m",r->separation_sag_m);N("separation_moment_nm",r->separation_moment_nm);N("separation_dissipation_j",r->separation_dissipation_j);N("critical_damage",s->model.separation_damage);
 N("step",(double)r->step);N("sag_m",r->sag_m);N("axial_strain",r->axial_strain);N("curvature_per_m",r->curvature_per_m);N("moment_nm",r->moment_nm);N("control_reaction_n",8*r->moment_nm/s->model.length_m);N("peak_moment_nm",r->peak_moment_nm);N("peak_damage",r->peak_damage);N("axial_force_n",r->axial_force_n);N("residual_n",r->residual_n);N("axial_tangent_n",r->axial_tangent_n);N("iterations",(double)r->iterations);N("elastic_energy_j",r->elastic_energy_j);N("hardening_energy_j",r->hardening_energy_j);N("plastic_dissipation_j",r->plastic_dissipation_j);N("damage_dissipation_j",r->damage_dissipation_j);N("internal_work_j",r->work_j);
 cJSON_AddItemToObject(j,"displacement",cJSON_CreateDoubleArray(r->displacement,6));cJSON_AddItemToObject(j,"reaction",cJSON_CreateDoubleArray(r->reaction,6));cJSON_AddStringToObject(j,"profile_id",s->profile.id);cJSON_AddStringToObject(j,"damage_source",s->source);cJSON_AddStringToObject(j,"damage_notes",s->notes);cJSON_AddStringToObject(j,"separation_source",s->separation_source);cJSON_AddStringToObject(j,"separation_notes",s->separation_notes);
 if(r->separated){double spans[2][2]={{0,.5},{.5,1}};cJSON *components=cJSON_AddArrayToObject(j,"components");for(unsigned i=0;i<2;i++){cJSON *part=cJSON_CreateObject();cJSON_AddNumberToObject(part,"id",i);cJSON_AddItemToObject(part,"reference_span_fraction",cJSON_CreateDoubleArray(spans[i],2));cJSON_AddNumberToObject(part,"residual_curvature_per_m",r->curvature_per_m);cJSON_AddNumberToObject(part,"cut_force_n",0);cJSON_AddNumberToObject(part,"cut_moment_nm",0);cJSON_AddItemToArray(components,part);}}
 cJSON *points=cJSON_AddArrayToObject(j,"material");
 for(size_t p=0;p<2*s->model.fibers;p++){const CoreStructuralSofteningState *v=&r->material[p];size_t f=p%s->model.fibers;double sign=s->model.y_m[f]>0?-1:1;cJSON *row=cJSON_CreateObject();cJSON_AddItemToArray(points,row);
#define P(k,x) cJSON_AddNumberToObject(row,k,x)
 P("point",(double)p);P("orientation",sign);P("fiber_y_m",s->model.y_m[f]);P("oriented_strain",v->strain);P("strain",sign*v->strain);P("stress_pa",sign*v->stress_pa);P("maximum_oriented_strain",v->maximum_strain);P("plastic_strain",sign*v->plastic_strain);P("damage",v->damage);P("elastic_energy_j_m3",v->elastic_energy_j_m3);P("hardening_energy_j_m3",v->hardening_energy_j_m3);P("plastic_dissipation_j_m3",v->plastic_dissipation_j_m3);P("damage_dissipation_j_m3",v->damage_dissipation_j_m3);P("work_j_m3",v->work_j_m3);
#undef P
 }
#undef N
 return j;
}
