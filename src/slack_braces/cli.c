#include "sections.h"
#include "accuracy.h"
#include "core_structural_nonlinear_frame.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifndef SS_SLACK_STEP_CAPACITY
#define SS_SLACK_STEP_CAPACITY 8000u
#endif
static void vector(cJSON *o,const char *key,const double *v,size_t n){cJSON_AddItemToObject(o,key,cJSON_CreateDoubleArray(v,(int)n));}
static cJSON *sample(CoreStructuralNonlinearFrame *owner,const SsSections *sections){
 const CoreStructuralNonlinearState *s=core_structural_nonlinear_frame_state(owner);size_t n=s->coordinates;cJSON *o=cJSON_CreateObject();
 cJSON_AddItemToObject(o,"accuracy",ss_accuracy_report(owner));
 CoreStructuralBraceStability stability;CoreStructuralDiagnostic sd={0};if(core_structural_nonlinear_frame_brace_stability(owner,&stability,&sd)!=CORE_STRUCTURAL_OK){cJSON_Delete(o);return NULL;}
 cJSON_AddNumberToObject(o,"tangent_zero_directions",(double)stability.zero_directions);cJSON_AddNumberToObject(o,"mechanism_substeps",(double)s->mechanism_substeps);cJSON_AddNumberToObject(o,"maximum_tangent_zero_directions",(double)s->maximum_tangent_zero_directions);
 cJSON_AddNumberToObject(o,"tick",(double)s->tick);cJSON_AddNumberToObject(o,"time_s",s->time_s);
 vector(o,"u",s->u,n);vector(o,"v",s->v,n);vector(o,"a",s->a,n);
 cJSON_AddNumberToObject(o,"strain_energy_j",s->strain_energy_j);cJSON_AddNumberToObject(o,"kinetic_energy_j",s->kinetic_energy_j);
 cJSON_AddNumberToObject(o,"external_work_j",s->external_work_j);cJSON_AddNumberToObject(o,"damping_work_j",s->damping_work_j);cJSON_AddNumberToObject(o,"energy_defect_j",s->energy_defect_j);
 cJSON_AddNumberToObject(o,"force_residual_n",s->residual_n);cJSON_AddNumberToObject(o,"moment_residual_nm",s->residual_nm);cJSON_AddNumberToObject(o,"newton_iterations",(double)s->iterations);
 cJSON_AddNumberToObject(o,"brace_switches",(double)s->brace_switches);cJSON_AddNumberToObject(o,"switching_steps",(double)s->switching_steps);cJSON_AddNumberToObject(o,"substeps",(double)s->substeps);cJSON_AddNumberToObject(o,"maximum_switch_step_s",s->maximum_switch_step_s);
 CoreStructuralNonlinearFields fields;CoreStructuralDiagnostic diagnostic={0};
 if(core_structural_nonlinear_frame_fields(owner,&fields,&diagnostic)!=CORE_STRUCTURAL_OK){cJSON_Delete(o);return NULL;}
 size_t f=fields.forces.count;vector(o,"total_u",fields.forces.u,f);vector(o,"elastic",fields.forces.elastic,f);vector(o,"inertial",fields.forces.inertial,f);vector(o,"damping",fields.forces.damping,f);vector(o,"applied",fields.forces.applied,f);vector(o,"constraint",fields.forces.constraint,f);
 cJSON *members=cJSON_AddArrayToObject(o,"members"),*joints=cJSON_AddArrayToObject(o,"connections");
 for(size_t i=0;i<fields.members;i++){cJSON *e=cJSON_CreateObject();cJSON_AddStringToObject(e,"id",fields.member_id[i]);cJSON_AddNumberToObject(e,"brace_state",fields.brace_state[i]);cJSON_AddNumberToObject(e,"brace_margin_m",fields.brace_margin_m[i]);cJSON_AddNumberToObject(e,"extension_m",fields.extension_m[i]);cJSON_AddNumberToObject(e,"chord_rotation_rad",fields.chord_rotation_rad[i]);cJSON_AddNumberToObject(e,"axial_force_n",fields.axial_force_n[i]);vector(e,"end_rotation_rad",fields.end_rotation_rad[i],2);vector(e,"end_moment_nm",fields.end_moment_nm[i],2);cJSON_AddNumberToObject(e,"energy_j",fields.member_energy_j[i]);cJSON_AddNumberToObject(e,"max_end_stress_pa",fields.max_end_stress_pa[i]);cJSON_AddItemToArray(members,e);}
 for(size_t i=0;i<fields.connections;i++){cJSON *e=cJSON_CreateObject();cJSON_AddStringToObject(e,"id",fields.connection_id[i]);vector(e,"delta",fields.joint_delta[i],3);vector(e,"force",fields.joint_force[i],3);cJSON_AddNumberToObject(e,"energy_j",fields.joint_energy_j[i]);cJSON_AddItemToArray(joints,e);}
 if(sections->enabled)cJSON_AddItemToObject(o,"sections",ss_sections_snapshot(sections));
 return o;
}
int main(int argc,char **argv){
 SsSections sections={0};
 CoreStructuralDiagnostic d={0};CoreStructuralModel *m=calloc(1,sizeof(*m));CoreStructuralNonlinearFrame *owner=NULL;uint64_t fingerprint=0;cJSON *request=NULL,*result=NULL;int exit_code=2;
 if(argc!=3||!m||!ss_document_read(argv[1],m,&fingerprint,&d))goto done;
 memset(&d,0,sizeof(d)); /* Do not reuse a successful document-read message for request refusals. */
 FILE *file=fopen(argv[2],"rb");if(!file)goto done;char *bytes=calloc(1048577,1);if(!bytes){fclose(file);goto done;}size_t size=fread(bytes,1,1048576,file);bool complete=!ferror(file)&&feof(file);fclose(file);request=complete?cJSON_ParseWithLength(bytes,size):NULL;free(bytes);if(!request)goto done;
 const char *keys[]={"excitation","masses","dt_s","steps","sample_every","braces","factors","brace_inertia","section_gravity_m_s2","brace_geometry","accuracy","integrator"};double dt=0,steps=0,stride=0;
 if(!ss_json_optional_object(request,keys,7,12)||!ss_json_number(request,"dt_s",&dt)||!ss_json_number(request,"steps",&steps)||!ss_json_number(request,"sample_every",&stride)||dt<.000025||dt>.002||steps<1||floor(steps)!=steps||stride<1||floor(stride)!=stride||1+steps/stride>201)goto done;
 if(steps>SS_SLACK_STEP_CAPACITY){snprintf(d.message,sizeof(d.message),"History step capacity is %u; requested %.0f",(unsigned)SS_SLACK_STEP_CAPACITY,steps);goto done;}
 double excitation[CORE_STRUCTURAL_LOADED_FULL];if(!ss_json_vector(request,"excitation",excitation,3*m->node_count))goto done;
 CoreStructuralFrameInertia masses={0};if(!ss_json_inertia(cJSON_GetObjectItemCaseSensitive(request,"masses"),&masses))goto done;
 CoreStructuralTransientSettings settings={dt,1.,0.,(uint64_t)steps};
 CoreStructuralBraceLaw laws[CORE_STRUCTURAL_LOADED_MEMBERS]={0};size_t law_count=0;cJSON *list=cJSON_GetObjectItemCaseSensitive(request,"braces"),*entry;
 if(!cJSON_IsArray(list)||(size_t)cJSON_GetArraySize(list)>CORE_STRUCTURAL_LOADED_MEMBERS)goto done;
 cJSON_ArrayForEach(entry,list){const char *law_keys[]={"member","slack_m"};const char *id=NULL;double gap=0;
  if(!ss_json_object(entry,law_keys,2)||!cJSON_IsString(cJSON_GetObjectItemCaseSensitive(entry,"member"))||!ss_json_number(entry,"slack_m",&gap))goto done;
  id=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(entry,"member"));if(strlen(id)>=96)goto done;strcpy(laws[law_count].member,id);laws[law_count++].slack_m=gap;
 }
 const cJSON *inertia=cJSON_GetObjectItemCaseSensitive(request,"brace_inertia");bool axial_inertia=false;
 if(inertia){if(!cJSON_IsString(inertia)||(strcmp(inertia->valuestring,"linear")&&strcmp(inertia->valuestring,"beam")))goto done;axial_inertia=!strcmp(inertia->valuestring,"linear");}
 if(axial_inertia){masses.axial_member_count=law_count;for(size_t i=0;i<law_count;i++){if(strlen(laws[i].member)>=CORE_STRUCTURAL_ID_CAPACITY)goto done;strcpy(masses.axial_members[i],laws[i].member);}}
 cJSON *factors=cJSON_GetObjectItemCaseSensitive(request,"factors");if(!cJSON_IsArray(factors)||cJSON_GetArraySize(factors)!=(int)steps)goto done;
 cJSON_ArrayForEach(entry,factors)if(!cJSON_IsNumber(entry)||!isfinite(entry->valuedouble))goto done;
 double section_gravity[2]={0};bool section_requested=cJSON_GetObjectItemCaseSensitive(request,"section_gravity_m_s2")!=NULL;
 if(section_requested&&(!axial_inertia||!ss_json_vector(request,"section_gravity_m_s2",section_gravity,2)))goto done;
 const cJSON *geometry=cJSON_GetObjectItemCaseSensitive(request,"brace_geometry");bool distributed=false;
 if(geometry){if(!cJSON_IsString(geometry)||strcmp(geometry->valuestring,"distributed"))goto done;distributed=true;if(!axial_inertia)goto done;}
 if((distributed?core_structural_nonlinear_frame_create_distributed_braces:core_structural_nonlinear_frame_create_braces)(m,&masses,&settings,excitation,3*m->node_count,laws,law_count,&owner,&d)!=CORE_STRUCTURAL_OK)goto done;
 if(!ss_accuracy_set(owner,request,&d))goto done;
 if(section_requested){CoreStructuralNonlinearFields fields;if(core_structural_nonlinear_frame_fields(owner,&fields,&d)!=CORE_STRUCTURAL_OK||ss_sections_init(&sections,m,core_structural_nonlinear_frame_operators(owner),&fields,section_gravity,&d)!=CORE_STRUCTURAL_OK||ss_sections_update(&sections,&fields,0,&d)!=CORE_STRUCTURAL_OK)goto done;}
 result=cJSON_CreateObject();const cJSON *method=cJSON_GetObjectItemCaseSensitive(request,"integrator");cJSON_AddStringToObject(result,"integrator",method?method->valuestring:"newmark");cJSON_AddStringToObject(result,"schema","structural_sim_slack_braces_result_v1");cJSON_AddStringToObject(result,"status","completed");cJSON_AddStringToObject(result,"scope",distributed?"Distributed pin-jointed tension/slack segments, nodal gravity and reference-linear translational mass; positive-mass mechanisms permitted, negative physical tangent refused; small planar polyline scope, no continuum/capacity/postbuckling claim":axial_inertia?"Axial tension/slack braces with reference-linear translational consistent inertia; explicitly constrained algebraic rotations; fixed loaded-tangent damping; no sag/postbuckling/plasticity":"Axial tension/slack braces with legacy reference beam inertia");
 cJSON_AddStringToObject(result,"brace_geometry",distributed?"distributed":"endpoint");
 cJSON_AddStringToObject(result,"brace_inertia",axial_inertia?"linear":"beam");
 const CoreStructuralDynamicView *v=core_structural_nonlinear_frame_operators(owner);const CoreStructuralLoadedEquilibrium *eq=core_structural_nonlinear_frame_equilibrium(owner);size_t n=v->free_coordinates,f=v->coordinates;
 cJSON_AddNumberToObject(result,"free_coordinates",(double)n);cJSON_AddNumberToObject(result,"mass_kg",v->mass_kg);
 vector(result,"equilibrium_u",eq->displacement,f);vector(result,"equilibrium_internal",eq->internal,f);vector(result,"equilibrium_constraint",eq->reaction,f);cJSON_AddNumberToObject(result,"held_energy_j",eq->energy_j);cJSON_AddNumberToObject(result,"equilibrium_force_residual_n",eq->residual_n);cJSON_AddNumberToObject(result,"equilibrium_moment_residual_nm",eq->residual_nm);cJSON_AddNumberToObject(result,"newton_iterations",(double)eq->iterations);
 vector(result,"stiffness",v->stiffness,n*n);vector(result,"mass",v->mass,n*n);vector(result,"force",v->force,n);
 cJSON *order=cJSON_AddArrayToObject(result,"full_order"),*map=cJSON_AddArrayToObject(result,"expansion");
 for(size_t i=0;i<f;i++){cJSON *entry=cJSON_CreateObject();cJSON_AddStringToObject(entry,"id",v->order[i].id);cJSON_AddNumberToObject(entry,"component",v->order[i].component);cJSON_AddItemToArray(order,entry);cJSON *row=cJSON_CreateArray();for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++){double term[2]={(double)v->map_columns[p],v->map_values[p]};cJSON_AddItemToArray(row,cJSON_CreateDoubleArray(term,2));}cJSON_AddItemToArray(map,row);}
 cJSON *switches=cJSON_AddArrayToObject(result,"switches");
 cJSON *samples=cJSON_AddArrayToObject(result,"samples");cJSON_AddItemToArray(samples,sample(owner,&sections));double peak=0,defect=0,stress_peak=0,joint_peak=0;uint64_t peak_tick=0;double slack_force=0,closure=0,minimum_force=0;
 CoreStructuralNonlinearFields initial_fields;if(core_structural_nonlinear_frame_fields(owner,&initial_fields,&d)!=CORE_STRUCTURAL_OK)goto done;
 for(size_t e=0;e<initial_fields.members;e++)stress_peak=fmax(stress_peak,initial_fields.max_end_stress_pa[e]);
 for(size_t e=0;e<initial_fields.connections;e++)joint_peak=fmax(joint_peak,fabs(initial_fields.joint_force[e][2]));
 for(uint64_t tick=0;tick<(uint64_t)steps;tick++){
  double factor=cJSON_GetArrayItem(factors,(int)tick)->valuedouble;
  if(core_structural_nonlinear_frame_step(owner,tick,factor,&d)!=CORE_STRUCTURAL_OK){cJSON_SetValuestring(cJSON_GetObjectItemCaseSensitive(result,"status"),"stopped");cJSON_AddNumberToObject(result,"attempted_tick",(double)tick+1);break;}
  const CoreStructuralNonlinearState *s=core_structural_nonlinear_frame_state(owner);defect=fmax(defect,s->maximum_energy_defect_j);if(s->peak_incremental_translation_m>peak){peak=s->peak_incremental_translation_m;peak_tick=s->tick;}
  for(size_t i=0;i<f;i++)if(v->order[i].component<2){double value=0;for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)value+=v->map_values[p]*s->u[v->map_columns[p]];if(fabs(value)>peak){peak=fabs(value);peak_tick=s->tick;}}
  CoreStructuralNonlinearFields fields;if(core_structural_nonlinear_frame_fields(owner,&fields,&d)!=CORE_STRUCTURAL_OK)goto done;
  if(ss_sections_update(&sections,&fields,s->time_s,&d)!=CORE_STRUCTURAL_OK)goto done;
  double recovered=0;for(size_t e=0;e<fields.members;e++){recovered+=fields.member_energy_j[e];if(fields.brace_state[e]){minimum_force=fmin(minimum_force,fields.axial_force_n[e]);if(fields.brace_state[e]==1)slack_force=fmax(slack_force,fabs(fields.axial_force_n[e]));}}for(size_t e=0;e<fields.connections;e++)recovered+=fields.joint_energy_j[e];closure=fmax(closure,fabs(recovered-s->strain_energy_j));
  for(size_t e=0;e<fields.members;e++)stress_peak=fmax(stress_peak,fields.max_end_stress_pa[e]);
  for(size_t e=0;e<fields.connections;e++)joint_peak=fmax(joint_peak,fabs(fields.joint_force[e][2]));
  if(s->last_brace_switches){cJSON *event=cJSON_CreateObject();cJSON_AddNumberToObject(event,"tick",(double)s->tick);cJSON_AddNumberToObject(event,"bracket_start_s",s->time_s-dt);cJSON_AddNumberToObject(event,"bracket_end_s",s->time_s);cJSON_AddNumberToObject(event,"endpoint_changes",(double)s->last_brace_switches);cJSON *states=cJSON_AddArrayToObject(event,"braces");for(size_t e=0;e<fields.members;e++)if(fields.brace_state[e]){cJSON *item=cJSON_CreateObject();cJSON_AddStringToObject(item,"id",fields.member_id[e]);cJSON_AddNumberToObject(item,"state",fields.brace_state[e]);cJSON_AddNumberToObject(item,"margin_m",fields.brace_margin_m[e]);cJSON_AddItemToArray(states,item);}cJSON_AddItemToArray(switches,event);}
  if((tick+1)%(uint64_t)stride==0||tick+1==(uint64_t)steps)cJSON_AddItemToArray(samples,sample(owner,&sections));
 }
 if(sections.enabled)cJSON_AddItemToObject(result,"section_envelope",ss_sections_envelope(&sections));
 cJSON_AddNumberToObject(result,"minimum_brace_force_n",minimum_force);cJSON_AddNumberToObject(result,"maximum_slack_force_n",slack_force);cJSON_AddNumberToObject(result,"maximum_recovered_energy_difference_j",closure);
 cJSON_AddNumberToObject(result,"peak_member_end_stress_pa",stress_peak);cJSON_AddNumberToObject(result,"peak_joint_moment_nm",joint_peak);
 cJSON_AddNumberToObject(result,"completed_ticks",(double)core_structural_nonlinear_frame_state(owner)->tick);cJSON_AddNumberToObject(result,"peak_incremental_translation_m",peak);cJSON_AddNumberToObject(result,"peak_tick",(double)peak_tick);cJSON_AddNumberToObject(result,"peak_time_s",core_structural_nonlinear_frame_state(owner)->peak_time_s);cJSON_AddNumberToObject(result,"maximum_energy_defect_j",defect);cJSON_AddStringToObject(result,"diagnostic",d.message);cJSON_AddStringToObject(result,"diagnostic_entity",d.entity_id);cJSON_AddItemToObject(result,"final",sample(owner,&sections));
 char *text=cJSON_PrintUnformatted(result);if(text){puts(text);free(text);exit_code=core_structural_nonlinear_frame_state(owner)->tick==(uint64_t)steps?0:3;}
done:
 if(!result){cJSON *error=cJSON_CreateObject();cJSON_AddStringToObject(error,"status","refused");cJSON_AddStringToObject(error,"diagnostic",d.message[0]?d.message:"Invalid nonlinear-frame request");char *text=cJSON_PrintUnformatted(error);if(text){puts(text);free(text);}cJSON_Delete(error);}
 cJSON_Delete(request);cJSON_Delete(result);core_structural_nonlinear_frame_destroy(owner);free(m);return exit_code;
}
