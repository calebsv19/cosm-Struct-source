#include "../document/document_internal.h"
#include "core_structural_loaded_frame.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
static void vector(cJSON *o,const char *key,const double *v,size_t n){cJSON_AddItemToObject(o,key,cJSON_CreateDoubleArray(v,(int)n));}
static cJSON *sample(CoreStructuralLoadedFrame *owner){
 const CoreStructuralTransientState *s=core_structural_loaded_frame_state(owner);size_t n=s->physical.coordinates;cJSON *o=cJSON_CreateObject();
 cJSON_AddNumberToObject(o,"tick",(double)s->tick);cJSON_AddNumberToObject(o,"time_s",s->physical.time);
 vector(o,"u",s->physical.u,n);vector(o,"v",s->physical.v,n);vector(o,"a",s->physical.a,n);
 cJSON_AddNumberToObject(o,"incremental_strain_energy_j",s->physical.strain_energy_j);cJSON_AddNumberToObject(o,"kinetic_energy_j",s->physical.kinetic_energy_j);
 cJSON_AddNumberToObject(o,"external_work_j",s->external_work_j);cJSON_AddNumberToObject(o,"damping_work_j",s->dissipated_work_j);cJSON_AddNumberToObject(o,"energy_defect_j",s->energy_balance_j);cJSON_AddNumberToObject(o,"relative_residual",s->physical.relative_residual);return o;
}
int main(int argc,char **argv){
 CoreStructuralDiagnostic d={0};CoreStructuralModel *m=calloc(1,sizeof(*m));CoreStructuralLoadedFrame *owner=NULL;CoreStructuralModalResult *modes=calloc(1,sizeof(*modes));uint64_t fingerprint=0;cJSON *request=NULL,*result=NULL;int exit_code=2;
 if(argc!=3||!m||!modes||!ss_document_read(argv[1],m,&fingerprint,&d))goto done;
 FILE *file=fopen(argv[2],"rb");if(!file)goto done;char *bytes=calloc(1048577,1);if(!bytes){fclose(file);goto done;}size_t size=fread(bytes,1,1048576,file);bool complete=!ferror(file)&&feof(file);fclose(file);request=complete?cJSON_ParseWithLength(bytes,size):NULL;free(bytes);if(!request)goto done;
 const char *keys[]={"excitation","masses","dt_s","steps","sample_every"};double dt=0,steps=0,stride=0;
 if(!ss_json_object(request,keys,5)||!ss_json_number(request,"dt_s",&dt)||!ss_json_number(request,"steps",&steps)||!ss_json_number(request,"sample_every",&stride)||dt<.0001||dt>.002||steps<1||steps>8000||floor(steps)!=steps||stride<1||floor(stride)!=stride||1+steps/stride>201)goto done;
 double excitation[384];if(!ss_json_vector(request,"excitation",excitation,3*m->node_count))goto done;
 CoreStructuralFrameInertia masses={0};if(!ss_json_inertia(cJSON_GetObjectItemCaseSensitive(request,"masses"),&masses))goto done;
 CoreStructuralTransientSettings settings={dt,1.,0.,(uint64_t)steps};
 if(core_structural_loaded_frame_create(m,&masses,&settings,excitation,3*m->node_count,&owner,&d)!=CORE_STRUCTURAL_OK)goto done;
 size_t requested=core_structural_loaded_frame_operators(owner)->free_coordinates;requested=requested<12?requested:12;
 if(core_structural_loaded_frame_modes(owner,requested,modes,&d)!=CORE_STRUCTURAL_OK)goto done;
 result=cJSON_CreateObject();cJSON_AddStringToObject(result,"schema","structural_sim_loaded_frame_result_v1");cJSON_AddStringToObject(result,"status","completed");cJSON_AddStringToObject(result,"scope","Linear perturbations about elastic corotational equilibrium; reference consistent mass; no finite-amplitude stress history");
 const CoreStructuralDynamicView *v=core_structural_loaded_frame_operators(owner);const CoreStructuralLoadedEquilibrium *eq=core_structural_loaded_frame_equilibrium(owner);size_t n=v->free_coordinates,f=v->coordinates;
 cJSON_AddNumberToObject(result,"free_coordinates",(double)n);cJSON_AddNumberToObject(result,"mass_kg",v->mass_kg);
 vector(result,"equilibrium_u",eq->displacement,f);vector(result,"equilibrium_internal",eq->internal,f);vector(result,"equilibrium_constraint",eq->reaction,f);cJSON_AddNumberToObject(result,"held_energy_j",eq->energy_j);cJSON_AddNumberToObject(result,"equilibrium_force_residual_n",eq->residual_n);cJSON_AddNumberToObject(result,"equilibrium_moment_residual_nm",eq->residual_nm);cJSON_AddNumberToObject(result,"newton_iterations",(double)eq->iterations);
 vector(result,"stiffness",v->stiffness,n*n);vector(result,"mass",v->mass,n*n);vector(result,"force",v->force,n);
 cJSON *order=cJSON_AddArrayToObject(result,"full_order"),*map=cJSON_AddArrayToObject(result,"expansion"),*frequencies=cJSON_AddArrayToObject(result,"modes");
 for(size_t i=0;i<f;i++){cJSON *entry=cJSON_CreateObject();cJSON_AddStringToObject(entry,"id",v->order[i].id);cJSON_AddNumberToObject(entry,"component",v->order[i].component);cJSON_AddItemToArray(order,entry);cJSON *row=cJSON_CreateArray();for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++){double term[2]={(double)v->map_columns[p],v->map_values[p]};cJSON_AddItemToArray(row,cJSON_CreateDoubleArray(term,2));}cJSON_AddItemToArray(map,row);}
 for(size_t i=0;i<requested;i++){cJSON *entry=cJSON_CreateObject();cJSON_AddNumberToObject(entry,"frequency_hz",modes->frequency_hz[i]);vector(entry,"vector",modes->vectors[i],n);cJSON_AddItemToArray(frequencies,entry);}
 cJSON *samples=cJSON_AddArrayToObject(result,"samples");cJSON_AddItemToArray(samples,sample(owner));double peak=0,defect=0;uint64_t peak_tick=0;
 for(uint64_t tick=0;tick<(uint64_t)steps;tick++){
  double time=(double)(tick+1)*dt,x=time/.12,factor=0;if(time<.12)factor=x*x*x*(10-15*x+6*x*x);else if(time<.24){x=(time-.12)/.12;factor=1-x*x*x*(10-15*x+6*x*x);}
  if(core_structural_loaded_frame_step(owner,tick,factor,&d)!=CORE_STRUCTURAL_OK){cJSON_SetValuestring(cJSON_GetObjectItemCaseSensitive(result,"status"),"stopped");cJSON_AddNumberToObject(result,"attempted_tick",(double)tick+1);break;}
  const CoreStructuralTransientState *s=core_structural_loaded_frame_state(owner);defect=fmax(defect,fabs(s->energy_balance_j));
  for(size_t i=0;i<f;i++)if(v->order[i].component<2){double value=0;for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)value+=v->map_values[p]*s->physical.u[v->map_columns[p]];if(fabs(value)>peak){peak=fabs(value);peak_tick=s->tick;}}
  if((tick+1)%(uint64_t)stride==0||tick+1==(uint64_t)steps)cJSON_AddItemToArray(samples,sample(owner));
 }
 cJSON_AddNumberToObject(result,"completed_ticks",(double)core_structural_loaded_frame_state(owner)->tick);cJSON_AddNumberToObject(result,"peak_incremental_translation_m",peak);cJSON_AddNumberToObject(result,"peak_tick",(double)peak_tick);cJSON_AddNumberToObject(result,"maximum_energy_defect_j",defect);cJSON_AddStringToObject(result,"diagnostic",d.message);cJSON_AddItemToObject(result,"final",sample(owner));
 char *text=cJSON_PrintUnformatted(result);if(text){puts(text);free(text);exit_code=core_structural_loaded_frame_state(owner)->tick==(uint64_t)steps?0:3;}
done:
 if(!result){cJSON *error=cJSON_CreateObject();cJSON_AddStringToObject(error,"status","refused");cJSON_AddStringToObject(error,"diagnostic",d.message[0]?d.message:"Invalid loaded-frame request");char *text=cJSON_PrintUnformatted(error);if(text){puts(text);free(text);}cJSON_Delete(error);}
 cJSON_Delete(request);cJSON_Delete(result);core_structural_loaded_frame_destroy(owner);free(modes);free(m);return exit_code;
}
