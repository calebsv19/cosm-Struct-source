#include "beam_document.h"
#include <math.h>
#include <stdio.h>
cJSON *ss_material_beam_run(const SSMaterialBeam *b,const cJSON *commands,CoreStructuralDiagnostic *d){
 int count=cJSON_GetArraySize(commands);if(!cJSON_IsArray(commands)||count<1||count>64)goto invalid;
 double force[64],temperature[64],gradient[64];for(int i=0;i<count;i++)if(!ss_material_beam_controls(cJSON_GetArrayItem(commands,i),b->support,&force[i],&temperature[i],&gradient[i]))goto invalid;
 CoreStructuralFiberBeamModel model;CoreStructuralFiberThermalLaw law;ss_material_beam_model(&b->profile,b->support,&model,&law);CoreStructuralFiberBeam *owner=NULL;
 if(core_structural_fiber_beam_create_thermal(&model,&law,&owner,d)!=CORE_STRUCTURAL_OK)return NULL;
 cJSON *o=cJSON_CreateObject(),*frames=cJSON_AddArrayToObject(o,"frames");cJSON_AddStringToObject(o,"schema","structural_sim_material_beam_result_v1");cJSON_AddItemToObject(o,"material_assignment",ss_material_assignment_json(&b->profile));cJSON_AddBoolToObject(o,"physical_time_advance",false);
 uint64_t step=0;for(int i=0;i<count;i++){
  CoreStructuralFiberBeamTarget target={0};CoreStructuralFiberTemperature t={0};target.load[4]=-force[i];for(unsigned j=0;j<32;j++)t.kelvin[j]=273.15+temperature[i]+gradient[i]*model.fiber_y_m[j%16]/.1;
  CoreStructuralFiberBeamResult r={0};if(core_structural_fiber_beam_step_thermal(owner,step,&target,&t,64,NULL,NULL,&r,d)!=CORE_STRUCTURAL_OK){cJSON_Delete(o);core_structural_fiber_beam_destroy(owner);return NULL;}step=r.step;
  cJSON *v=cJSON_CreateObject();cJSON_AddItemToArray(frames,v);cJSON_AddNumberToObject(v,"step",(double)step);cJSON_AddNumberToObject(v,"force_n",force[i]);cJSON_AddNumberToObject(v,"temperature_c",temperature[i]);cJSON_AddNumberToObject(v,"gradient_k",gradient[i]);cJSON_AddItemToObject(v,"displacement",cJSON_CreateDoubleArray(r.displacement,9));cJSON_AddNumberToObject(v,"elastic_energy_j",r.elastic_energy_j);cJSON_AddNumberToObject(v,"hardening_energy_j",r.hardening_energy_j);cJSON_AddNumberToObject(v,"dissipation_j",r.dissipation_j);
  double peak=0,q=0;cJSON *points=cJSON_AddArrayToObject(v,"material_points");for(unsigned j=0;j<64;j++){cJSON *p=cJSON_CreateObject();cJSON_AddItemToArray(points,p);cJSON_AddNumberToObject(p,"stress_pa",r.material[j].stress_pa);cJSON_AddNumberToObject(p,"mechanical_strain",r.material[j].strain);cJSON_AddNumberToObject(p,"plastic_strain",r.material[j].plastic_strain);cJSON_AddNumberToObject(p,"accumulated_plastic_strain",r.material[j].accumulated_plastic_strain);peak=fmax(peak,fabs(r.material[j].stress_pa));q=fmax(q,r.material[j].accumulated_plastic_strain);}cJSON_AddNumberToObject(v,"peak_stress_pa",peak);cJSON_AddNumberToObject(v,"peak_accumulated_plastic_strain",q);
 }
 core_structural_fiber_beam_destroy(owner);return o;
 invalid:d->status=CORE_STRUCTURAL_INVALID_ARGUMENT;snprintf(d->message,sizeof(d->message),"Expected1..64 bounded force/temperature/gradient commands");return NULL;
}
