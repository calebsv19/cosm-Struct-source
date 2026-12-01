/* App admission and serialization only; the numerical owner is core_structural. */
#include "command_internal.h"
#include "../materials/profile.h"
#include "../materials/beam_document.h"
#include "core_structural_softening.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static CoreStructuralStatus refuse(CoreStructuralDiagnostic *d,const char *text){d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"%s",text);return d->status;}
static cJSON *state_json(const CoreStructuralSofteningState *s,double tangent,double area,double length){
    cJSON *j=cJSON_CreateObject();if(!j)return NULL;
#define N(name,value) cJSON_AddNumberToObject(j,name,value)
    N("step",(double)s->step);N("strain",s->strain);N("maximum_strain",s->maximum_strain);N("plastic_strain",s->plastic_strain);N("damage",s->damage);N("stress_pa",s->stress_pa);N("tangent_pa",tangent);N("force_n",area*s->stress_pa);N("band_extension_m",length*s->strain);N("elastic_energy_j_m3",s->elastic_energy_j_m3);N("hardening_energy_j_m3",s->hardening_energy_j_m3);N("plastic_dissipation_j_m3",s->plastic_dissipation_j_m3);N("damage_dissipation_j_m3",s->damage_dissipation_j_m3);N("work_j_m3",s->work_j_m3);N("damage_dissipation_j_m2",s->damage_dissipation_j_m3*length);
#undef N
    cJSON_AddBoolToObject(j,"initiated",s->damage>0);cJSON_AddBoolToObject(j,"exhausted",s->damage==1);return j;
}
CoreStructuralStatus ss_softening_command(StructuralSimApp *a,const cJSON *args,cJSON **out,CoreStructuralDiagnostic *d){
    char resolved[SS_PATH_CAPACITY];const cJSON *path=cJSON_GetObjectItemCaseSensitive(args,"path"),*strains=cJSON_GetObjectItemCaseSensitive(args,"strains");
    if(!ss_resolve_model_path(a->input_root,path->valuestring,resolved,d))return d->status;
    cJSON *root=ss_experiment_read_json(resolved,d);if(!root)return d->status;
    const char *keys[]={"schema","title","geometry","material_profiles","material_assignments","damage","controls"},*gkeys[]={"band_length_m","area_m2"},*dkeys[]={"initiation_plastic_strain","fracture_energy_j_m2","source","notes"},*ckeys[]={"strain"};
    const cJSON *schema=cJSON_GetObjectItemCaseSensitive(root,"schema"),*title=cJSON_GetObjectItemCaseSensitive(root,"title"),*g=cJSON_GetObjectItemCaseSensitive(root,"geometry"),*damage=cJSON_GetObjectItemCaseSensitive(root,"damage"),*controls=cJSON_GetObjectItemCaseSensitive(root,"controls"),*source=cJSON_GetObjectItemCaseSensitive(damage,"source"),*notes=cJSON_GetObjectItemCaseSensitive(damage,"notes");
    SSMaterialProfile profile={0};CoreStructuralSofteningMaterial m={0};double area=0,initial=0;
    bool ok=ss_json_object(root,keys,7)&&cJSON_IsString(schema)&&!strcmp(schema->valuestring,"structural_sim_softening_experiment_v1")&&cJSON_IsString(title)&&title->valuestring[0]&&strlen(title->valuestring)<80&&ss_json_object(g,gkeys,2)&&ss_json_number(g,gkeys[0],&m.band_length_m)&&m.band_length_m>=.0001&&m.band_length_m<=1&&ss_json_number(g,gkeys[1],&area)&&area>=1e-8&&area<=1&&ss_json_object(damage,dkeys,4)&&ss_json_number(damage,dkeys[0],&m.initiation_plastic_strain)&&ss_json_number(damage,dkeys[1],&m.fracture_energy_j_m2)&&cJSON_IsString(source)&&source->valuestring[0]&&strlen(source->valuestring)<256&&cJSON_IsString(notes)&&notes->valuestring[0]&&strlen(notes->valuestring)<256&&ss_json_object(controls,ckeys,1)&&ss_json_number(controls,"strain",&initial)&&initial==0&&ss_material_assignment(root,"coupon",true,&profile,d);
    if(!ok){cJSON_Delete(root);return refuse(d,"Softening requires assigned steel coupon, bounded geometry, virgin control and explicit criterion/energy provenance");}
    m.youngs_modulus_pa=profile.uniaxial.youngs_modulus_pa;m.yield_stress_pa=profile.uniaxial.yield_stress_pa;m.hardening_modulus_pa=profile.uniaxial.hardening_modulus_pa;
    CoreStructuralSoftening *owner=NULL;CoreStructuralStatus status=core_structural_softening_create(&m,&owner,d);cJSON *result=NULL;
    if(status==CORE_STRUCTURAL_OK){
        result=cJSON_CreateObject();if(!result){status=CORE_STRUCTURAL_ALLOCATION_FAILED;goto done;}
        cJSON_AddStringToObject(result,"schema","structural_sim_softening_history_v1");cJSON_AddStringToObject(result,"law","tension_plastic_then_linear_damage_secant_v1");cJSON_AddStringToObject(result,"profile_id",profile.id);cJSON_AddStringToObject(result,"source",source->valuestring);cJSON_AddStringToObject(result,"notes",notes->valuestring);cJSON_AddStringToObject(result,"scope","Prescribed-strain material band only; illustrative unless calibrated; no beam equilibrium, compression, thermal damage, fatigue, member separation or topology change");
        double s0=m.yield_stress_pa+m.hardening_modulus_pa*m.initiation_plastic_strain;
        cJSON_AddNumberToObject(result,"initiation_strain",m.initiation_plastic_strain+s0/m.youngs_modulus_pa);cJSON_AddNumberToObject(result,"terminal_strain",m.initiation_plastic_strain+2*(m.fracture_energy_j_m2/s0)/m.band_length_m);cJSON_AddNumberToObject(result,"fracture_energy_j_m2",m.fracture_energy_j_m2);cJSON_AddNumberToObject(result,"band_length_m",m.band_length_m);cJSON_AddNumberToObject(result,"area_m2",area);
        cJSON *frames=cJSON_AddArrayToObject(result,"frames");if(!frames){status=CORE_STRUCTURAL_ALLOCATION_FAILED;goto done;}
        const cJSON *v=NULL;cJSON_ArrayForEach(v,strains){
            CoreStructuralSofteningTrial t;status=core_structural_softening_trial(owner,v->valuedouble,&t,d);if(status!=CORE_STRUCTURAL_OK)break;
            status=core_structural_softening_commit(owner,&t,d);if(status!=CORE_STRUCTURAL_OK)break;
            cJSON *frame=state_json(&t.state,t.tangent_pa,area,m.band_length_m);if(!frame){status=CORE_STRUCTURAL_ALLOCATION_FAILED;break;}cJSON_AddItemToArray(frames,frame);
        }
        if(status==CORE_STRUCTURAL_OK){CoreStructuralSofteningSnapshot snap;unsigned char b[152];status=core_structural_softening_snapshot(owner,&snap,d);if(status==CORE_STRUCTURAL_OK)status=core_structural_softening_encode(&snap,b,sizeof(b),d);if(status==CORE_STRUCTURAL_OK){char hex[305];for(size_t i=0;i<152;i++)snprintf(hex+2*i,3,"%02x",b[i]);cJSON_AddStringToObject(result,"final_checkpoint_hex",hex);}}
    }
done:
    core_structural_softening_destroy(owner);cJSON_Delete(root);
    if(status!=CORE_STRUCTURAL_OK){cJSON_Delete(result);return status;}
    *out=result;return CORE_STRUCTURAL_OK;
}
