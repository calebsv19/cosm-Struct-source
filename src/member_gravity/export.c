/* Authoring projection through existing shared gravity compiler, no solve. */
#include "../document/document_internal.h"
#include "core_structural_dynamic.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void vector(cJSON *o,const char *key,const double *v,size_t n){cJSON_AddItemToObject(o,key,cJSON_CreateDoubleArray(v,(int)n));}
int main(int argc,char **argv){
 CoreStructuralDiagnostic d={0};CoreStructuralModel *m=calloc(1,sizeof(*m));CoreStructuralFrameOperators *owner=NULL;uint64_t fingerprint=0;cJSON *result=NULL;int code=2;
 if(argc!=2||!m||!ss_document_read(argv[1],m,&fingerprint,&d))goto done;
 m->load_count=0;m->gravity_m_s2[0]=m->gravity_m_s2[2]=0;m->gravity_m_s2[1]=-9.80665;
 if(core_structural_frame_operators_build(m,NULL,&owner,&d)!=CORE_STRUCTURAL_OK)goto done;
 const CoreStructuralFrameOperatorView *v=core_structural_frame_operators_view(owner);double zero[CORE_STRUCTURAL_FRAME_DYNAMIC_COORDINATES]={0};
 result=cJSON_CreateObject();cJSON_AddStringToObject(result,"schema","structural_sim_member_gravity_projection_v1");cJSON_AddStringToObject(result,"status","completed");cJSON_AddNumberToObject(result,"member_mass_kg",v->member_mass_kg);vector(result,"gravity_m_s2",m->gravity_m_s2,3);vector(result,"force",v->force,v->coordinates);
 cJSON *order=cJSON_AddArrayToObject(result,"full_order"),*members=cJSON_AddArrayToObject(result,"members");
 for(size_t i=0;i<v->coordinates;i++){cJSON *e=cJSON_CreateObject();cJSON_AddStringToObject(e,"id",v->order[i].id);cJSON_AddNumberToObject(e,"component",v->order[i].component);cJSON_AddItemToArray(order,e);}
 for(size_t i=0;i<m->member_count;i++){
  double u[6],end[6];if(core_structural_frame_operators_member(owner,m->members[i].id,zero,v->coordinates,u,end)!=CORE_STRUCTURAL_OK)goto done;
  for(size_t j=0;j<6;j++)end[j]=-end[j];
  cJSON *e=cJSON_CreateObject();cJSON_AddStringToObject(e,"id",m->members[i].id);vector(e,"local_equivalent_gravity",end,6);cJSON_AddItemToArray(members,e);
 }
 code=0;
done:
 if(code!=0){cJSON_Delete(result);result=cJSON_CreateObject();cJSON_AddStringToObject(result,"status","refused");cJSON_AddStringToObject(result,"diagnostic",d.message[0]?d.message:"Invalid member gravity authoring model");}
 char *text=cJSON_PrintUnformatted(result);if(text){puts(text);free(text);}else code=2;
 cJSON_Delete(result);core_structural_frame_operators_destroy(owner);free(m);return code;
}
