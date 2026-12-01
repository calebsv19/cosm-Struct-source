/* Read-only loaded-equilibrium modal probe. No app eigensolver/integrator. */
#include "../document/document_internal.h"
#include "core_structural_loaded_frame.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void vector(cJSON *o,const char *key,const double *v,size_t n){cJSON_AddItemToObject(o,key,cJSON_CreateDoubleArray(v,(int)n));}
int main(int argc,char **argv){
 CoreStructuralDiagnostic d={0};CoreStructuralModel *m=calloc(1,sizeof(*m));CoreStructuralLoadedFrame *owner=NULL;CoreStructuralModalResult *modes=calloc(1,sizeof(*modes));uint64_t fingerprint=0;cJSON *request=NULL,*result=NULL;int code=2;
 if(argc!=3||!m||!modes||!ss_document_read(argv[1],m,&fingerprint,&d))goto done;
 FILE *file=fopen(argv[2],"rb");if(!file)goto done;char *bytes=calloc(1048577,1);if(!bytes){fclose(file);goto done;}size_t size=fread(bytes,1,1048576,file);bool complete=!ferror(file)&&feof(file);fclose(file);request=complete?cJSON_ParseWithLength(bytes,size):NULL;free(bytes);if(!request)goto done;
 const char *keys[]={"excitation","masses"};double excitation[384];CoreStructuralFrameInertia masses={0};
 if(!ss_json_object(request,keys,2)||!ss_json_vector(request,"excitation",excitation,3*m->node_count)||!ss_json_inertia(cJSON_GetObjectItemCaseSensitive(request,"masses"),&masses))goto done;
 CoreStructuralTransientSettings settings={.001,1.,0.,1};
 if(core_structural_loaded_frame_create(m,&masses,&settings,excitation,3*m->node_count,&owner,&d)!=CORE_STRUCTURAL_OK)goto done;
 const CoreStructuralDynamicView *v=core_structural_loaded_frame_operators(owner);size_t n=v->free_coordinates,f=v->coordinates,count=n<16?n:16;
 if(core_structural_loaded_frame_modes(owner,count,modes,&d)!=CORE_STRUCTURAL_OK)goto done;
 result=cJSON_CreateObject();cJSON_AddStringToObject(result,"schema","structural_sim_confidence_modes_v1");cJSON_AddStringToObject(result,"status","completed");cJSON_AddNumberToObject(result,"free_coordinates",(double)n);cJSON_AddNumberToObject(result,"mass_kg",v->mass_kg);
 vector(result,"stiffness",v->stiffness,n*n);vector(result,"mass",v->mass,n*n);vector(result,"force",v->force,n);
 cJSON *order=cJSON_AddArrayToObject(result,"full_order"),*map=cJSON_AddArrayToObject(result,"expansion"),*bank=cJSON_AddArrayToObject(result,"modes");
 for(size_t i=0;i<f;i++){cJSON *e=cJSON_CreateObject();cJSON_AddStringToObject(e,"id",v->order[i].id);cJSON_AddNumberToObject(e,"component",v->order[i].component);cJSON_AddItemToArray(order,e);cJSON *row=cJSON_CreateArray();for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++){double term[2]={(double)v->map_columns[p],v->map_values[p]};cJSON_AddItemToArray(row,cJSON_CreateDoubleArray(term,2));}cJSON_AddItemToArray(map,row);}
 for(size_t i=0;i<count;i++){cJSON *e=cJSON_CreateObject();cJSON_AddNumberToObject(e,"rank",(double)i+1);cJSON_AddNumberToObject(e,"frequency_hz",modes->frequency_hz[i]);cJSON_AddNumberToObject(e,"eigenvalue",modes->eigenvalue[i]);cJSON_AddNumberToObject(e,"relative_residual",modes->relative_residual[i]);vector(e,"vector",modes->vectors[i],n);cJSON_AddItemToArray(bank,e);}
 code=0;
done:
 if(!result){result=cJSON_CreateObject();cJSON_AddStringToObject(result,"status","refused");cJSON_AddStringToObject(result,"diagnostic",d.message[0]?d.message:"Invalid confidence modal request");}
 char *text=cJSON_PrintUnformatted(result);if(text){puts(text);free(text);}else code=2;
 cJSON_Delete(request);cJSON_Delete(result);core_structural_loaded_frame_destroy(owner);free(modes);free(m);return code;
}
