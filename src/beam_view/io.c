#include "history.h"
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdlib.h>
#include <stdio.h>
#include <errno.h>
bool ss_beam_open_cancel(SSBeamHistory **accepted,const char *path,CoreStructuralFiberBeamCancel cancel,void *context,char error[192]){
 if(!accepted||!path||!error)return false;
 snprintf(error,192,"Cannot read a regular beam document within document byte bound; previous history retained");
 int fd=open(path,O_RDONLY|O_NONBLOCK|O_NOFOLLOW);if(fd<0)return false;
 struct stat st;if(fstat(fd,&st)||!S_ISREG(st.st_mode)||st.st_size<=0||st.st_size>SS_BEAM_FROZEN_BYTES){close(fd);return false;}
 size_t size=(size_t)st.st_size,used=0;char *bytes=malloc(size+1);if(!bytes){close(fd);return false;}
 while(used<size){ssize_t n=read(fd,bytes+used,size-used);if(n<0&&errno==EINTR)continue;if(n<=0)break;used+=(size_t)n;}
 char extra;ssize_t tail=read(fd,&extra,1);struct stat after;bool stable=!fstat(fd,&after)&&after.st_size==st.st_size&&after.st_mtimespec.tv_sec==st.st_mtimespec.tv_sec&&after.st_mtimespec.tv_nsec==st.st_mtimespec.tv_nsec;close(fd);
 bool ok=used==size&&tail==0&&stable&&ss_beam_replace_cancel(accepted,bytes,size,cancel,context,error);free(bytes);return ok;
}
static void array(cJSON *root,const char *key,const double *values,size_t n){cJSON_AddItemToObject(root,key,cJSON_CreateDoubleArray(values,(int)n));}
cJSON *ss_beam_result_json(const SSBeamHistory *h,size_t frame){
 if(!h||frame>=h->count)return NULL;
 const CoreStructuralFiberBeamResult *r=&h->result[frame];cJSON *o=cJSON_CreateObject();if(!o)return NULL;
 cJSON_AddStringToObject(o,"schema","structural_sim_beam_frame_v1");cJSON_AddStringToObject(o,"title",h->title);cJSON_AddStringToObject(o,"source_sha256",h->sha256);cJSON_AddStringToObject(o,"label",h->label[frame]);cJSON_AddStringToObject(o,"core_version",core_structural_version());
 cJSON_AddNumberToObject(o,"frame",(double)frame);cJSON_AddNumberToObject(o,"accepted_step",(double)r->step);cJSON_AddBoolToObject(o,"thermal",h->thermal);cJSON_AddNumberToObject(o,"count",(double)h->count);
 size_t dofs=3*(h->model.elements+1),sections=2*h->model.elements;
 array(o,"displacement",r->displacement,dofs);array(o,"applied",r->applied,dofs);array(o,"internal",r->internal,dofs);array(o,"reaction",r->reaction,dofs);
 array(o,"axial_strain",r->axial_strain,sections);array(o,"curvature_per_m",r->curvature_per_m,sections);array(o,"axial_force_n",r->axial_force_n,sections);array(o,"moment_nm",r->moment_nm,sections);
 const char *energies[]={"elastic_energy_j","hardening_energy_j","dissipation_j","constitutive_work_j"};double value[]={r->elastic_energy_j,r->hardening_energy_j,r->dissipation_j,r->internal_work_j};
 for(size_t i=0;i<4;i++)cJSON_AddNumberToObject(o,energies[i],value[i]);
 cJSON_AddNumberToObject(o,"iterations",(double)r->iterations);cJSON_AddNumberToObject(o,"residual_n",r->residual_n);cJSON_AddNumberToObject(o,"residual_nm",r->residual_nm);cJSON_AddNumberToObject(o,"correction_m",r->correction_m);cJSON_AddNumberToObject(o,"correction_rad",r->correction_rad);
 cJSON *points=cJSON_AddArrayToObject(o,"points");
 for(size_t p=0;p<sections*h->model.fibers;p++){
  const CoreStructuralUniaxialState *state=&r->material[p];cJSON *point=cJSON_CreateObject();cJSON_AddItemToArray(points,point);
  cJSON_AddNumberToObject(point,"section",(double)(p/h->model.fibers));cJSON_AddNumberToObject(point,"fiber",(double)(p%h->model.fibers));
  cJSON_AddNumberToObject(point,"material_step",(double)state->step);
  cJSON_AddNumberToObject(point,"elastic_energy_j_m3",state->elastic_energy_j_m3);cJSON_AddNumberToObject(point,"hardening_energy_j_m3",state->hardening_energy_j_m3);cJSON_AddNumberToObject(point,"dissipation_j_m3",state->dissipation_j_m3);cJSON_AddNumberToObject(point,"work_j_m3",state->work_j_m3);
  cJSON_AddNumberToObject(point,"stress_pa",state->stress_pa);cJSON_AddNumberToObject(point,"plastic_strain",state->plastic_strain);cJSON_AddNumberToObject(point,"accumulated_plastic_strain",state->accumulated_plastic_strain);
  cJSON_AddNumberToObject(point,"mechanical_strain",state->strain);cJSON_AddNumberToObject(point,"thermal_strain",r->thermal_strain[p]);cJSON_AddNumberToObject(point,"total_strain",state->strain+r->thermal_strain[p]);
  if(h->thermal)cJSON_AddNumberToObject(point,"temperature_k",r->temperature_k[p]);else cJSON_AddNullToObject(point,"temperature_k");
 }
 if(h->frozen){
  cJSON_AddBoolToObject(o,"frozen",true);cJSON_AddBoolToObject(o,"physical_time_advance",false);
  cJSON_AddNumberToObject(o,"source_sample",(double)h->sample[frame]);cJSON_AddNumberToObject(o,"time_num",(double)h->time_num[frame]);cJSON_AddNumberToObject(o,"time_den",(double)h->time_den[frame]);
  cJSON_AddItemToObject(o,"provenance",cJSON_Parse(h->provenance_json));
 }
 return o;
}

bool ss_beam_open(SSBeamHistory **accepted,const char *path,char error[192]){return ss_beam_open_cancel(accepted,path,NULL,NULL,error);}
