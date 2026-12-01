#include "core_structural_plastic_frame_internal.h"
#include <math.h>
#include <string.h>
void cs_plastic_frame_member(const CoreStructuralPlasticFrameModel *m,size_t e,CoreStructuralFiberBeamModel *b,double *c,double *s){
 memset(b,0,sizeof(*b));const CoreStructuralPlasticFrameMember *v=&m->member[e];double dx=m->x_m[v->node_b]-m->x_m[v->node_a],dy=m->y_m[v->node_b]-m->y_m[v->node_a],L=hypot(dx,dy);*c=dx/L;*s=dy/L;b->elements=1;b->fibers=m->fibers;b->length_m[0]=L;memcpy(b->fiber_y_m,v->fiber_y_m,sizeof(v->fiber_y_m));memcpy(b->fiber_area_m2,v->fiber_area_m2,sizeof(v->fiber_area_m2));memcpy(b->material,v->material,sizeof(v->material));
}
CoreStructuralStatus cs_plastic_frame_evaluate(const CoreStructuralPlasticFrameModel *m,const CoreStructuralPlasticFrameTarget *target,CsFiberWork *w,double ends[8][6],CoreStructuralDiagnostic *d){
 if(m->corotational){CoreStructuralStatus status=cs_corotational_evaluate(m,target,w,ends,d);if(status!=CORE_STRUCTURAL_OK)return status;return cs_frame_stability_gate(m,w,NULL,d);}
 CoreStructuralFiberBeamResult *r=&w->result;memset(w->stiffness,0,sizeof(w->stiffness));memset(r->internal,0,sizeof(r->internal));memset(r->reaction,0,sizeof(r->reaction));r->elastic_energy_j=r->hardening_energy_j=r->dissipation_j=r->internal_work_j=r->residual_n=r->residual_nm=0;
 for(size_t e=0;e<m->members;e++){
  CoreStructuralFiberBeamModel b;double c,s;cs_plastic_frame_member(m,e,&b,&c,&s);size_t map[6]={3*m->member[e].node_a,3*m->member[e].node_a+1,3*m->member[e].node_a+2,3*m->member[e].node_b,3*m->member[e].node_b+1,3*m->member[e].node_b+2};double T[6][6]={{0}};map[2]=cs_pf_rotation(m,e,0);map[5]=cs_pf_rotation(m,e,1);
  for(size_t i=0;i<2;i++){size_t a=3*i;T[a][a]=T[a+1][a+1]=c;T[a][a+1]=s;T[a+1][a]=-s;T[a+2][a+2]=1;}
  CsFiberWork local={0};CoreStructuralFiberBeamTarget zero={0};local.result.step=r->step;local.result.elements=1;local.result.fibers=m->fibers;
  for(size_t i=0;i<6;i++)for(size_t j=0;j<6;j++)local.result.displacement[i]+=T[i][j]*r->displacement[map[j]];
  for(size_t i=0;i<2*m->fibers;i++)local.points[i]=w->points[2*e*m->fibers+i];
  CoreStructuralStatus status=cs_fiber_evaluate(&b,&zero,&local,d);if(status!=CORE_STRUCTURAL_OK)return status;
  for(size_t i=0;i<2*m->fibers;i++){size_t p=2*e*m->fibers+i;w->trials[p]=local.trials[i];r->material[p]=local.result.material[i];}
  for(size_t g=0;g<2;g++){size_t p=2*e+g;r->axial_strain[p]=local.result.axial_strain[g];r->curvature_per_m[p]=local.result.curvature_per_m[g];r->axial_force_n[p]=local.result.axial_force_n[g];r->moment_nm[p]=local.result.moment_nm[g];}
  r->elastic_energy_j+=local.result.elastic_energy_j;r->hardening_energy_j+=local.result.hardening_energy_j;r->dissipation_j+=local.result.dissipation_j;r->internal_work_j+=local.result.internal_work_j;
  for(size_t i=0;i<6;i++){
   if(ends)ends[e][i]=local.result.internal[i];
   for(size_t a=0;a<6;a++){r->internal[map[a]]+=T[i][a]*local.result.internal[i];for(size_t j=0;j<6;j++)for(size_t z=0;z<6;z++)w->stiffness[map[a]][map[z]]+=T[i][a]*local.stiffness[i][j]*T[j][z];}
  }
 }
 CoreStructuralStatus joint_status=cs_pf_joints(m,w,d);if(joint_status!=CORE_STRUCTURAL_OK)return joint_status;
 for(size_t i=0;i<3*(m->nodes+m->joints);i++){
  r->applied[i]=target->load[i];double residual=r->internal[i]-r->applied[i];if(!isfinite(residual))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Plastic frame assembled overflow");
  for(size_t j=0;j<3*(m->nodes+m->joints);j++)if(!isfinite(w->stiffness[i][j]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Plastic frame tangent overflow");
  if(m->fixed[i])r->reaction[i]=residual;else if(i%3==2)r->residual_nm=fmax(r->residual_nm,fabs(residual));else r->residual_n=fmax(r->residual_n,fabs(residual));
 }
 if(!isfinite(r->elastic_energy_j)||!isfinite(r->hardening_energy_j)||!isfinite(r->dissipation_j)||!isfinite(r->internal_work_j))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Plastic frame integrated energy overflow");return CORE_STRUCTURAL_OK;
}
