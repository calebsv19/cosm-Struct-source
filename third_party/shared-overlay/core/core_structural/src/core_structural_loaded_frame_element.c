#include "core_structural_loaded_frame_internal.h"
#include <math.h>
#include <string.h>
/* Differentiate basic elastic deformations [extension,theta_a-phi,theta_b-phi].
 * Material and geometric terms are both retained, as in the bounded existing
 * corotational owner, with exact rectangular EI instead of fiber quadrature. */
CoreStructuralStatus sl_evaluate(SlWork *w,const double *u,CoreStructuralDiagnostic *d){
 const CoreStructuralModel *m=w->model;size_t f=w->view->coordinates;
 memset(w->k,0,f*f*sizeof(double));memset(w->g,0,f*sizeof(double));w->energy=0;
 for(size_t e=0;e<m->member_count;e++){
  const CoreStructuralMember *v=&m->members[e];size_t a=(size_t)cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node_a),b=(size_t)cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node_b);
  size_t ix[6]={3*w->node[a],3*w->node[a]+1,3*w->node[a]+2,3*w->node[b],3*w->node[b]+1,3*w->node[b]+2};
  const CoreStructuralMaterial *mat=&m->materials[cs_find(m->materials,m->material_count,sizeof(m->materials[0]),v->material)];
  const CoreStructuralSection *sec=&m->sections[cs_find(m->sections,m->section_count,sizeof(m->sections[0]),v->section)];
  double rx=m->nodes[b].x_m-m->nodes[a].x_m,ry=m->nodes[b].y_m-m->nodes[a].y_m,L=hypot(rx,ry);
  double dux=u[ix[3]]-u[ix[0]],duy=u[ix[4]]-u[ix[1]],dx=rx+dux,dy=ry+duy,l=hypot(dx,dy),phi=atan2(rx*dy-ry*dx,rx*dx+ry*dy);
  double extension=(2*(rx*dux+ry*duy)+dux*dux+duy*duy)/(l+L),qa=u[ix[2]]-phi,qb=u[ix[5]]-phi;
  if(!isfinite(l)||l<.5*L||fabs(phi)>.25||fabs(extension/L)>.01||fabs(qa)>.1||fabs(qb)>.1)
   return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,v->id,"Loaded elastic chord/local-strain bound reached");
  double axial=mat->youngs_modulus_pa*sec->width_m*sec->height_m/L;
  double bending=mat->youngs_modulus_pa*sec->width_m*pow(sec->height_m,3)/(12*L);
  CoreStructuralBraceResponse brace={0};bool unilateral=w->brace&&w->brace[e];
  if(unilateral){
   if(w->slack[e]>.01*L)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,v->id,"Brace slack gap exceeds local extension bound");
   CoreStructuralStatus status=core_structural_brace_response(axial,extension,w->slack[e],&brace,d);if(status!=CORE_STRUCTURAL_OK)return status;
   bending=0;
  }
  double N=unilateral?brace.force_n:axial*extension,Ma=bending*(4*qa+2*qb),Mb=bending*(2*qa+4*qb),M=Ma+Mb,c=dx/l,s=dy/l;
  double J[3][6]={{-c,-s,0,c,s,0},{-s/l,c/l,1,s/l,-c/l,0},{-s/l,c/l,0,s/l,-c/l,1}};
  double basic[3]={N,Ma,Mb},kb[3][3]={{unilateral?brace.tangent_n_m:axial,0,0},{0,4*bending,2*bending},{0,2*bending,4*bending}};
  double Hl[2][2]={{s*s/l,-c*s/l},{-c*s/l,c*c/l}},Hp[2][2]={{2*c*s/(l*l),(s*s-c*c)/(l*l)},{(s*s-c*c)/(l*l),-2*c*s/(l*l)}};
  w->energy+=(unilateral?brace.energy_j:.5*axial*extension*extension)+2*bending*(qa*qa+qa*qb+qb*qb);
  for(size_t i=0;i<6;i++){
   for(size_t p=0;p<3;p++)w->g[ix[i]]+=J[p][i]*basic[p];
   for(size_t j=0;j<6;j++){
    double value=0;for(size_t p=0;p<3;p++)for(size_t q=0;q<3;q++)value+=J[p][i]*kb[p][q]*J[q][j];
    if(i%3!=2&&j%3!=2)value+=(i<3?-1:1)*(j<3?-1:1)*(N*Hl[i%3][j%3]-M*Hp[i%3][j%3]);
    w->k[ix[i]*f+ix[j]]+=value;
   }
  }
 }
 for(size_t i=0;i<m->connection_count;i++){
  const CoreStructuralConnection *v=&m->connections[i];if(v->kind!=CORE_STRUCTURAL_ELASTIC)continue;
  size_t a=3*w->node[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node_a)],b=3*w->node[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node_b)];
  for(size_t j=0;j<3;j++)if(v->dof_mask&(1u<<j)){
   double k=v->stiffness[j],delta=u[b+j]-u[a+j];w->energy+=.5*k*delta*delta;w->g[a+j]-=k*delta;w->g[b+j]+=k*delta;
   w->k[(a+j)*f+a+j]+=k;w->k[(b+j)*f+b+j]+=k;w->k[(a+j)*f+b+j]-=k;w->k[(b+j)*f+a+j]-=k;
  }
 }
 if(!isfinite(w->energy))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Loaded energy overflow");
 for(size_t i=0;i<f;i++)if(!isfinite(w->g[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Loaded force overflow");
 for(size_t i=0;i<f*f;i++)if(!isfinite(w->k[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Loaded tangent overflow");
 return CORE_STRUCTURAL_OK;
}
void sl_pullback(SlWork *w){
 const CoreStructuralDynamicView *v=w->view;size_t n=v->free_coordinates,f=v->coordinates;
 memset(w->reduced,0,n*n*sizeof(double));
 for(size_t i=0;i<f;i++)for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)
  for(size_t j=0;j<f;j++)for(size_t q=v->map_offsets[j];q<v->map_offsets[j+1];q++)
   w->reduced[v->map_columns[p]*n+v->map_columns[q]]+=v->map_values[p]*w->k[i*f+j]*v->map_values[q];
}
