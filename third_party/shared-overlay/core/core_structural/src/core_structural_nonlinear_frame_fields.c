#include "core_structural_nonlinear_frame_internal.h"
#include <math.h>
#include <string.h>
CoreStructuralStatus core_structural_nonlinear_frame_fields(CoreStructuralNonlinearFrame *o,CoreStructuralNonlinearFields *out,CoreStructuralDiagnostic *d){
 if(!o||!out)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing nonlinear field output");
 CoreStructuralStatus status=sn_evaluate(o,o->accepted.u,d);if(status!=CORE_STRUCTURAL_OK)return status;
 CoreStructuralNonlinearFields value={0};CoreStructuralTransientForces *r=&value.forces;const SlWork *w=&o->work;
 const CoreStructuralModel *m=w->model;const CoreStructuralDynamicView *v=w->view;size_t f=v->coordinates;
 r->count=f;memcpy(r->u,w->u,f*sizeof(double));memcpy(r->elastic,w->g,f*sizeof(double));sn_expand(v,o->accepted.v,r->v);sn_expand(v,o->accepted.a,r->a);
 double norm=0,scale=1;
 for(size_t i=0;i<f;i++){
  r->applied[i]=o->held[i]+o->accepted.load_factor*o->loaded->motion->full_f[i];
  for(size_t j=0;j<f;j++){
   r->inertial[i]+=o->loaded->motion->full_m[i*f+j]*r->a[j];
   r->damping[i]+=(o->loaded->motion->settings.alpha_m*o->loaded->motion->full_m[i*f+j]+o->loaded->motion->settings.beta_k*o->loaded->motion->full_k[i*f+j])*r->v[j];
  }
  r->constraint[i]=r->elastic[i]+r->inertial[i]+r->damping[i]-r->applied[i];
  scale=fmax(scale,fabs(r->elastic[i])+fabs(r->inertial[i])+fabs(r->damping[i])+fabs(r->applied[i]));
 }
 double projected[CORE_STRUCTURAL_TRANSIENT_FREE]={0};for(size_t i=0;i<f;i++)for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)projected[v->map_columns[p]]+=v->map_values[p]*r->constraint[i];
 for(size_t i=0;i<v->free_coordinates;i++)norm=fmax(norm,fabs(projected[i]));r->projected_relative_residual=norm/scale;
 value.members=m->member_count;
 for(size_t e=0;e<m->member_count;e++){
  const CoreStructuralMember *member=&m->members[e];size_t a=(size_t)cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),member->node_a),b=(size_t)cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),member->node_b),ia=3*w->node[a],ib=3*w->node[b];
  const CoreStructuralMaterial *mat=&m->materials[cs_find(m->materials,m->material_count,sizeof(m->materials[0]),member->material)];
  const CoreStructuralSection *sec=&m->sections[cs_find(m->sections,m->section_count,sizeof(m->sections[0]),member->section)];
  double rx=m->nodes[b].x_m-m->nodes[a].x_m,ry=m->nodes[b].y_m-m->nodes[a].y_m,L=hypot(rx,ry),dx=r->u[ib]-r->u[ia],dy=r->u[ib+1]-r->u[ia+1],l=hypot(rx+dx,ry+dy);
  double ext=(2*(rx*dx+ry*dy)+dx*dx+dy*dy)/(l+L),phi=atan2(rx*(ry+dy)-ry*(rx+dx),rx*(rx+dx)+ry*(ry+dy));
  double qa=r->u[ia+2]-phi,qb=r->u[ib+2]-phi,A=sec->width_m*sec->height_m,I=A*sec->height_m*sec->height_m/12,k=mat->youngs_modulus_pa*I/L,N=mat->youngs_modulus_pa*A/L*ext,Ma=k*(4*qa+2*qb),Mb=k*(2*qa+4*qb);
  if(o->loaded->brace[e]){
   CoreStructuralBraceResponse brace;status=core_structural_brace_response(mat->youngs_modulus_pa*A/L,ext,o->loaded->slack[e],&brace,d);if(status!=CORE_STRUCTURAL_OK)return status;
   N=brace.force_n;Ma=Mb=0;value.brace_state[e]=brace.taut?2:1;value.brace_margin_m[e]=brace.margin_m;
   value.member_energy_j[e]=brace.energy_j;
  }
  strcpy(value.member_id[e],member->id);value.extension_m[e]=ext;value.chord_rotation_rad[e]=phi;value.axial_force_n[e]=N;
  value.end_rotation_rad[e][0]=qa;value.end_rotation_rad[e][1]=qb;value.end_moment_nm[e][0]=Ma;value.end_moment_nm[e][1]=Mb;
  if(!o->loaded->brace[e])value.member_energy_j[e]=.5*N*ext+.5*(Ma*qa+Mb*qb);
  value.max_end_stress_pa[e]=fabs(N/A)+fmax(fabs(Ma),fabs(Mb))*.5*sec->height_m/I;
 }
 value.connections=m->connection_count;
 if(value.connections>CORE_STRUCTURAL_LOADED_MEMBERS)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Nonlinear connection recovery capacity");
 for(size_t i=0;i<m->connection_count;i++){
  const CoreStructuralConnection *joint=&m->connections[i];strcpy(value.connection_id[i],joint->id);
  size_t a=3*w->node[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),joint->node_a)],b=3*w->node[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),joint->node_b)];
  for(size_t j=0;j<3;j++)if(joint->dof_mask&(1u<<j)){
   double delta=r->u[b+j]-r->u[a+j];value.joint_delta[i][j]=delta;
   if(joint->kind==CORE_STRUCTURAL_ELASTIC){double force=joint->stiffness[j]*delta;value.joint_force[i][j]=force;value.joint_energy_j[i]+=.5*force*delta;}
  }
 }
 *out=value;if(d)memset(d,0,sizeof(*d));return CORE_STRUCTURAL_OK;
}
