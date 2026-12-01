#include "core_structural_plastic_frame_internal.h"
#include <math.h>
#include <string.h>
/* Basic deformations [extension,theta_a-phi,theta_b-phi]. Exact derivatives
 * of length/chord angle transform the existing small local fiber element. */
CoreStructuralStatus cs_corotational_evaluate(const CoreStructuralPlasticFrameModel *m,const CoreStructuralPlasticFrameTarget *target,CsFiberWork *w,double ends[8][6],CoreStructuralDiagnostic *d){
 CoreStructuralFiberBeamResult *r=&w->result;memset(w->stiffness,0,sizeof(w->stiffness));memset(r->internal,0,sizeof(r->internal));memset(r->reaction,0,sizeof(r->reaction));r->elastic_energy_j=r->hardening_energy_j=r->dissipation_j=r->internal_work_j=r->residual_n=r->residual_nm=0;
 for(size_t e=0;e<m->members;e++){
  CoreStructuralFiberBeamModel b;double c0,s0;cs_plastic_frame_member(m,e,&b,&c0,&s0);const CoreStructuralPlasticFrameMember *member=&m->member[e];size_t map[6]={3*member->node_a,3*member->node_a+1,cs_pf_rotation(m,e,0),3*member->node_b,3*member->node_b+1,cs_pf_rotation(m,e,1)};double L=b.length_m[0],dx=L*c0+r->displacement[map[3]]-r->displacement[map[0]],dy=L*s0+r->displacement[map[4]]-r->displacement[map[1]],l=hypot(dx,dy),phi=atan2(c0*dy-s0*dx,c0*dx+s0*dy);
  if(!isfinite(l)||l<.5*L||!isfinite(phi)||fabs(phi)>m->maximum_chord_rotation_rad)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Corotational chord length/rotation bound reached; stop before contact");
  double c=dx/l,s=dy/l,J[6][6]={{0}};J[3][0]=-c;J[3][1]=-s;J[3][3]=c;J[3][4]=s;
  for(unsigned k=0;k<2;k++){size_t z=k?5:2;J[z][0]=-s/l;J[z][1]=c/l;J[z][3]=s/l;J[z][4]=-c/l;J[z][z]=1;}
  CsFiberWork local={0};CoreStructuralFiberBeamTarget zero={0};local.result.step=r->step;local.result.elements=1;local.result.fibers=m->fibers;double dux=r->displacement[map[3]]-r->displacement[map[0]],duy=r->displacement[map[4]]-r->displacement[map[1]];local.result.displacement[3]=(2*L*(c0*dux+s0*duy)+dux*dux+duy*duy)/(l+L);local.result.displacement[2]=r->displacement[map[2]]-phi;local.result.displacement[5]=r->displacement[map[5]]-phi;
  for(size_t p=0;p<2*m->fibers;p++)local.points[p]=w->points[2*e*m->fibers+p];CoreStructuralStatus status=cs_fiber_evaluate(&b,&zero,&local,d);if(status!=CORE_STRUCTURAL_OK)return status;
  for(size_t p=0;p<2*m->fibers;p++){size_t n=2*e*m->fibers+p;w->trials[n]=local.trials[p];r->material[n]=local.result.material[p];}
  for(size_t g=0;g<2;g++){size_t n=2*e+g;r->axial_strain[n]=local.result.axial_strain[g];r->curvature_per_m[n]=local.result.curvature_per_m[g];r->axial_force_n[n]=local.result.axial_force_n[g];r->moment_nm[n]=local.result.moment_nm[g];}
  r->elastic_energy_j+=local.result.elastic_energy_j;r->hardening_energy_j+=local.result.hardening_energy_j;r->dissipation_j+=local.result.dissipation_j;r->internal_work_j+=local.result.internal_work_j;
  double N=local.result.internal[3],M=local.result.internal[2]+local.result.internal[5],Hl[2][2]={{s*s/l,-c*s/l},{-c*s/l,c*c/l}},Hp[2][2]={{2*c*s/(l*l),(s*s-c*c)/(l*l)},{(s*s-c*c)/(l*l),-2*c*s/(l*l)}};
  for(size_t a=0;a<6;a++){
   for(size_t i=0;i<6;i++){r->internal[map[a]]+=J[i][a]*local.result.internal[i];for(size_t z=0;z<6;z++)for(size_t j=0;j<6;j++)w->stiffness[map[a]][map[z]]+=J[i][a]*local.stiffness[i][j]*J[j][z];}
   if(a%3!=2)for(size_t z=0;z<6;z++)if(z%3!=2){double sign=(a<3?-1:1)*(z<3?-1:1);w->stiffness[map[a]][map[z]]+=sign*(N*Hl[a%3][z%3]-M*Hp[a%3][z%3]);}
  }
  if(ends){ends[e][0]=-N;ends[e][1]=M/l;ends[e][2]=local.result.internal[2];ends[e][3]=N;ends[e][4]=-M/l;ends[e][5]=local.result.internal[5];}
 }
 CoreStructuralStatus status=cs_pf_joints(m,w,d);if(status!=CORE_STRUCTURAL_OK)return status;
 for(size_t i=0;i<3*(m->nodes+m->joints);i++){r->applied[i]=target->load[i];double residual=r->internal[i]-r->applied[i];if(!isfinite(residual))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Corotational force overflow");for(size_t j=0;j<3*(m->nodes+m->joints);j++)if(!isfinite(w->stiffness[i][j]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Corotational tangent overflow");if(m->fixed[i])r->reaction[i]=residual;else if(i%3==2)r->residual_nm=fmax(r->residual_nm,fabs(residual));else r->residual_n=fmax(r->residual_n,fabs(residual));}
 return CORE_STRUCTURAL_OK;
}
