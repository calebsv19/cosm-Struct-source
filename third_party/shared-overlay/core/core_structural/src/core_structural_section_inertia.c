#include "core_structural_section_recovery.h"
#include "core_structural_dynamic_internal.h"
#include <math.h>
#include <string.h>
CoreStructuralStatus core_structural_section_effective_load(const CoreStructuralSectionMotion *m,CoreStructuralSectionLoad *out,CoreStructuralDiagnostic *d){
 if(!m||!out)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing section motion/output");
 double scalars[]={m->reference_length_m,m->length_m,m->reference_angle_rad,m->angle_rad,m->mass_per_reference_length_kg_m,m->alpha_m,m->gravity_m_s2[0],m->gravity_m_s2[1]};
 for(size_t i=0;i<8;i++)if(!isfinite(scalars[i]))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Nonfinite section motion");
 if(m->reference_length_m<=0||m->length_m<=0||m->mass_per_reference_length_kg_m<0||m->alpha_m<0)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid section length/density/damping");
 double c=cos(m->reference_angle_rad),s=sin(m->reference_angle_rad),cc=cos(m->angle_rad),ss=sin(m->angle_rad),L=m->reference_length_m;
 double x[2],y[2],rotation[2],world[6];
 for(size_t i=0;i<6;i++){
  if(!isfinite(m->velocity[i])||!isfinite(m->acceleration[i]))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Nonfinite section acceleration/velocity");
  world[i]=m->acceleration[i]+m->alpha_m*m->velocity[i];
 }
 for(size_t e=0;e<2;e++){x[e]=c*world[3*e]+s*world[3*e+1];y[e]=-s*world[3*e]+c*world[3*e+1];rotation[e]=world[3*e+2];}
 double ax[4]={x[0],x[1]-x[0],0,0},ay[4]={y[0],y[1]-y[0],0,0};
 if(!m->linear_inertia){ay[1]=L*rotation[0];ay[2]=-3*y[0]-2*L*rotation[0]+3*y[1]-L*rotation[1];ay[3]=2*y[0]+L*rotation[0]-2*y[1]+L*rotation[1];}
 double delta=m->angle_rad-m->reference_angle_rad,co=cos(delta),si=sin(delta),density=m->mass_per_reference_length_kg_m*L/m->length_m;
 CoreStructuralSectionLoad value={0};
 for(size_t j=0;j<4;j++){value.axial_n_m[j]=-density*(co*ax[j]+si*ay[j]);value.transverse_n_m[j]=-density*(-si*ax[j]+co*ay[j]);}
 value.axial_n_m[0]+=density*(cc*m->gravity_m_s2[0]+ss*m->gravity_m_s2[1]);value.transverse_n_m[0]+=density*(-ss*m->gravity_m_s2[0]+cc*m->gravity_m_s2[1]);
 CsFrameElement element={0};element.length=L;element.cosine=c;element.sine=s;double matrix[36];
 if(m->linear_inertia)cd_axial_mass(m->mass_per_reference_length_kg_m*L,matrix);else cd_consistent_mass(&element,m->mass_per_reference_length_kg_m*L,matrix);
 double force[6]={0};for(size_t i=0;i<6;i++)for(size_t j=0;j<6;j++){double g=j%3<2?m->gravity_m_s2[j%3]:0;force[i]+=matrix[i*6+j]*(g-world[j]);}
 for(size_t e=0;e<2;e++){value.equivalent[3*e]=cc*force[3*e]+ss*force[3*e+1];value.equivalent[3*e+1]=-ss*force[3*e]+cc*force[3*e+1];value.equivalent[3*e+2]=force[3*e+2];}
 for(size_t j=0;j<4;j++)if(!isfinite(value.axial_n_m[j])||!isfinite(value.transverse_n_m[j]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Section line-load overflow");
 for(size_t j=0;j<6;j++)if(!isfinite(value.equivalent[j]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Section equivalent-load overflow");
 *out=value;if(d)memset(d,0,sizeof(*d));return CORE_STRUCTURAL_OK;
}
