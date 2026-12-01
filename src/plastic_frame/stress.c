#include "stress.h"
#include <math.h>
SSPFStress ss_pf_stress(const SSPlasticFrameDocument *s,const CoreStructuralPlasticFrameResult *r,size_t member){
 SSPFStress v={0};if(!s||!r||member>=s->model.members)return v;v.active=!r->member_failed[member];double area=0;for(size_t f=0;f<s->model.fibers;f++)area+=s->model.member[member].fiber_area_m2[f];
 for(size_t p=0;p<2*s->model.fibers;p++){const CoreStructuralUniaxialState *point=&r->state.material[2*member*s->model.fibers+p];v.plastic_strain=fmax(v.plastic_strain,point->accumulated_plastic_strain);if(v.active)v.peak_fiber_pa=fmax(v.peak_fiber_pa,fabs(point->stress_pa));}
 if(v.active&&area>0)for(size_t g=0;g<2;g++){v.axial_pa[g]=r->state.axial_force_n[2*member+g]/area;v.yield_ratio[g]=v.axial_pa[g]/s->profile[member].uniaxial.yield_stress_pa;}return v;
}
