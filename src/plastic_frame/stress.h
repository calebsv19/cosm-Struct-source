#ifndef SS_PF_STRESS_H
#define SS_PF_STRESS_H
#include "document.h"
typedef struct SSPFStress {bool active;double axial_pa[2],yield_ratio[2],peak_fiber_pa,plastic_strain;} SSPFStress;
SSPFStress ss_pf_stress(const SSPlasticFrameDocument *,const CoreStructuralPlasticFrameResult *,size_t);
#endif
