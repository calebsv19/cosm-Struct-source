#ifndef CS_PLASTIC_FRAME_INTERNAL_H
#define CS_PLASTIC_FRAME_INTERNAL_H
#include "core_structural_plastic_frame.h"
#include "core_structural_fiber_beam_internal.h"
struct CoreStructuralPlasticFrame {
 CoreStructuralPlasticFrameModel model;
 CoreStructuralUniaxial *points[256],*joint_points[8];
 CoreStructuralPlasticFrameResult accepted;bool busy;
};
void cs_plastic_frame_member(const CoreStructuralPlasticFrameModel *,size_t,CoreStructuralFiberBeamModel *,double *,double *);
CoreStructuralStatus cs_plastic_frame_evaluate(const CoreStructuralPlasticFrameModel *,const CoreStructuralPlasticFrameTarget *,CsFiberWork *,double [8][6],CoreStructuralDiagnostic *);
CoreStructuralStatus cs_corotational_evaluate(const CoreStructuralPlasticFrameModel *,const CoreStructuralPlasticFrameTarget *,CsFiberWork *,double [8][6],CoreStructuralDiagnostic *);
void cs_frame_stability(const CoreStructuralPlasticFrameModel *,double [27][27],CoreStructuralFrameStability *);
CoreStructuralStatus cs_frame_stability_gate(const CoreStructuralPlasticFrameModel *,CsFiberWork *,CoreStructuralFrameStability *,CoreStructuralDiagnostic *);
size_t cs_pf_rotation(const CoreStructuralPlasticFrameModel *,size_t,size_t);
CoreStructuralStatus cs_pf_joint_law_create(const CoreStructuralPlasticFrameModel *,size_t,CoreStructuralUniaxial **,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_pf_joints(const CoreStructuralPlasticFrameModel *,CsFiberWork *,CoreStructuralDiagnostic *);
void cs_pf_joint_result(const CoreStructuralPlasticFrameModel *,const CsFiberWork *,CoreStructuralPlasticFrameResult *);
#endif
