#ifndef CS_REDUNDANT_FRAME_INTERNAL_H
#define CS_REDUNDANT_FRAME_INTERNAL_H
#include "core_structural_redundant_frame.h"
CoreStructuralStatus cs_rf_clone(const CoreStructuralPlasticFrame *,CoreStructuralPlasticFrame **,CoreStructuralFiberBeamCancel,void *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_rf_load(CoreStructuralPlasticFrame *,const double [27],double,size_t,CoreStructuralFiberBeamCancel,void *,CoreStructuralPlasticFrameResult *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_rf_locate(CoreStructuralPlasticFrame **,const double [27],double,double,size_t,double,size_t,CoreStructuralFiberBeamCancel,void *,bool *,double *,double *,size_t *,size_t *,CoreStructuralDiagnostic *);
CoreStructuralStatus cs_rf_reduce(const CoreStructuralPlasticFrame *,size_t,CoreStructuralPlasticFrame **,CoreStructuralFiberBeamCancel,void *,CoreStructuralDiagnostic *);
void cs_rf_expand(const CoreStructuralRedundantFrameModel *,const CoreStructuralPlasticFrameResult *,CoreStructuralPlasticFrameResult *);
#endif
