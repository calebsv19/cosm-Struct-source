#ifndef CS_NONLINEAR_FRAME_INTERNAL_H
#define CS_NONLINEAR_FRAME_INTERNAL_H
#include "core_structural_nonlinear_frame.h"
#include "core_structural_loaded_frame_internal.h"
struct CoreStructuralNonlinearFrame {
 CoreStructuralLoadedFrame *loaded;
 CoreStructuralNonlinearState accepted;
 CoreStructuralNonlinearAccuracy accuracy;
 CoreStructuralNonlinearAccuracyReport accuracy_report;
 CoreStructuralNonlinearIntegrator integrator;
 bool trial_stage_crossing;
 SlWork work;
 double *storage,*effective,*factor;
 double held[CORE_STRUCTURAL_LOADED_FULL];
};
CoreStructuralStatus sn_evaluate(CoreStructuralNonlinearFrame *,const double *,CoreStructuralDiagnostic *);
CoreStructuralStatus sn_step_once(CoreStructuralNonlinearFrame *,double,double,CoreStructuralDiagnostic *);
CoreStructuralStatus sn_rk5_once(CoreStructuralNonlinearFrame *,double,double,CoreStructuralDiagnostic *);
CoreStructuralStatus sn_event_step(CoreStructuralNonlinearFrame *,double,double,size_t *,CoreStructuralDiagnostic *);
void sn_brace_states(const CoreStructuralNonlinearFrame *,const double *,unsigned char *);
void sn_expand(const CoreStructuralDynamicView *,const double *,double *);
CoreStructuralNonlinearAccuracy sn_accuracy(const CoreStructuralNonlinearFrame *);
void sn_accuracy_accepted(CoreStructuralNonlinearFrame *,double,double);
#endif
