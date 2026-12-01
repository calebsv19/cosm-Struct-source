#ifndef CS_LOADED_FRAME_INTERNAL_H
#define CS_LOADED_FRAME_INTERNAL_H
#include "core_structural_loaded_frame.h"
#include "core_structural_transient_internal.h"
struct CoreStructuralLoadedFrame {
 CoreStructuralTransient *motion;
 CoreStructuralLoadedEquilibrium equilibrium;
 bool distributed;
 bool brace[CORE_STRUCTURAL_LOADED_MEMBERS];double slack[CORE_STRUCTURAL_LOADED_MEMBERS];
};
typedef struct SlWork {
 const CoreStructuralModel *model;const CoreStructuralDynamicView *view;
 size_t node[CORE_STRUCTURAL_NODE_CAPACITY]; /* authored->published full node index */
 double *k,*g,*u,*force,*reduced,*residual,*step,*trial;
 double energy;
 const bool *brace;const double *slack;
} SlWork;
/* Optional axial-only brace selection; laws copied by member ID. This owner
 * exposes only initial tangent dynamics; use nonlinear owner for switching. */
CoreStructuralStatus core_structural_loaded_frame_create_braces(const CoreStructuralModel *,const CoreStructuralFrameInertia *,const CoreStructuralTransientSettings *,const double *,size_t,const CoreStructuralBraceLaw *,size_t,CoreStructuralLoadedFrame **,CoreStructuralDiagnostic *);
CoreStructuralStatus sl_create_braces(const CoreStructuralModel *,const CoreStructuralFrameInertia *,const CoreStructuralTransientSettings *,const double *,size_t,const CoreStructuralBraceLaw *,size_t,bool,CoreStructuralLoadedFrame **,CoreStructuralDiagnostic *);
CoreStructuralStatus sl_distributed_equilibrate(SlWork *,CoreStructuralLoadedEquilibrium *,CoreStructuralDiagnostic *);
CoreStructuralStatus sl_tangent_psd(const double *,size_t,CoreStructuralBraceStability *,CoreStructuralDiagnostic *);
CoreStructuralStatus sl_evaluate(SlWork *,const double *,CoreStructuralDiagnostic *);
CoreStructuralStatus sl_equilibrate(SlWork *,CoreStructuralLoadedEquilibrium *,CoreStructuralDiagnostic *);
void sl_pullback(SlWork *);
#endif
