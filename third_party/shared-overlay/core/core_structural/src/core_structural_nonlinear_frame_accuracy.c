#include "core_structural_nonlinear_frame_internal.h"
#include <math.h>
#include <string.h>

CoreStructuralNonlinearAccuracy sn_accuracy(const CoreStructuralNonlinearFrame *o){
 CoreStructuralNonlinearAccuracy a=o->accuracy.maximum_trials?o->accuracy:(CoreStructuralNonlinearAccuracy){1.,0.,1023,12};
 if(!a.maximum_bisections)a.maximum_bisections=12;return a;
}
CoreStructuralStatus core_structural_nonlinear_frame_set_accuracy(CoreStructuralNonlinearFrame *o,const CoreStructuralNonlinearAccuracy *a,CoreStructuralDiagnostic *d){
 if(!o||!a||!isfinite(a->time_tolerance_scale)||a->time_tolerance_scale<1e-4||a->time_tolerance_scale>1||!isfinite(a->maximum_substep_s)||a->maximum_substep_s<0||a->maximum_trials<1023||a->maximum_trials>16383)
  return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid nonlinear accuracy controls; tolerances may only tighten");
 if(o->accepted.tick||o->accepted.substeps)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Set nonlinear accuracy before stepping");
 bool unilateral=false;for(size_t e=0;e<o->work.model->member_count;e++)unilateral=unilateral||o->loaded->brace[e];
 if(!unilateral)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Accuracy controls currently require unilateral braces");
 unsigned depth=a->maximum_bisections?a->maximum_bisections:12;
 unsigned maximum=o->integrator!=CORE_STRUCTURAL_NONLINEAR_NEWMARK?28:16;
 if(depth<12||depth>maximum)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Bisection depth outside selected integrator bound (Newmark16, DP5 28)");
 double dt=o->loaded->motion->settings.dt_s;
 if(a->maximum_substep_s&&(a->maximum_substep_s>dt||a->maximum_substep_s<ldexp(dt,-(int)depth)))
  return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Maximum internal step must lie within configured bisection depth and public dt");
 o->accuracy=*a;if(d)memset(d,0,sizeof(*d));return CORE_STRUCTURAL_OK;
}
const CoreStructuralNonlinearAccuracyReport *core_structural_nonlinear_frame_accuracy_report(const CoreStructuralNonlinearFrame *o){return o?&o->accuracy_report:NULL;}
void sn_accuracy_accepted(CoreStructuralNonlinearFrame *o,double dt,double ratio){
 CoreStructuralNonlinearAccuracyReport *r=&o->accuracy_report;
 if(!r->minimum_accepted_step_s||dt<r->minimum_accepted_step_s)r->minimum_accepted_step_s=dt;
 r->maximum_accepted_step_s=fmax(r->maximum_accepted_step_s,dt);
 r->maximum_accepted_time_ratio=fmax(r->maximum_accepted_time_ratio,ratio);
}
