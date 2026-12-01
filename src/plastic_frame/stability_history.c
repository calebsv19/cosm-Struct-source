#include "document.h"
#include <string.h>

/* A bounded static stop is an inspectable partial history. Never serialize the
 * untouched caller output of a refused step as though it were an equilibrium. */
bool ss_pf_static_stop(const SSPlasticFrameDocument *s,
                      CoreStructuralPlasticFrame *owner, cJSON *history,
                      double requested, double last_factor, int remaining,
                      CoreStructuralStatus status,
                      const CoreStructuralDiagnostic *reason) {
 if(!s->model.corotational ||
    (status!=CORE_STRUCTURAL_UNDERCONSTRAINED &&
     status!=CORE_STRUCTURAL_NONCONVERGENCE))return false;
 CoreStructuralPlasticFrameResult last;
 CoreStructuralDiagnostic read_diagnostic;
 if(core_structural_plastic_frame_read(owner,&last,&read_diagnostic)!=CORE_STRUCTURAL_OK)return false;
 /* Preserve the accepted algorithmic tangent too. Re-evaluating a held yield
  * corner after commit can select a different one-sided material tangent. Only
  * the virgin state needs its initially unpopulated spectrum evaluated. */
 if(last.state.step==0 && core_structural_plastic_frame_stability(owner,&last.stability,&read_diagnostic)!=CORE_STRUCTURAL_OK)return false;
 const char *classification=status==CORE_STRUCTURAL_NONCONVERGENCE?"nonconvergence":
     strstr(reason->message,"Instability")?"negative_tangent":
     strstr(reason->message,"Mechanism")?"near_zero_tangent":"underconstrained";
 cJSON_AddBoolToObject(history,"stopped_at_stability_limit",status==CORE_STRUCTURAL_UNDERCONSTRAINED);
 cJSON_AddBoolToObject(history,"stopped_at_solver_limit",true);
 cJSON_AddStringToObject(history,"stop_classification",classification);
 cJSON_AddStringToObject(history,"stop_status",core_structural_status_name(status));
 cJSON_AddStringToObject(history,"stop_reason",reason->message);
 cJSON_AddNumberToObject(history,"requested_load_factor",requested);
 cJSON_AddNumberToObject(history,"last_accepted_load_factor",last_factor);
 cJSON_AddNumberToObject(history,"unexecuted_commands",remaining);
 cJSON_AddStringToObject(history,"state_policy","Refused command not committed; final_frame is the last accepted state, or virgin state when no command was accepted");
 cJSON_AddItemToObject(history,"final_frame",ss_pf_result_json(s,&last,last_factor));
 return true;
}
