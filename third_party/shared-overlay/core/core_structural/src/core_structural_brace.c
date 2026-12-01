#include "core_structural_brace.h"
#include "core_structural_internal.h"
#include <math.h>
CoreStructuralStatus core_structural_brace_response(double k,double extension,double slack,CoreStructuralBraceResponse *out,CoreStructuralDiagnostic *d){
 if(!out||!isfinite(k)||k<=0||!isfinite(extension)||!isfinite(slack)||slack<0)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid axial brace stiffness, extension or slack gap");
 CoreStructuralBraceResponse r={0};r.margin_m=extension-slack;r.taut=r.margin_m>0;
 if(r.taut){r.force_n=k*r.margin_m;r.tangent_n_m=k;r.energy_j=.5*r.force_n*r.margin_m;}
 if(!isfinite(r.margin_m)||!isfinite(r.force_n)||!isfinite(r.energy_j))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Axial brace response overflow");
 *out=r;return CORE_STRUCTURAL_OK;
}
