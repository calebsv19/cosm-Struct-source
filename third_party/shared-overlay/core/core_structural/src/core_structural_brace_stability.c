#include "core_structural_loaded_frame_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
/* Scaled complete-diagonal-pivot PSD factorization. Inspect the residual
 * block at rank loss; a zero diagonal with nonzero off-diagonal is not PSD.
 * No change to force, energy or physical tangent. */
CoreStructuralStatus sl_tangent_psd(const double *k,size_t n,CoreStructuralBraceStability *out,CoreStructuralDiagnostic *d){
 if(!k||!out||n>CORE_STRUCTURAL_TRANSIENT_FREE)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid brace tangent/output");
 double *a=core_calloc(n*n+n+1,sizeof(double));if(!a)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Brace tangent rank scratch");
 double *scale=a+n*n,maximum=0;CoreStructuralBraceStability r={0};
 for(size_t i=0;i<n;i++)maximum=fmax(maximum,fabs(k[i*n+i]));
 for(size_t i=0;i<n;i++)scale[i]=sqrt(fmax(fabs(k[i*n+i]),fmax(1e-30,maximum*1e-14)));
 for(size_t i=0;i<n;i++)for(size_t j=0;j<n;j++)a[i*n+j]=k[i*n+j]/scale[i]/scale[j];
 for(size_t p=0;p<n;p++){
  size_t best=p;for(size_t i=p+1;i<n;i++)if(a[i*n+i]>a[best*n+best])best=i;
  if(best!=p){for(size_t j=0;j<n;j++){double x=a[p*n+j];a[p*n+j]=a[best*n+j];a[best*n+j]=x;}for(size_t i=0;i<n;i++){double x=a[i*n+p];a[i*n+p]=a[i*n+best];a[i*n+best]=x;}}
  double pivot=a[p*n+p];
  if(!isfinite(pivot)||pivot<=1e-10){for(size_t i=p;i<n;i++)for(size_t j=p;j<n;j++)if(!isfinite(a[i*n+j])||fabs(a[i*n+j])>1e-10)r.negative=true;r.zero_directions=n-p;break;}
  r.rank++;for(size_t i=p+1;i<n;i++)for(size_t j=i;j<n;j++){double x=a[i*n+j]-a[i*n+p]*a[j*n+p]/pivot;a[i*n+j]=a[j*n+i]=x;}
 }
 core_free(a);*out=r;if(r.negative)return cs_diagnostic(d,CORE_STRUCTURAL_UNDERCONSTRAINED,NULL,"Negative or unresolved physical tangent; distributed brace step refused");
 if(d)memset(d,0,sizeof(*d));return CORE_STRUCTURAL_OK;
}
