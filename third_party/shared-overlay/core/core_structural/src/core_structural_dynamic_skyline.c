#include "core_structural_dynamic_system_internal.h"
#include <math.h>
#include <string.h>
/* Natural-order skyline envelope. SPD Cholesky fill cannot extend left of
 * the first original lower-row entry. Preserve scaled pivots, arithmetic order
 * and acceptance threshold, skipping only products that are exactly zero.
 * Storage stays dense and bounded; this is not an unbounded sparse backend. */
CoreStructuralStatus sd_skyline_factor(const double *a,size_t n,double *l,SdFactorWork *work,CoreStructuralDiagnostic *d){
 if(!a||!l)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid skyline factor input");
 if(n>CORE_STRUCTURAL_DYNAMIC_FREE_CAPACITY)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Skyline factor exceeds768 free coordinates");
 size_t first[CORE_STRUCTURAL_DYNAMIC_FREE_CAPACITY];SdFactorWork r={0};memset(l,0,n*n*sizeof(double));
 for(size_t i=0;i<n;i++){
  if(!isfinite(a[i*n+i])||!(a[i*n+i]>0))return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Nonpositive dynamic operator; massless/rigid algebraic modes not admitted");
  first[i]=i;for(size_t j=0;j<i;j++)if(a[i*n+j]!=0){first[i]=j;break;}
 }
 for(size_t i=0;i<n;i++)for(size_t j=first[i];j<=i;j++){
  double x=(a[i*n+j]/sqrt(a[i*n+i]))/sqrt(a[j*n+j]);size_t start=first[i]>first[j]?first[i]:first[j];
  r.stored_lower_entries++;r.dot_products+=j>start?j-start:0;
  for(size_t k=start;k<j;k++)x-=l[i*n+k]*l[j*n+k];
  if(!isfinite(x))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Dynamic factor overflow");
  if(i==j){if(x<=1e-10)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Singular/ill-conditioned dynamic operator");l[i*n+j]=sqrt(x);}else l[i*n+j]=x/l[j*n+j];
 }
 for(size_t i=0;i<n;i++)for(size_t j=first[i];j<=i;j++)l[i*n+j]*=sqrt(a[i*n+i]);
 r.dense_dot_products=n*(n-1)*(n+1)/6;if(work)*work=r;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus sd_solve_scratch(const double *a,const double *b,size_t n,double *x,double *l,CoreStructuralDiagnostic *d){
 CoreStructuralStatus s=sd_factor(a,n,l,d);if(s!=CORE_STRUCTURAL_OK)return s;
 for(size_t i=0;i<n;i++){x[i]=b[i];for(size_t j=0;j<i;j++)x[i]-=l[i*n+j]*x[j];x[i]/=l[i*n+i];}
 for(size_t i=n;i-->0;){for(size_t j=i+1;j<n;j++)x[i]-=l[j*n+i]*x[j];x[i]/=l[i*n+i];if(!isfinite(x[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Nonfinite dynamic solution");}
 return CORE_STRUCTURAL_OK;
}
