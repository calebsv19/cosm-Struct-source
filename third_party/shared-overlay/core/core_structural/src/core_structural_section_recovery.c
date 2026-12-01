#include "core_structural_section_recovery.h"
#include "core_structural_frame_internal.h"
#include <math.h>
#include <string.h>
static double value(const double *p,size_t degree,double s){double v=p[degree];while(degree)v=v*s+p[--degree];return v;}
/* Derivative partitions isolate all roots in [0,1], including tangent roots.
 * A normalized quartic derivative is sufficient for fifth-degree stress. */
static size_t roots(const double *coeff,size_t degree,double out[5]){
 double scale=0,p[6]={0};for(size_t i=0;i<=degree;i++)scale=fmax(scale,fabs(coeff[i]));if(scale==0)return 0;
 for(size_t i=0;i<=degree;i++)p[i]=coeff[i]/scale;
 while(degree&&fabs(p[degree])<1e-15)degree--;if(!degree)return 0;
 double derivative[6]={0},critical[5]={0},bounds[7]={0};for(size_t i=1;i<=degree;i++)derivative[i-1]=i*p[i];
 size_t n=degree>1?roots(derivative,degree-1,critical):0;for(size_t i=0;i<n;i++)bounds[i+1]=critical[i];bounds[n+1]=1;
 size_t count=0;
 for(size_t i=0;i<=n;i++){
  double a=bounds[i],b=bounds[i+1],fa=value(p,degree,a),fb=value(p,degree,b);
  if(a>0&&fabs(fa)<1e-13&&count<degree&&(!count||a-out[count-1]>1e-10))out[count++]=a;
  if(fa*fb<0){for(size_t k=0;k<60;k++){double mid=.5*(a+b),fm=value(p,degree,mid);if(fa*fm<=0){b=mid;fb=fm;}else{a=mid;fa=fm;}}
   double root=.5*(a+b);if(root>0&&root<1&&count<degree&&(!count||root-out[count-1]>1e-10))out[count++]=root;
  }
 }
 return count;
}
static void extrema(const double *p,size_t degree,double *minimum,double *maximum,double *absolute,double *station){
 double derivative[6]={0},locations[7]={0,1};for(size_t i=1;i<=degree;i++)derivative[i-1]=i*p[i];size_t n=roots(derivative,degree-1,locations+2)+2;
 *minimum=INFINITY;*maximum=-INFINITY;*absolute=-1;*station=0;
 for(size_t i=0;i<n;i++){double v=value(p,degree,locations[i]);*minimum=fmin(*minimum,v);*maximum=fmax(*maximum,v);if(fabs(v)>*absolute){*absolute=fabs(v);*station=locations[i];}}
}
CoreStructuralStatus core_structural_section_recover(const CoreStructuralSectionInput *m,CoreStructuralSectionResult *out,CoreStructuralDiagnostic *d){
 if(!m||!out)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing section input/output");
 double scalars[]={m->length_m,m->area_m2,m->section_modulus_m3,m->normal_a_n,m->shear_a_n,m->moment_a_nm};
 for(size_t i=0;i<6;i++)if(!isfinite(scalars[i]))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Nonfinite section input");
 if(m->length_m<=0||m->area_m2<=0||m->section_modulus_m3<=0)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid section dimensions");
 CoreStructuralSectionResult r={0};r.normal_n[0]=m->normal_a_n;r.bending_available=!m->axial_only;
 if(m->axial_only&&(m->shear_a_n!=0||m->moment_a_nm!=0))return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Axial member has no bending recovery");
 r.shear_n[0]=m->shear_a_n;r.moment_nm[0]=m->moment_a_nm;r.moment_nm[1]=m->length_m*m->shear_a_n;
 for(size_t i=0;i<4;i++){
  if(!isfinite(m->axial_n_m[i])||!isfinite(m->transverse_n_m[i]))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Nonfinite section load");
  if(m->axial_only&&m->transverse_n_m[i]!=0)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Axial member transverse equilibrium unavailable");
  r.normal_n[i+1]=-m->length_m*m->axial_n_m[i]/(i+1);
  r.shear_n[i+1]=m->length_m*m->transverse_n_m[i]/(i+1);
  r.moment_nm[i+2]=m->length_m*m->length_m*m->transverse_n_m[i]/((i+1)*(i+2));
 }
 for(size_t i=0;i<5;i++)if(!isfinite(r.normal_n[i])||!isfinite(r.shear_n[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Section resultant overflow");
 for(size_t i=0;i<6;i++)if(!isfinite(r.moment_nm[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Section moment overflow");
 double low,high;extrema(r.normal_n,4,&r.minimum_normal_n,&high,&r.maximum_normal_n,&r.normal_station);
 extrema(r.shear_n,4,&low,&high,&r.maximum_shear_n,&r.shear_station);extrema(r.moment_nm,5,&low,&high,&r.maximum_moment_nm,&r.moment_station);
 r.minimum_stress_pa=INFINITY;r.maximum_signed_stress_pa=-INFINITY;
 for(int face=-1;face<=1;face+=2){double stress[6]={0};for(size_t i=0;i<6;i++)stress[i]=(i<5?r.normal_n[i]/m->area_m2:0)+face*r.moment_nm[i]/m->section_modulus_m3;
  for(size_t i=0;i<6;i++)if(!isfinite(stress[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Section stress overflow");
  double peak,station;extrema(stress,5,&low,&high,&peak,&station);r.minimum_stress_pa=fmin(r.minimum_stress_pa,low);r.maximum_signed_stress_pa=fmax(r.maximum_signed_stress_pa,high);
  if(peak>r.maximum_stress_pa){r.maximum_stress_pa=peak;r.stress_station=station;r.stress_face=face;}
 }
 double metrics[]={r.maximum_normal_n,r.normal_station,r.minimum_normal_n,r.maximum_shear_n,r.shear_station,r.maximum_moment_nm,r.moment_station,r.maximum_stress_pa,r.stress_station,r.minimum_stress_pa,r.maximum_signed_stress_pa};
 for(size_t i=0;i<sizeof(metrics)/sizeof(metrics[0]);i++)if(!isfinite(metrics[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Section extrema overflow");
 *out=r;if(d)memset(d,0,sizeof(*d));return CORE_STRUCTURAL_OK;
}
