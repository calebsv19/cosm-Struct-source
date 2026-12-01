#include "core_structural_plastic_frame_internal.h"
#include "core_base.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
/* Symmetric Jacobi spectrum of the free tangent. Per-coordinate stiffness
 * scales retain translation/rotation units and avoid mass stabilization. */
void cs_frame_stability(const CoreStructuralPlasticFrameModel *m,double K[27][27],CoreStructuralFrameStability *out){
 CoreStructuralFrameStability r={0};size_t map[27],n=0;double a[27][27]={{0}},v[27][27]={{0}},scale[27],maximum=0;
 for(size_t i=0;i<3*(m->nodes+m->joints);i++)if(!m->fixed[i])map[n++]=i;r.free_dofs=n;
 for(size_t i=0;i<n;i++)maximum=fmax(maximum,fabs(K[map[i]][map[i]]));for(size_t i=0;i<n;i++)scale[i]=sqrt(fmax(fabs(K[map[i]][map[i]]),fmax(1e-30,maximum*1e-14)));
 for(size_t i=0;i<n;i++){v[i][i]=1;for(size_t j=0;j<n;j++)a[i][j]=K[map[i]][map[j]]/scale[i]/scale[j];}
 for(unsigned sweep=0;sweep<80;sweep++){double peak=0;for(size_t p=0;p<n;p++)for(size_t q=p+1;q<n;q++){double b=a[p][q];peak=fmax(peak,fabs(b));if(fabs(b)<1e-14)continue;double tau=(a[q][q]-a[p][p])/(2*b),t=copysign(1.,tau)/(fabs(tau)+hypot(1,tau)),c=1/sqrt(1+t*t),s=t*c,app=a[p][p],aqq=a[q][q];a[p][p]=app-t*b;a[q][q]=aqq+t*b;a[p][q]=a[q][p]=0;for(size_t k=0;k<n;k++){if(k!=p&&k!=q){double x=a[k][p],y=a[k][q];a[k][p]=a[p][k]=c*x-s*y;a[k][q]=a[q][k]=s*x+c*y;}double x=v[k][p],y=v[k][q];v[k][p]=c*x-s*y;v[k][q]=s*x+c*y;}}if(peak<1e-12)break;}
 size_t lowest=0;for(size_t i=0;i<n;i++){if(a[i][i]<a[lowest][lowest])lowest=i;if(a[i][i]<-1e-10)r.negative_modes++;else if(a[i][i]<=1e-10)r.zero_modes++;}if(n){r.minimum_scaled_eigenvalue=a[lowest][lowest];double norm=0;for(size_t i=0;i<n;i++){r.mode[map[i]]=v[i][lowest]/scale[i];norm=fmax(norm,fabs(r.mode[map[i]]));}if(norm>0)for(size_t i=0;i<27;i++)r.mode[i]/=norm;}*out=r;
}
CoreStructuralStatus cs_frame_stability_gate(const CoreStructuralPlasticFrameModel *m,CsFiberWork *w,CoreStructuralFrameStability *out,CoreStructuralDiagnostic *d){CoreStructuralFrameStability r;cs_frame_stability(m,w->stiffness,&r);if(out)*out=r;if(r.zero_modes||r.negative_modes){char text[192];snprintf(text,sizeof(text),"%s detected: free tangent lambda %.6g, %zu zero / %zu negative modes; last accepted state retained",r.negative_modes?"Instability":"Mechanism",r.minimum_scaled_eigenvalue,r.zero_modes,r.negative_modes);return cs_diagnostic(d,CORE_STRUCTURAL_UNDERCONSTRAINED,NULL,text);}return CORE_STRUCTURAL_OK;}
CoreStructuralStatus core_structural_plastic_frame_stability(const CoreStructuralPlasticFrame *o,CoreStructuralFrameStability *out,CoreStructuralDiagnostic *d){if(!o||!out)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing stability owner/output");CsFiberWork *w=core_calloc(1,sizeof(*w));if(!w)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Stability work allocation");w->result=o->accepted.state;for(size_t p=0;p<2*o->model.members*o->model.fibers;p++)w->points[p]=o->points[p];for(size_t j=0;j<o->model.joints;j++)w->joint_points[j]=o->joint_points[j];CoreStructuralPlasticFrameTarget t={0};CoreStructuralStatus status=o->model.corotational?cs_corotational_evaluate(&o->model,&t,w,NULL,d):cs_plastic_frame_evaluate(&o->model,&t,w,NULL,d);if(status==CORE_STRUCTURAL_OK){CoreStructuralFrameStability r;cs_frame_stability(&o->model,w->stiffness,&r);*out=r;}core_free(w);return status;}
