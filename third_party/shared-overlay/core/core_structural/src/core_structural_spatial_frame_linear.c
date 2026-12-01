#include "core_structural_spatial_frame_internal.h"
#include <math.h>
CoreStructuralStatus sf_linear(SfWork *w,CoreStructuralSpatialStaticResult *out,CoreStructuralDiagnostic *d){
    size_t n=w->n,f=w->nf;
    /* Reuse constraint storage for K*T after reduction. */
    for(size_t i=0;i<n;i++){
        SfSum sums[SF_N]={{0}};
        for(size_t k=0;k<n;k++)if(w->k[i*n+k]!=0)
            for(size_t j=0;j<f;j++)if(w->t[k*f+j]!=0)sf_product(&sums[j],w->k[i*n+k],w->t[k*f+j]);
        for(size_t j=0;j<f;j++)w->c[i*f+j]=sf_total(sums[j]);
    }
    for(size_t i=0;i<f;i++){
        SfSum load={0},sums[SF_N]={{0}};
        for(size_t k=0;k<n;k++)if(w->t[k*f+i]!=0){
            sf_product(&load,w->t[k*f+i],w->f[k]);
            for(size_t j=0;j<f;j++)sf_product(&sums[j],w->t[k*f+i],w->c[k*f+j]);
        }
        w->rhs[i]=sf_total(load);for(size_t j=0;j<f;j++)w->reduced[i*f+j]=sf_total(sums[j]);
    }
    for(size_t i=0;i<f;i++){double diagonal=w->reduced[i*f+i];if(!isfinite(diagonal)||diagonal<=0)return cs_diagnostic(d,CORE_STRUCTURAL_UNDERCONSTRAINED,NULL,"Spatial mechanism: nonpositive reduced stiffness diagonal");w->scale[i]=sqrt(diagonal);}
    for(size_t i=0;i<f;i++){w->rhs[i]/=w->scale[i];for(size_t j=0;j<f;j++)w->reduced[i*f+j]=(w->reduced[i*f+j]/w->scale[i])/w->scale[j];}
    out->minimum_scaled_pivot=1;
    for(size_t i=0;i<f;i++)for(size_t j=0;j<=i;j++){
        SfSum pivot={0};sf_add(&pivot,w->reduced[i*f+j]);for(size_t k=0;k<j;k++)sf_product(&pivot,-w->reduced[i*f+k],w->reduced[j*f+k]);double value=sf_total(pivot);
        if(i==j){if(!isfinite(value)||value<=1e-10)return cs_diagnostic(d,CORE_STRUCTURAL_ILL_CONDITIONED,NULL,"Spatial mechanism or ill conditioning: scaled pivot <=1e-10");out->minimum_scaled_pivot=fmin(out->minimum_scaled_pivot,value);w->reduced[i*f+i]=sqrt(value);}else w->reduced[i*f+j]=value/w->reduced[j*f+j];
    }
    for(size_t i=0;i<f;i++){for(size_t j=0;j<i;j++)w->rhs[i]-=w->reduced[i*f+j]*w->rhs[j];w->rhs[i]/=w->reduced[i*f+i];}
    for(size_t p=f;p>0;p--){size_t i=p-1;for(size_t j=i+1;j<f;j++)w->rhs[i]-=w->reduced[j*f+i]*w->rhs[j];w->rhs[i]/=w->reduced[i*f+i];}
    for(size_t i=0;i<n;i++){for(size_t j=0;j<f;j++)w->u[i]+=w->t[i*f+j]*(w->rhs[j]/w->scale[j]);if(!isfinite(w->u[i]))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Spatial solution overflow");}
    /* Reuse the accepted factor for bounded residual corrections. No stiffness,
     * constraint, pivot or acceptance threshold is changed. Work in reduced
     * coordinates and accumulate cancellation before rounding each residual. */
    double residual[SF_N],correction[SF_N];
    for(unsigned iteration=0;iteration<4;iteration++){
        for(size_t i=0;i<n;i++){SfSum r={0};sf_add(&r,w->f[i]);for(size_t k=0;k<n;k++)sf_product(&r,-w->k[i*n+k],w->u[k]);residual[i]=sf_total(r);}
        double largest=0;
        for(size_t j=0;j<f;j++){SfSum r={0};for(size_t i=0;i<n;i++)sf_product(&r,w->t[i*f+j],residual[i]);correction[j]=sf_total(r)/w->scale[j];largest=fmax(largest,fabs(correction[j]));}
        if(largest==0)break;
        for(size_t i=0;i<f;i++){SfSum r={0};sf_add(&r,correction[i]);for(size_t j=0;j<i;j++)sf_product(&r,-w->reduced[i*f+j],correction[j]);correction[i]=sf_total(r)/w->reduced[i*f+i];}
        for(size_t p=f;p>0;p--){size_t i=p-1;SfSum r={0};sf_add(&r,correction[i]);for(size_t j=i+1;j<f;j++)sf_product(&r,-w->reduced[j*f+i],correction[j]);correction[i]=sf_total(r)/w->reduced[i*f+i];}
        for(size_t i=0;i<n;i++){SfSum u={0};sf_add(&u,w->u[i]);for(size_t j=0;j<f;j++)sf_product(&u,w->t[i*f+j],correction[j]/w->scale[j]);w->u[i]=sf_total(u);if(!isfinite(w->u[i]))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Spatial refinement overflow");}
    }
    double worst=0,den=0;
    for(size_t j=0;j<f;j++){double residual=0,bound=0;for(size_t i=0;i<n;i++){double ku=0,mag=0;for(size_t k=0;k<n;k++){ku+=w->k[i*n+k]*w->u[k];mag+=fabs(w->k[i*n+k]*w->u[k]);}residual+=w->t[i*f+j]*(ku-w->f[i]);bound+=fabs(w->t[i*f+j])*(mag+fabs(w->f[i]));}worst=fmax(worst,fabs(residual));den=fmax(den,bound);}
    out->relative_residual=den?worst/den:0;
    if(!isfinite(out->relative_residual)||out->relative_residual>1e-10)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Spatial projected residual exceeds1e-10");
    return CORE_STRUCTURAL_OK;
}
