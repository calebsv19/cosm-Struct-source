#include "core_structural_contact.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#define N CORE_STRUCTURAL_CONTACT_DOF
static CoreStructuralStatus fail(CoreStructuralDiagnostic *d,CoreStructuralStatus s,const char *message){
    if(d){memset(d,0,sizeof(*d));d->status=s;snprintf(d->message,sizeof(d->message),"%s",message);}return s;
}
static bool admission(const CoreStructuralContactModel *m){
    size_t n=3*m->count;double a[N*N]={0},scale[N]={0};
    for(size_t g=0;g<m->count;g++)if(!isfinite(m->normal_stiffness[g])||m->normal_stiffness[g]<=0||
        !isfinite(m->shear_stiffness[g])||m->shear_stiffness[g]<=0||!isfinite(m->gap_m[g])||m->gap_m[g]<0||
        !isfinite(m->friction[g])||m->friction[g]<0)return false;
    for(size_t g=0;g<m->count;g++){
        if(m->tension_bypass_count[g]>4||(m->tension_bypass_count[g]&&m->gap_m[g]>0))return false;
        for(unsigned i=0;i<m->tension_bypass_count[g];i++)if(!isfinite(m->tension_bypass_stiffness[g][i])||m->tension_bypass_stiffness[g][i]<=0||
            !isfinite(m->tension_bypass_rest_shift_m[g][i])||m->tension_bypass_rest_shift_m[g][i]>0)return false;
    }
    for(size_t i=0;i<n;i++){double x=m->compliance[i*n+i];if(!isfinite(x)||x<=0)return false;scale[i]=sqrt(x);}
    for(size_t i=0;i<n;i++)for(size_t j=0;j<n;j++){
        double x=m->compliance[i*n+j],y=m->compliance[j*n+i];
        if(!isfinite(x)||!isfinite(y)||fabs(x-y)>1e-9*scale[i]*scale[j])return false;
        a[i*n+j]=.5*(x/scale[i]/scale[j]+y/scale[i]/scale[j]);
    }
    for(size_t i=0;i<n;i++)for(size_t j=0;j<=i;j++){
        double x=a[i*n+j];for(size_t k=0;k<j;k++)x-=a[i*n+k]*a[j*n+k];
        if(i==j){if(!isfinite(x)||x<=1e-12)return false;a[i*n+i]=sqrt(x);}else a[i*n+j]=x/a[j*n+j];
    }return true;
}
static bool law(const CoreStructuralContactModel *m,const CoreStructuralContactState *old,
    const double *q,double *force,double *tangent,unsigned *mode){
    size_t n=3*m->count;memset(force,0,n*sizeof(double));memset(tangent,0,n*n*sizeof(double));
    for(size_t g=0;g<m->count;g++){
        size_t a=3*g;double gap=q[a]+m->gap_m[g];mode[g]=0;
        double kn=m->normal_stiffness[g],kt=m->shear_stiffness[g];
        double pad_normal=gap<0?kn*gap:0;force[a]=pad_normal;tangent[a*n+a]=gap<0?kn:0;
        /* Cancel compression from the bilateral elastic base for tension-only
         * bypasses. The base itself remains unchanged and positive definite. */
        for(unsigned i=0;i<m->tension_bypass_count[g];i++)if(q[a]<m->tension_bypass_rest_shift_m[g][i]){
            double k=m->tension_bypass_stiffness[g][i];force[a]-=k*(q[a]-m->tension_bypass_rest_shift_m[g][i]);tangent[a*n+a]-=k;
        }
        if(gap>=0)continue;
        if(m->friction[g]==0){mode[g]=2;continue;}
        double trial[2]={kt*(q[a+1]-old->slip_m[g][0]),kt*(q[a+2]-old->slip_m[g][1])};
        double norm=hypot(trial[0],trial[1]),cap=-m->friction[g]*pad_normal;mode[g]=1;
        if(norm<=cap){for(size_t i=0;i<2;i++){force[a+1+i]=trial[i];tangent[(a+1+i)*n+a+1+i]=kt;}}
        else if(m->friction[g]>0){
            mode[g]=2;double u[2]={trial[0]/norm,trial[1]/norm};
            for(size_t i=0;i<2;i++){
                force[a+1+i]=cap*u[i];tangent[(a+1+i)*n+a]=-m->friction[g]*kn*u[i];
                for(size_t j=0;j<2;j++)tangent[(a+1+i)*n+a+1+j]=cap/norm*((i==j?1.:0.)-u[i]*u[j])*kt;
            }
        }else mode[g]=2;
    }
    for(size_t i=0;i<n;i++)if(!isfinite(force[i]))return false;
    for(size_t i=0;i<n*n;i++)if(!isfinite(tangent[i]))return false;
    return true;
}
static bool residual(const CoreStructuralContactModel *m,const CoreStructuralContactState *old,const double *free_q,
    const double *traction,double *q,double *r,double *j,unsigned *mode,double *worst){
    size_t n=3*m->count;double force[N],d[N*N];
    for(size_t i=0;i<n;i++){q[i]=free_q[i];for(size_t k=0;k<n;k++)q[i]-=m->compliance[i*n+k]*traction[k];if(!isfinite(q[i]))return false;}
    if(!law(m,old,q,force,d,mode))return false;*worst=0;
    for(size_t i=0;i<n;i++){
        r[i]=traction[i]-force[i];*worst=fmax(*worst,fabs(r[i]));
        for(size_t k=0;k<n;k++){double x=i==k?1:0;for(size_t p=0;p<n;p++)x+=d[i*n+p]*m->compliance[p*n+k];j[i*n+k]=x;}
    }return isfinite(*worst);
}
static bool linear(size_t n,double *a,double *b){
    for(size_t k=0;k<n;k++){
        size_t p=k;for(size_t i=k+1;i<n;i++)if(fabs(a[i*n+k])>fabs(a[p*n+k]))p=i;
        if(!isfinite(a[p*n+k])||fabs(a[p*n+k])<1e-14)return false;
        if(p!=k){for(size_t j=k;j<n;j++){double x=a[k*n+j];a[k*n+j]=a[p*n+j];a[p*n+j]=x;}double x=b[k];b[k]=b[p];b[p]=x;}
        for(size_t i=k+1;i<n;i++){double f=a[i*n+k]/a[k*n+k];for(size_t j=k+1;j<n;j++)a[i*n+j]-=f*a[k*n+j];b[i]-=f*b[k];}
    }
    for(size_t k=n;k>0;k--){size_t i=k-1;for(size_t j=i+1;j<n;j++)b[i]-=a[i*n+j]*b[j];b[i]/=a[i*n+i];if(!isfinite(b[i]))return false;}return true;
}
CoreStructuralStatus core_structural_contact_step(const CoreStructuralContactModel *m,
    const CoreStructuralContactState *previous,const double *free_q,unsigned maximum_iterations,
    CoreStructuralContactResult *out,CoreStructuralDiagnostic *diag){
    if(!m||!free_q||!out||m->count==0||m->count>CORE_STRUCTURAL_CONTACT_LIMIT||maximum_iterations==0||maximum_iterations>128)
        return fail(diag,CORE_STRUCTURAL_INVALID_ARGUMENT,"Invalid contact count, iteration bound or output");
    if(!admission(m))return fail(diag,CORE_STRUCTURAL_INVALID_MODEL,"Contact properties/compliance must be finite passive and SPD (scaled pivot >1e-12)");
    CoreStructuralContactState old={0};if(previous)old=*previous;
    size_t n=3*m->count;if(old.initialized&&old.count!=m->count)return fail(diag,CORE_STRUCTURAL_INVALID_MODEL,"Contact history count mismatch");
    if(!isfinite(old.accumulated_dissipation_j)||old.accumulated_dissipation_j<0)return fail(diag,CORE_STRUCTURAL_INVALID_MODEL,"Invalid dissipation history");
    double t[N]={0},q[N],r[N],j[N*N],step[N],candidate[N],cq[N],cr[N],cj[N*N],worst=0;
    unsigned mode[16]={0},cmode[16]={0};CoreStructuralContactResult result={0};
    for(size_t i=0;i<n;i++){if(!isfinite(free_q[i])||!isfinite(old.traction[i]))return fail(diag,CORE_STRUCTURAL_INVALID_MODEL,"Nonfinite contact input/history");if(old.initialized)t[i]=old.traction[i];}
    for(size_t g=0;g<m->count;g++)for(size_t i=0;i<2;i++)if(!isfinite(old.slip_m[g][i]))return fail(diag,CORE_STRUCTURAL_INVALID_MODEL,"Nonfinite slip history");
    bool accepted=false;
    for(unsigned iteration=0;iteration<maximum_iterations;iteration++){
        if(!residual(m,&old,free_q,t,q,r,j,mode,&worst))return fail(diag,CORE_STRUCTURAL_INVALID_MODEL,"Contact trial overflow");
        double scale=1;for(size_t i=0;i<n;i++)scale=fmax(scale,fabs(t[i]));
        result.iterations=iteration+1;if(worst<=1e-9+1e-10*scale){accepted=true;break;}
        for(size_t i=0;i<n;i++)step[i]=-r[i];
        if(!linear(n,j,step))return fail(diag,CORE_STRUCTURAL_NONCONVERGENCE,"Singular contact Newton trial");
        bool reduced=false;double alpha=1;
        for(unsigned trial=0;trial<24;trial++,alpha*=.5){
            for(size_t i=0;i<n;i++)candidate[i]=t[i]+alpha*step[i];double next=0;
            if(residual(m,&old,free_q,candidate,cq,cr,cj,cmode,&next)&&next<worst){memcpy(t,candidate,n*sizeof(double));reduced=true;break;}
        }
        if(!reduced)return fail(diag,CORE_STRUCTURAL_NONCONVERGENCE,"Contact residual line search did not decrease");
    }
    if(!accepted)return fail(diag,CORE_STRUCTURAL_NONCONVERGENCE,"Contact iteration bound reached; history/output retained");
    result.state=old;result.state.initialized=true;result.state.count=m->count;result.residual_n=worst;
    memcpy(result.state.traction,t,n*sizeof(double));memcpy(result.state.relative_m,q,n*sizeof(double));
    for(size_t g=0;g<m->count;g++){
        size_t a=3*g;result.mode[g]=mode[g];double compression=fmin(0,q[a]+m->gap_m[g]);
        result.pad_traction[a]=m->normal_stiffness[g]*compression;
        result.normal_energy_j+=.5*m->normal_stiffness[g]*compression*compression;
        for(size_t i=0;i<2;i++){
            double traction=t[a+1+i],z=old.slip_m[g][i];
            result.pad_traction[a+1+i]=traction;
            if(mode[g]==0)z=q[a+1+i];else if(mode[g]==2)z=q[a+1+i]-traction/m->shear_stiffness[g];
            result.state.slip_m[g][i]=z;result.shear_energy_j+=.5*traction*traction/m->shear_stiffness[g];
            if(mode[g]==2)result.dissipation_increment_j+=traction*(z-old.slip_m[g][i]);
        }
    }
    if(!isfinite(result.normal_energy_j)||!isfinite(result.shear_energy_j)||!isfinite(result.dissipation_increment_j)||result.dissipation_increment_j< -1e-9)
        return fail(diag,CORE_STRUCTURAL_INVALID_MODEL,"Contact energy/dissipation overflow or negative plastic work");
    result.dissipation_increment_j=fmax(0,result.dissipation_increment_j);
    result.state.accumulated_dissipation_j+=result.dissipation_increment_j;
    if(!isfinite(result.state.accumulated_dissipation_j))return fail(diag,CORE_STRUCTURAL_INVALID_MODEL,"Dissipation history overflow");
    *out=result;return fail(diag,CORE_STRUCTURAL_OK,"Accepted compression/contact friction candidate");
}
