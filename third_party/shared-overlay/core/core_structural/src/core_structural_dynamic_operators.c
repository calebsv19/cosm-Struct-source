#include "core_structural_dynamic_internal.h"
#include "core_base.h"
#include "core_structural_dynamic_system_internal.h"
#include <math.h>
#include <string.h>
static CoreStructuralStatus positive(const double *matrix,size_t n,bool mass,double *minimum,CoreStructuralDiagnostic *d) {
    double *factor=core_calloc(n*n,sizeof(double));if(!factor&&n)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Operator factor allocation failed");
    CoreStructuralStatus status=CORE_STRUCTURAL_OK;*minimum=1;
#ifdef CORE_STRUCTURAL_SKYLINE
    status=sd_skyline_factor(matrix,n,factor,NULL,d);
    if(status==CORE_STRUCTURAL_CAPACITY){core_free(factor);return status;}
    if(status==CORE_STRUCTURAL_OK)for(size_t i=0;i<n;i++)*minimum=fmin(*minimum,factor[i*n+i]*factor[i*n+i]/matrix[i*n+i]);
    goto done;
#endif
    for(size_t i=0;i<n;i++)if(!(matrix[i*n+i]>0)){status=mass?CORE_STRUCTURAL_UNSUPPORTED:CORE_STRUCTURAL_UNDERCONSTRAINED;goto done;}
    for(size_t i=0;i<n;i++)for(size_t j=0;j<=i;j++){
        double x=(matrix[i*n+j]/sqrt(matrix[i*n+i]))/sqrt(matrix[j*n+j]);
        for(size_t k=0;k<j;k++)x-=factor[i*n+k]*factor[j*n+k];
        if(!isfinite(x)){status=CORE_STRUCTURAL_NUMERICAL_FAILURE;goto done;}
        if(i==j){
            if(x<*minimum)*minimum=x;
            if(x<=1e-10){status=mass?CORE_STRUCTURAL_UNSUPPORTED:x<=1e-12?CORE_STRUCTURAL_UNDERCONSTRAINED:CORE_STRUCTURAL_ILL_CONDITIONED;goto done;}
            factor[i*n+j]=sqrt(x);
        }else factor[i*n+j]=x/factor[j*n+j];
    }
done:
    core_free(factor);
    if(status!=CORE_STRUCTURAL_OK)return cs_diagnostic(d,status,NULL,mass?"Singular or ill-conditioned dynamic mass; algebraic coordinates not admitted":"Unrestrained or ill-conditioned dynamic frame stiffness");
    return status;
}
void core_structural_frame_operators_destroy(CoreStructuralFrameOperators *o){if(o){core_free(o->storage);core_free(o);}}
const CoreStructuralFrameOperatorView *core_structural_frame_operators_view(const CoreStructuralFrameOperators *o){return o?&o->view:NULL;}
CoreStructuralStatus core_structural_frame_operators_build(const CoreStructuralModel *m,const CoreStructuralFrameInertia *mass,
    CoreStructuralFrameOperators **owner,CoreStructuralDiagnostic *d) {
    if(!owner||!m)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing dynamic model/owner");
    CoreStructuralStatus status=core_structural_validate(m,d);if(status!=CORE_STRUCTURAL_OK)return status;
    if(m->profile!=CORE_STRUCTURAL_FRAME_2D)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Dynamic operators are frame-only through SS7.3");
    CoreStructuralFrameInertia empty={0};if(!mass)mass=&empty;
    if(mass->count>128)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Attached mass capacity exceeded");
    CoreStructuralFrameOperators *o=core_calloc(1,sizeof(*o));CsFrameCompiled *compiled=core_calloc(1,sizeof(*compiled));
    if(!o||!compiled){status=cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Dynamic compile allocation failed");goto done;}
    status=cd_compile(m,mass,compiled,o,d);if(status!=CORE_STRUCTURAL_OK)goto done;
    size_t n=o->view.coordinates,r=o->view.free_coordinates;
    size_t values=2*n*n+2*r*r+n+r;
    o->view.allocated_bytes=sizeof(*o)+sizeof(*compiled)+(values+r*r)*sizeof(double);
    if(o->view.allocated_bytes>CORE_STRUCTURAL_FRAME_DYNAMIC_BYTES){status=cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Dynamic scratch estimate exceeds128MiB");goto done;}
    o->storage=core_calloc(values,sizeof(double));if(!o->storage){status=cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Dynamic matrix allocation failed");goto done;}
    o->view.stiffness=o->storage;o->view.mass=o->storage+n*n;o->view.force=o->storage+2*n*n;
    o->view.reduced_stiffness=o->view.force+n;o->view.reduced_mass=o->view.reduced_stiffness+r*r;o->view.reduced_force=o->view.reduced_mass+r*r;
    status=cd_assemble(m,mass,compiled,o,d);if(status!=CORE_STRUCTURAL_OK)goto done;
    status=positive(o->view.reduced_stiffness,r,false,&o->view.stiffness_pivot,d);if(status!=CORE_STRUCTURAL_OK)goto done;
    status=positive(o->view.reduced_mass,r,true,&o->view.mass_pivot,d);if(status!=CORE_STRUCTURAL_OK)goto done;
    core_structural_frame_operators_destroy(*owner);*owner=o;o=NULL;
done:
    core_free(compiled);core_structural_frame_operators_destroy(o);return status;
}
CoreStructuralStatus core_structural_frame_operators_expand(const CoreStructuralFrameOperators *o,const double *q,size_t count,double *full,size_t capacity){
    if(!o||(!q&&count)||!full||count!=o->view.free_coordinates||capacity<o->view.coordinates)return CORE_STRUCTURAL_INVALID_ARGUMENT;
    uintptr_t source=(uintptr_t)q,target=(uintptr_t)full;
    if(count&&source<target+o->view.coordinates*sizeof(double)&&target<source+count*sizeof(double))return CORE_STRUCTURAL_INVALID_ARGUMENT;
    for(size_t i=0;i<count;i++)if(!isfinite(q[i]))return CORE_STRUCTURAL_INVALID_ARGUMENT;
    for(size_t i=0;i<o->view.coordinates;i++)full[i]=o->order[i].free_index>=0?q[o->order[i].free_index]:0;
    return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_frame_operators_member(const CoreStructuralFrameOperators *o,const char *id,const double *full,size_t count,double u[6],double force[6]){
    if(!o||!id||!full||!u||!force||count!=o->view.coordinates)return CORE_STRUCTURAL_INVALID_ARGUMENT;
    int index=cs_find(o->members,o->member_count,sizeof(o->members[0]),id);if(index<0)return CORE_STRUCTURAL_INVALID_ARGUMENT;
    for(size_t i=0;i<count;i++)if(!isfinite(full[i]))return CORE_STRUCTURAL_INVALID_ARGUMENT;
    const CdMember *e=&o->members[index];double co=e->element.cosine,si=e->element.sine,g[6],local[6],f[6];
    for(size_t i=0;i<6;i++)g[i]=full[e->dofs[i]];
    for(size_t end=0;end<2;end++){size_t i=end*3;local[i]=co*g[i]+si*g[i+1];local[i+1]=-si*g[i]+co*g[i+1];local[i+2]=g[i+2];}
    for(size_t i=0;i<6;i++){f[i]=-e->local_load[i];for(size_t j=0;j<6;j++)f[i]+=e->element.local_stiffness[i*6+j]*local[j];if(!isfinite(f[i])||!isfinite(local[i]))return CORE_STRUCTURAL_NUMERICAL_FAILURE;}
    memcpy(u,local,sizeof(local));memcpy(force,f,sizeof(f));return CORE_STRUCTURAL_OK;
}
