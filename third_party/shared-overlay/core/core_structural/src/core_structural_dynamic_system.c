#include "core_structural_dynamic_system_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
CoreStructuralStatus sd_factor(const double *a,size_t n,double *l,CoreStructuralDiagnostic *d){
#ifdef CORE_STRUCTURAL_SKYLINE
    return sd_skyline_factor(a,n,l,NULL,d);
#endif
    memset(l,0,n*n*sizeof(double));
    for(size_t i=0;i<n;i++)if(!isfinite(a[i*n+i])||!(a[i*n+i]>0))return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Nonpositive dynamic operator; massless/rigid algebraic modes not admitted");
    for(size_t i=0;i<n;i++)for(size_t j=0;j<=i;j++){
        double x=(a[i*n+j]/sqrt(a[i*n+i]))/sqrt(a[j*n+j]);
        for(size_t k=0;k<j;k++)x-=l[i*n+k]*l[j*n+k];
        if(!isfinite(x))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Dynamic factor overflow");
        if(i==j){if(x<=1e-10)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Singular/ill-conditioned dynamic operator");l[i*n+j]=sqrt(x);}else l[i*n+j]=x/l[j*n+j];
    }
    for(size_t i=0;i<n;i++)for(size_t j=0;j<=i;j++)l[i*n+j]*=sqrt(a[i*n+i]);
    return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus sd_solve(const double *a,const double *b,size_t n,double *x,CoreStructuralDiagnostic *d){
    double *l=core_calloc(n*n?n*n:1,sizeof(double));if(!l)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Dynamic solve allocation failed");
    CoreStructuralStatus s=sd_factor(a,n,l,d);if(s==CORE_STRUCTURAL_OK){
        for(size_t i=0;i<n;i++){x[i]=b[i];for(size_t j=0;j<i;j++)x[i]-=l[i*n+j]*x[j];x[i]/=l[i*n+i];}
        for(size_t i=n;i-->0;){for(size_t j=i+1;j<n;j++)x[i]-=l[j*n+i]*x[j];x[i]/=l[i*n+i];if(!isfinite(x[i]))s=cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Nonfinite dynamic solution");}
    }core_free(l);return s;
}
CoreStructuralStatus sd_allocate(CoreStructuralDynamicSystem *o,size_t n,size_t full,size_t terms,CoreStructuralDiagnostic *d){
    if(n>768||full>2048||terms>2048*768)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Dynamic foundation coordinate/map cap exceeded");
    size_t bytes=(2*n*n+n+terms)*sizeof(double)+(full+1+terms+n)*sizeof(size_t)+full*sizeof(CoreStructuralDynamicDof)+sizeof(*o);
    if(bytes>128u*1024u*1024u)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Dynamic foundation storage cap exceeded");
    o->data=core_calloc(2*n*n+n+terms+1,sizeof(double));o->indices=core_calloc(full+1+terms+n,sizeof(size_t));o->order=core_calloc(full?full:1,sizeof(*o->order));
    if(!o->data||!o->indices||!o->order)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Dynamic system allocation failed");
    o->view.coordinates=full;o->view.free_coordinates=n;o->view.map_terms=terms;o->view.scratch_estimate_bytes=bytes;
    o->view.stiffness=o->data;o->view.mass=o->data+n*n;o->view.force=o->data+2*n*n;o->view.map_values=o->data+2*n*n+n;
    o->view.map_offsets=o->indices;o->view.map_columns=o->indices+full+1;o->view.order=o->order;o->view.free_full_indices=o->indices+full+1+terms;for(size_t i=0;i<n;i++)((size_t *)o->view.free_full_indices)[i]=SIZE_MAX;return CORE_STRUCTURAL_OK;
}
void core_structural_dynamic_destroy(CoreStructuralDynamicSystem *o){if(o){core_free(o->data);core_free(o->indices);core_free(o->mesh);core_free(o->order);core_free(o);}}
const CoreStructuralDynamicView *core_structural_dynamic_view(const CoreStructuralDynamicSystem *o){return o?&o->view:NULL;}
CoreStructuralStatus core_structural_dynamic_build(const CoreStructuralModel *m,const CoreStructuralFrameInertia *payload,CoreStructuralDynamicSystem **owner,CoreStructuralDiagnostic *d){
    if(!owner||!m)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing dynamic system model/owner");
    CoreStructuralStatus s=core_structural_validate(m,d);if(s!=CORE_STRUCTURAL_OK)return s;
    CoreStructuralDynamicSystem *o=core_calloc(1,sizeof(*o));if(!o)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Dynamic owner allocation failed");o->view.profile=m->profile;
    if(m->profile==CORE_STRUCTURAL_FRAME_2D){
        CoreStructuralFrameOperators *frame=NULL;s=core_structural_frame_operators_build(m,payload,&frame,d);
        if(s==CORE_STRUCTURAL_OK){const CoreStructuralFrameOperatorView *v=core_structural_frame_operators_view(frame);size_t terms=0;for(size_t i=0;i<v->coordinates;i++)terms+=v->order[i].free_index>=0;
            s=sd_allocate(o,v->free_coordinates,v->coordinates,terms,d);
            if(s==CORE_STRUCTURAL_OK){size_t n=v->free_coordinates;memcpy(o->data,v->reduced_stiffness,n*n*sizeof(double));memcpy(o->data+n*n,v->reduced_mass,n*n*sizeof(double));memcpy(o->data+2*n*n,v->reduced_force,n*sizeof(double));
                size_t offset=0;for(size_t i=0;i<v->coordinates;i++){o->indices[i]=offset;(void)snprintf(o->order[i].id,96,"%s",v->order[i].id);o->order[i].component=v->order[i].component;o->order[i].kind=v->order[i].member_end;if(v->order[i].free_index>=0){if(o->view.free_full_indices[v->order[i].free_index]==SIZE_MAX)((size_t *)o->view.free_full_indices)[v->order[i].free_index]=i;o->indices[v->coordinates+1+offset]=(size_t)v->order[i].free_index;((double *)o->view.map_values)[offset++]=1;}}o->indices[v->coordinates]=offset;o->view.mass_kg=v->member_mass_kg+v->attached_mass_kg;
                o->view.scratch_estimate_bytes+=v->allocated_bytes;
            }
        }core_structural_frame_operators_destroy(frame);
    }else if(payload&&(payload->count||payload->axial_member_count))s=cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Panel payload/axial-member mapping is not admitted at this checkpoint");
    else s=sd_panel(m,o,d);
    if(s==CORE_STRUCTURAL_OK){size_t n=o->view.free_coordinates;double *l=core_calloc(n*n?n*n:1,sizeof(double));if(!l)s=cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"System admission allocation failed");else{
        s=sd_factor(o->view.stiffness,n,l,d);if(s==CORE_STRUCTURAL_OK)s=sd_factor(o->view.mass,n,l,d);core_free(l);o->view.scratch_estimate_bytes+=n*n*sizeof(double);}}
    if(s==CORE_STRUCTURAL_OK&&o->view.scratch_estimate_bytes>128u*1024u*1024u)s=cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Combined dynamic peak estimate exceeds128MiB");
    if(s==CORE_STRUCTURAL_OK){core_structural_dynamic_destroy(*owner);*owner=o;o=NULL;}core_structural_dynamic_destroy(o);return s;
}
