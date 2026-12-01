#include "core_structural_transient_internal.h"
#include "core_structural_plate_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
static void scatter(double *out,size_t full,const size_t *dof,size_t n,const double *matrix){for(size_t i=0;i<n;i++)for(size_t j=0;j<n;j++)out[dof[i]*full+dof[j]]+=matrix[i*n+j];}
CoreStructuralStatus st_full_operators(CoreStructuralTransient *o,CoreStructuralDiagnostic *d){
    const CoreStructuralDynamicView *v=core_structural_dynamic_view(o->system);size_t f=v->coordinates;
    if(o->frame){const CoreStructuralFrameOperatorView *w=core_structural_frame_operators_view(o->frame);memcpy(o->full_k,w->stiffness,f*f*sizeof(double));memcpy(o->full_m,w->mass,f*f*sizeof(double));memcpy(o->full_f,w->force,f*sizeof(double));return CORE_STRUCTURAL_OK;}
    CmWork *w=core_calloc(1,sizeof(*w));if(!w)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Transient recovery workspace failed");
    w->result=core_calloc(1,sizeof(*w->result));if(!w->result){core_free(w);return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Transient recovery mesh failed");}w->model=o->model;w->scratch_bytes=sizeof(*w)+sizeof(*w->result);
    CoreStructuralStatus s=cm_mesh(o->model,&w->result->mesh,d);bool plate=o->model->profile==CORE_STRUCTURAL_PLATE_2D;unsigned c=plate?3:2;
    if(s==CORE_STRUCTURAL_OK)s=plate?cp_constraints(w,d):cm_constraints(w,d);
    if(s==CORE_STRUCTURAL_OK){
        size_t n=v->free_coordinates,rows=w->constraint_count,reactions=w->result->reaction_count*3;
        size_t reduction=(rows*(f+reactions)+f*8+f*n*2+n*n+n*4)*sizeof(double);
        size_t owner=(3*n*n+2*f*f+f)*sizeof(double)+sizeof(*o)+sizeof(*o->model)+2*sizeof(CoreStructuralTransientFields)+2*sizeof(CoreStructuralTransientForces);
        if(v->scratch_estimate_bytes+owner+w->scratch_bytes+reduction>128u*1024u*1024u)s=cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Combined full recovery allocation exceeds128MiB");
    }
    if(s==CORE_STRUCTURAL_OK)s=cm_reduce(w,d);
    if(s==CORE_STRUCTURAL_OK)s=plate?cp_assemble(w,d):cm_assemble(w,d);
    if(s!=CORE_STRUCTURAL_OK)goto done;
    memcpy(o->full_f,w->force,f*sizeof(double));double g=1/sqrt(3.0);
    for(size_t cell=0;cell<v->mesh->cell_count;cell++){
        const CoreStructuralMeshCell *e=&v->mesh->cells[cell];const CoreStructuralPanel *p=&o->model->panels[cs_find(o->model->panels,o->model->panel_count,sizeof(*o->model->panels),e->panel_id)];
        const CoreStructuralMaterial *mat=&o->model->materials[cs_find(o->model->materials,o->model->material_count,sizeof(*o->model->materials),p->material)];
        double k[144]={0},mass[144]={0},body[8],xy[8];size_t dofs[12];
        s=plate?cp_element(w,cell,k,d):cm_element(w,cell,k,body,d);if(s!=CORE_STRUCTURAL_OK)goto done;
        for(size_t i=0;i<4;i++){xy[i*2]=v->mesh->nodes[e->nodes[i]].x_m;xy[i*2+1]=v->mesh->nodes[e->nodes[i]].y_m;for(unsigned j=0;j<c;j++)dofs[c*i+j]=c*e->nodes[i]+j;}
        for(unsigned q=0;q<4;q++){
            double shape[4],b[24],jac,quality;s=cm_shape(xy,q&1?g:-g,q&2?g:-g,shape,b,&jac,&quality,d);if(s!=CORE_STRUCTURAL_OK)goto done;
            for(size_t i=0;i<4;i++)for(size_t j=0;j<4;j++)for(unsigned axis=0;axis<c;axis++)mass[(c*i+axis)*(4*c)+c*j+axis]+=mat->density_kg_m3*p->thickness_m*jac*shape[i]*shape[j]*(plate&&axis?p->thickness_m*p->thickness_m/12:1);
        }scatter(o->full_k,f,dofs,4*c,k);scatter(o->full_m,f,dofs,4*c,mass);
    }
    for(size_t k=0;k<w->spring_count;k++){const CmSpring *spring=&w->springs[k];for(size_t i=0;i<spring->row.count;i++)for(size_t j=0;j<spring->row.count;j++)o->full_k[spring->row.dofs[i]*f+spring->row.dofs[j]]+=spring->k*spring->row.coefficients[i]*spring->row.coefficients[j];}
    /* Independently assembled full operators must reproduce the admitted pullback. */
    for(size_t a=0;a<f;a++)for(size_t b=0;b<f;b++)if(!isfinite(o->full_k[a*f+b])||!isfinite(o->full_m[a*f+b])){s=cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Full transient operator overflow");goto done;}
done:
    core_free(w->constraints);core_free(w->springs);core_free(w->equations);core_free(w->reactions);core_free(w->stiffness);core_free(w->rhs);core_free(w->force);core_free(w->displacement);core_free(w->scale);core_free(w->rb_basis);core_free(w->pivots);core_free(w->free_index);core_free(w->pivot_row);core_free(w->free_dofs);core_free(w->map_offsets);core_free(w->map_columns);core_free(w->map_values);core_free(w->result);core_free(w);return s;
}
CoreStructuralStatus st_forces(const CoreStructuralTransient *o,const CoreStructuralTransientState *state,CoreStructuralTransientForces *out,CoreStructuralDiagnostic *d){
    if(!o||!out)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing transient force owner/output");
    CoreStructuralTransientForces result={0};const CoreStructuralDynamicView *w=core_structural_dynamic_view(o->system);size_t f=w->coordinates,n=w->free_coordinates;result.count=f;
    for(size_t i=0;i<f;i++)for(size_t j=w->map_offsets[i];j<w->map_offsets[i+1];j++){size_t k=w->map_columns[j];double x=w->map_values[j];result.u[i]+=x*state->physical.u[k];result.v[i]+=x*state->physical.v[k];result.a[i]+=x*state->physical.a[k];}
    double pu[CORE_STRUCTURAL_TRANSIENT_FULL]={0},pv[CORE_STRUCTURAL_TRANSIENT_FULL]={0},pa[CORE_STRUCTURAL_TRANSIENT_FULL]={0};CoreStructuralStatus motion=st_motion_values(o,state->physical.time,pu,pv,pa,d);if(motion!=CORE_STRUCTURAL_OK)return motion;
    for(size_t i=0;i<f;i++){result.u[i]+=pu[i];result.v[i]+=pv[i];result.a[i]+=pa[i];}
    double projected[CORE_STRUCTURAL_TRANSIENT_FREE]={0},scale[CORE_STRUCTURAL_TRANSIENT_FREE]={0},applied[CORE_STRUCTURAL_TRANSIENT_FULL];CoreStructuralStatus fs=st_applied_force(o,state->physical.time,state->load_factor,applied,d);if(fs!=CORE_STRUCTURAL_OK)return fs;
    for(size_t i=0;i<f;i++){
        result.applied[i]=applied[i];double row_scale=fabs(result.applied[i]);
        for(size_t j=0;j<f;j++){double ku=o->full_k[i*f+j]*result.u[j],ma=o->full_m[i*f+j]*result.a[j],cv=(o->settings.alpha_m*o->full_m[i*f+j]+o->settings.beta_k*o->full_k[i*f+j])*result.v[j];result.elastic[i]+=ku;result.inertial[i]+=ma;result.damping[i]+=cv;row_scale+=fabs(ku)+fabs(ma)+fabs(cv);}
        result.constraint[i]=result.elastic[i]+result.inertial[i]+result.damping[i]-result.applied[i];
        if(!isfinite(result.constraint[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Full transient force overflow");
        for(size_t j=w->map_offsets[i];j<w->map_offsets[i+1];j++){size_t k=w->map_columns[j];double x=w->map_values[j];projected[k]+=x*result.constraint[i];scale[k]+=fabs(x)*row_scale;}
    }
    double r=0,b=0;for(size_t i=0;i<n;i++){r=hypot(r,projected[i]);b=hypot(b,scale[i]);}result.projected_relative_residual=r/fmax(b,1e-300);
    if(!isfinite(result.projected_relative_residual)||result.projected_relative_residual>1e-10)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Full transient constraint pullback balance failed");*out=result;return CORE_STRUCTURAL_OK;
}

CoreStructuralStatus core_structural_transient_forces(const CoreStructuralTransient *o,CoreStructuralTransientForces *out,CoreStructuralDiagnostic *d){return st_forces(o,o?&o->accepted:NULL,out,d);}
