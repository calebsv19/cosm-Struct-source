#include "core_structural_fiber_beam_internal.h"
#include <float.h>
#include <math.h>
#include <string.h>

static CoreStructuralStatus correction(const CsFiberSystem *m,CsFiberWork *w,double delta[27],CoreStructuralDiagnostic *d) {
    size_t map[27],n=0;double a[27][27]={{0}},rhs[27]={0},scale[27]={0};memset(delta,0,27*sizeof(double));
    for(size_t i=0;i<m->dofs;i++)if(!m->fixed[i])map[n++]=i;
    for(size_t i=0;i<n;i++) {
        double diagonal=w->stiffness[map[i]][map[i]];
        if(!(diagonal>0)||!isfinite(diagonal))return cs_diagnostic(d,CORE_STRUCTURAL_UNDERCONSTRAINED,NULL,"Singular beam tangent");
        scale[i]=sqrt(diagonal);
    }
    for(size_t i=0;i<n;i++) {
        rhs[i]=(w->result.applied[map[i]]-w->result.internal[map[i]])/scale[i];
        for(size_t j=0;j<n;j++)a[i][j]=(w->stiffness[map[i]][map[j]]/scale[i])/scale[j];
    }
    for(size_t i=0;i<n;i++)for(size_t j=0;j<=i;j++) {
        double v=a[i][j];for(size_t k=0;k<j;k++)v-=a[i][k]*a[j][k];
        if(i==j){if(!isfinite(v)||v<=1e-12)return cs_diagnostic(d,CORE_STRUCTURAL_ILL_CONDITIONED,NULL,"Beam scaled tangent pivot <=1e-12");a[i][i]=sqrt(v);}
        else a[i][j]=v/a[j][j];
    }
    for(size_t i=0;i<n;i++){for(size_t j=0;j<i;j++)rhs[i]-=a[i][j]*rhs[j];rhs[i]/=a[i][i];}
    for(size_t p=n;p>0;p--){size_t i=p-1;for(size_t j=i+1;j<n;j++)rhs[i]-=a[j][i]*rhs[j];rhs[i]/=a[i][i];}
    w->result.correction_m=w->result.correction_rad=0;
    for(size_t i=0;i<n;i++) {
        double v=rhs[i]/scale[i];if(!isfinite(v))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Beam correction overflow");delta[map[i]]=v;
        if(map[i]%3==2)w->result.correction_rad=fmax(w->result.correction_rad,fabs(v));else w->result.correction_m=fmax(w->result.correction_m,fabs(v));
    }
    return CORE_STRUCTURAL_OK;
}
static double merit(const CsFiberSystem *m,const CsFiberWork *w) {
    const CoreStructuralFiberBeamResult *r=&w->result;
    double force=m->force_scale,moment=m->moment_scale;
    double actual_force=0,actual_moment=0,force_roundoff=0,moment_roundoff=0;
    for(size_t i=0;i<m->dofs;i++) {
        double v=fmax(fabs(r->applied[i]),fabs(r->internal[i]));if(i%3==2)moment=fmax(moment,v);else force=fmax(force,v);
        if(i%3==2)actual_moment=fmax(actual_moment,v);else actual_force=fmax(actual_force,v);
        if(!m->fixed[i]) {
            double row=0;
            for(size_t j=0;j<m->dofs;j++)row+=fabs(w->stiffness[i][j])*fabs(r->displacement[j]);
            if(!isfinite(row))return INFINITY;
            if(i%3==2)moment_roundoff=fmax(moment_roundoff,row);else force_roundoff=fmax(force_roundoff,row);
        }
    }
    /* Yield capacity is a legacy upper bound, not the force actually being
     * balanced. Summing capacity over more members must not admit a larger
     * residual for the same elastic problem. Retain the old gate and require
     * actual-force convergence too. A separate tangent*displacement arithmetic
     * allowance avoids requesting precision below cancellation roundoff; it
     * never relaxes the legacy criterion or the correction/stability gates. */
    double legacy=fmax(r->residual_n/(1e-8+1e-10*force),r->residual_nm/(1e-10+1e-10*moment));
    double actual=fmax(r->residual_n/(1e-8+1e-10*actual_force+32*DBL_EPSILON*force_roundoff),
                       r->residual_nm/(1e-10+1e-10*actual_moment+32*DBL_EPSILON*moment_roundoff));
    return fmax(legacy,actual);
}
CoreStructuralStatus cs_fiber_system_solve(const CsFiberSystem *m,const CoreStructuralFiberBeamTarget *target,CsFiberWork *w,size_t limit,
    CoreStructuralFiberBeamCancel cancel,void *context,CoreStructuralDiagnostic *d) {
    size_t n=m->dofs;
    /* Absolute prescribed coordinates; callers select bounded increments.
     * Unlike the axial chain, rotation/transverse motion cannot be interpolated
     * independently without inventing a coupled constraint path. */
    for(size_t i=0;i<n;i++)if(m->fixed[i])w->result.displacement[i]=target->displacement[i];
    for(size_t iteration=0;iteration<limit;iteration++) {
        if(cs_fiber_cancel(cancel,context,d))return CORE_STRUCTURAL_CANCELLED;
        CoreStructuralStatus status=m->evaluate(m->model,target,w,d);if(status!=CORE_STRUCTURAL_OK)return status;
        double delta[27];status=correction(m,w,delta,d);if(status!=CORE_STRUCTURAL_OK)return status;
        double move=0,rotate=0;
        for(size_t i=0;i<n;i++)if(i%3==2)rotate=fmax(rotate,fabs(w->result.displacement[i]));else move=fmax(move,fabs(w->result.displacement[i]));
        double residual=merit(m,w);w->result.iterations=iteration+1;
        if(residual<=1&&w->result.correction_m<=1e-12+1e-10*move&&w->result.correction_rad<=1e-12+1e-10*rotate)return CORE_STRUCTURAL_OK;
        bool accepted=false,hit_stability=false;CoreStructuralDiagnostic stability_d={0};
        /* At held yield corners the first tangent is directionless/elastic.
         * If it is not a descent direction, use the smallest admissible trial
         * to select directional active branches at the unchanged residual.
         * Every probe remains private; no history is committed by this loop. */
        for(unsigned direction=0;direction<4&&!accepted;direction++) {
            double tangent[27][27];bool have_tangent=false;
            for(unsigned attempt=0;attempt<16;attempt++) {
                if(cs_fiber_cancel(cancel,context,d))return CORE_STRUCTURAL_CANCELLED;
                double alpha=ldexp(1.0,-(int)attempt);CsFiberWork candidate=*w;
                for(size_t i=0;i<n;i++)candidate.result.displacement[i]+=alpha*delta[i];
                status=m->evaluate(m->model,target,&candidate,d);
                if(m->energy_line_search&&status==CORE_STRUCTURAL_UNDERCONSTRAINED&&d){hit_stability=true;stability_d=*d;}
                double next=status==CORE_STRUCTURAL_OK?merit(m,&candidate):INFINITY;
                if(status==CORE_STRUCTURAL_OK){memcpy(tangent,candidate.stiffness,sizeof(tangent));have_tangent=true;}
                bool descent=next<=(1-1e-4*alpha)*residual||next<=1;
                if(m->energy_line_search&&status==CORE_STRUCTURAL_OK){double old_phi=w->incremental_potential_j+w->result.elastic_energy_j+w->result.hardening_energy_j+w->result.dissipation_j,new_phi=candidate.incremental_potential_j+candidate.result.elastic_energy_j+candidate.result.hardening_energy_j+candidate.result.dissipation_j,slope=0;for(size_t i=0;i<n;i++){old_phi-=target->load[i]*w->result.displacement[i];new_phi-=target->load[i]*candidate.result.displacement[i];slope+=(w->result.internal[i]-target->load[i])*delta[i];}descent=new_phi<=old_phi+1e-4*alpha*slope+1e-12*fmax(1,fabs(old_phi))||next<=1;}
                if(descent){*w=candidate;accepted=true;break;}
            }
            if(!accepted&&have_tangent){memcpy(w->stiffness,tangent,sizeof(tangent));status=correction(m,w,delta,d);if(status!=CORE_STRUCTURAL_OK)return status;}
            else if(!accepted)break;
        }
        if(!accepted){if(hit_stability){if(d)*d=stability_d;return CORE_STRUCTURAL_UNDERCONSTRAINED;}return cs_diagnostic(d,CORE_STRUCTURAL_NONCONVERGENCE,NULL,"Beam bounded line search failed");}
    }
    return cs_diagnostic(d,CORE_STRUCTURAL_NONCONVERGENCE,NULL,"Beam iteration limit reached");
}

static CoreStructuralStatus beam_evaluate(const void *model,const CoreStructuralFiberBeamTarget *target,CsFiberWork *w,CoreStructuralDiagnostic *d){return cs_fiber_evaluate(model,target,w,d);}
CoreStructuralStatus cs_fiber_solve(const CoreStructuralFiberBeamModel *m,const CoreStructuralFiberBeamTarget *target,CsFiberWork *w,size_t limit,CoreStructuralFiberBeamCancel cancel,void *context,CoreStructuralDiagnostic *d){
    CsFiberSystem system={.dofs=3*(m->elements+1),.fixed=m->fixed,.model=m,.evaluate=beam_evaluate};
    for(size_t f=0;f<m->fibers;f++){double v=m->fiber_area_m2[f]*m->material[f].yield_stress_pa;system.force_scale+=v;system.moment_scale+=v*fabs(m->fiber_y_m[f]);}
    return cs_fiber_system_solve(&system,target,w,limit,cancel,context,d);
}
