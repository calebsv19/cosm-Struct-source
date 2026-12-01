#include "core_structural_softening_beam.h"
#include "core_structural_internal.h"
#include "core_structural_softening_beam_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
static CoreStructuralStatus fail(CoreStructuralDiagnostic *d,CoreStructuralStatus s,const char *m){return cs_diagnostic(d,s,NULL,m);}
static bool cancel(CoreStructuralSofteningBeamCancel cb,void *ctx){return cb&&cb(ctx);}
void core_structural_softening_beam_destroy(CoreStructuralSofteningBeam *o){if(o){for(size_t i=0;i<32;i++)core_structural_softening_destroy(o->points[i]);core_free(o);}}
CoreStructuralStatus core_structural_softening_beam_create(const CoreStructuralSofteningBeamModel *m,CoreStructuralSofteningBeam **out,CoreStructuralDiagnostic *d){
    if(!m||!out||*out||!isfinite(m->length_m)||m->length_m<.01||m->length_m>3||m->fibers<2||m->fibers>16)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Invalid bending-band model/destination");
    double trigger=0;CoreStructuralStatus admission=cs_beam_separation_admit(m,&trigger,d);if(admission!=CORE_STRUCTURAL_OK)return admission;
    CoreStructuralSofteningBeam *o=core_calloc(1,sizeof(*o));if(!o)return fail(d,CORE_STRUCTURAL_ALLOCATION_FAILED,"Bending owner allocation failed");o->model=*m;o->accepted.fibers=m->fibers;
    CoreStructuralStatus status=CORE_STRUCTURAL_OK;
    for(size_t f=0;f<m->fibers;f++){
        if(!isfinite(m->y_m[f])||m->y_m[f]==0||fabs(m->y_m[f])>m->length_m/4||!isfinite(m->area_m2[f])||m->area_m2[f]<=0||m->area_m2[f]>1||m->material[f].band_length_m!=m->length_m){status=fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Fibers need finite nonzero y, positive area and band length equal to beam length");break;}
        o->accepted.axial_tangent_n+=m->area_m2[f]*m->material[f].youngs_modulus_pa;
        for(size_t g=0;g<2;g++){status=core_structural_softening_create_bending(&m->material[f],&o->points[g*m->fibers+f],d);if(status!=CORE_STRUCTURAL_OK)break;}
        if(status!=CORE_STRUCTURAL_OK)break;
    }
    if(status==CORE_STRUCTURAL_OK&&(!isfinite(o->accepted.axial_tangent_n)||o->accepted.axial_tangent_n<=0))status=fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Invalid axial stiffness");
    if(status!=CORE_STRUCTURAL_OK){core_structural_softening_beam_destroy(o);return status;}*out=o;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_softening_beam_read(const CoreStructuralSofteningBeam *o,CoreStructuralSofteningBeamResult *out,CoreStructuralDiagnostic *d){if(!o||!out)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Missing bending read owner/output");*out=o->accepted;return CORE_STRUCTURAL_OK;}
static CoreStructuralStatus evaluate(const CoreStructuralSofteningBeam *o,double sag,double axial,CoreStructuralSofteningBeamResult *r,CoreStructuralDiagnostic *d){
    const CoreStructuralSofteningBeamModel *m=&o->model;memset(r,0,sizeof(*r));r->fibers=m->fibers;r->step=o->accepted.step+1;r->sag_m=sag;r->axial_strain=axial;r->curvature_per_m=8*sag/(m->length_m*m->length_m);
    r->displacement[2]=-4*sag/m->length_m;r->displacement[5]=-r->displacement[2];r->displacement[3]=axial*m->length_m;
    for(size_t g=0;g<2;g++)for(size_t f=0;f<m->fibers;f++){
        size_t p=g*m->fibers+f;double sign=m->y_m[f]>0?-1:1,volume=m->area_m2[f]*m->length_m/2,strain=sign*(axial-m->y_m[f]*r->curvature_per_m);CoreStructuralSofteningTrial trial;
        CoreStructuralStatus status=core_structural_softening_trial(o->points[p],strain,&trial,d);if(status!=CORE_STRUCTURAL_OK)return status;r->material[p]=trial.state;
        r->axial_force_n+=.5*m->area_m2[f]*sign*trial.state.stress_pa;r->moment_nm-=.5*m->area_m2[f]*m->y_m[f]*sign*trial.state.stress_pa;r->axial_tangent_n+=.5*m->area_m2[f]*trial.tangent_pa;
        r->elastic_energy_j+=volume*trial.state.elastic_energy_j_m3;r->hardening_energy_j+=volume*trial.state.hardening_energy_j_m3;r->plastic_dissipation_j+=volume*trial.state.plastic_dissipation_j_m3;r->damage_dissipation_j+=volume*trial.state.damage_dissipation_j_m3;r->work_j+=volume*trial.state.work_j_m3;r->peak_damage=fmax(r->peak_damage,trial.state.damage);
    }
    r->residual_n=fabs(r->axial_force_n);r->reaction[0]=-r->axial_force_n;r->reaction[2]=-r->moment_nm;r->reaction[5]=r->moment_nm;r->peak_moment_nm=fmax(o->accepted.peak_moment_nm,r->moment_nm);
    if(!isfinite(r->work_j)||!isfinite(r->axial_tangent_n)||!isfinite(r->moment_nm)||!isfinite(r->axial_force_n))return fail(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,"Bending result overflow");
    if(r->axial_tangent_n<=0)return fail(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,"Free axial tangent lost positive stiffness; stop before instability");return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_softening_beam_step(CoreStructuralSofteningBeam *o,uint64_t expected,double sag,size_t iterations,CoreStructuralSofteningBeamCancel cb,void *ctx,CoreStructuralSofteningBeamResult *out,CoreStructuralDiagnostic *d){
    if(!o||!out||o->busy||expected!=o->accepted.step||expected>=UINT64_C(1000000)||!isfinite(sag)||sag<0||4*sag/o->model.length_m>.05||iterations<1||iterations>32)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Invalid/stale/reentrant controlled-bending step or slope/iteration bound");
    if(o->accepted.separated)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Beam is separated; start a virgin owner to reconnect");
    double trigger=0;CoreStructuralStatus admission=cs_beam_separation_admit(&o->model,&trigger,d);if(admission!=CORE_STRUCTURAL_OK)return admission;bool separating=trigger>0&&sag>=trigger;if(separating)sag=trigger;
    o->busy=true;CoreStructuralStatus status=CORE_STRUCTURAL_OK;CoreStructuralSofteningBeamResult r;CoreStructuralSoftening *private[32]={0};bool converged=false;double axial=o->accepted.axial_strain;
    for(size_t it=0;it<iterations;it++){
        if(cancel(cb,ctx)){status=fail(d,CORE_STRUCTURAL_CANCELLED,"Bending cancelled before global trial");goto done;}
        status=evaluate(o,sag,axial,&r,d);if(status!=CORE_STRUCTURAL_OK)goto done;r.iterations=it+1;
        if(r.residual_n<=1e-7){converged=true;break;}
        double correction=-r.axial_force_n/r.axial_tangent_n;bool advanced=false;
        for(unsigned back=0;back<16;back++){
            if(cancel(cb,ctx)){status=fail(d,CORE_STRUCTURAL_CANCELLED,"Bending cancelled during line search");goto done;}
            double candidate=axial+ldexp(correction,-(int)back);CoreStructuralSofteningBeamResult probe;CoreStructuralDiagnostic ignored={0};
            if(evaluate(o,sag,candidate,&probe,&ignored)==CORE_STRUCTURAL_OK&&probe.residual_n<r.residual_n){axial=candidate;advanced=true;break;}
        }
        if(!advanced){status=fail(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,"Controlled bending axial line search failed");goto done;}
    }
    if(!converged){status=fail(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,"Controlled bending axial convergence exhausted");goto done;}
    for(size_t p=0;p<2*o->model.fibers;p++){
        if(cancel(cb,ctx)){status=fail(d,CORE_STRUCTURAL_CANCELLED,"Bending cancelled before private point commit");goto done;}
        CoreStructuralSofteningSnapshot s;status=core_structural_softening_snapshot(o->points[p],&s,d);if(status!=CORE_STRUCTURAL_OK)goto done;
        status=core_structural_softening_create_bending(&s.material,&private[p],d);if(status!=CORE_STRUCTURAL_OK)goto done;status=core_structural_softening_restore(private[p],&s,d);if(status!=CORE_STRUCTURAL_OK)goto done;
        CoreStructuralSofteningTrial t;status=core_structural_softening_trial(private[p],r.material[p].strain,&t,d);if(status!=CORE_STRUCTURAL_OK)goto done;status=core_structural_softening_commit(private[p],&t,d);if(status!=CORE_STRUCTURAL_OK)goto done;
    }
    if(separating){status=cs_beam_separate(&o->model,private,&r,cb,ctx,d);if(status!=CORE_STRUCTURAL_OK)goto done;}
    if(cancel(cb,ctx)){status=fail(d,CORE_STRUCTURAL_CANCELLED,"Bending cancelled before atomic publication");goto done;}
    for(size_t p=0;p<2*o->model.fibers;p++){CoreStructuralSoftening *old=o->points[p];o->points[p]=private[p];private[p]=old;}o->accepted=r;*out=r;
done:
    for(size_t p=0;p<32;p++)core_structural_softening_destroy(private[p]);o->busy=false;return status;
}
CoreStructuralStatus core_structural_softening_beam_unload(CoreStructuralSofteningBeam *o,uint64_t expected,CoreStructuralSofteningBeamCancel cb,void *ctx,CoreStructuralSofteningBeamResult *out,CoreStructuralDiagnostic *d){
    if(!o||o->busy||!out||expected!=o->accepted.step)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Invalid release owner/step");
    if(o->accepted.separated)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Separated owner is terminal; reset to reconnect");
    /* Exact two-variable elastic unloading solve: N=0 and M=0 with each damage
     * and plastic history frozen. Signs map the fixed oriented fiber law. */
    double A=0,B=0,C=0,P=0,Q=0;
    for(size_t f=0;f<o->model.fibers;f++){const CoreStructuralSofteningState *s=&o->accepted.material[f];double y=o->model.y_m[f],sign=y>0?-1:1,k=o->model.area_m2[f]*(1-s->damage)*o->model.material[f].youngs_modulus_pa;A+=k;B+=k*y;C+=k*y*y;P+=k*sign*s->plastic_strain;Q+=k*y*sign*s->plastic_strain;}
    double determinant=A*C-B*B;if(!isfinite(determinant)||determinant<=0)return fail(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,"Unloading stiffness singular");
    double curvature=(B*P-A*Q)/determinant,sag=curvature*o->model.length_m*o->model.length_m/8;
    if(sag<0||sag>o->accepted.sag_m+1e-12)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Zero-moment release outside bounded unloading leg");
    double axial=(C*P-B*Q)/determinant;
    for(size_t p=0;p<2*o->model.fibers;p++){size_t f=p%o->model.fibers;double y=o->model.y_m[f],strain=(y>0?-1:1)*(axial-y*curvature);if(strain>o->accepted.material[p].maximum_strain+1e-14)return fail(d,CORE_STRUCTURAL_INVALID_ARGUMENT,"Release would advance damage instead of remaining on unloading branch");}
    return core_structural_softening_beam_step(o,expected,sag,32,cb,ctx,out,d);
}
