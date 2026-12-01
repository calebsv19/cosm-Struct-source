#include "core_structural_softening_internal.h"
#include "core_base.h"
#include <math.h>
struct CoreStructuralSoftening {
    CoreStructuralSofteningSnapshot accepted;
    uint64_t generation;
};
static CoreStructuralStatus invalid(CoreStructuralDiagnostic *d,const char *message) {
    return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,message);
}
static CoreStructuralStatus static_create(const CoreStructuralSofteningMaterial *m,CoreStructuralSoftening **out,CoreStructuralDiagnostic *d,uint32_t law) {
    if(!m||!out||*out)return invalid(d,"Missing material or nonempty destination");
    CoreStructuralSofteningSnapshot s={.schema=1,.law=law,.material=*m};
    CoreStructuralStatus status=cs_softening_validate(&s,d);if(status!=CORE_STRUCTURAL_OK)return status;
    CoreStructuralSoftening *o=core_calloc(1,sizeof(*o));if(!o)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Softening owner allocation failed");
    o->accepted=s;*out=o;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_softening_create(const CoreStructuralSofteningMaterial *m,CoreStructuralSoftening **o,CoreStructuralDiagnostic *d){return static_create(m,o,d,1);}
CoreStructuralStatus core_structural_softening_create_bending(const CoreStructuralSofteningMaterial *m,CoreStructuralSoftening **o,CoreStructuralDiagnostic *d){return static_create(m,o,d,2);}
void core_structural_softening_destroy(CoreStructuralSoftening *o){core_free(o);}
CoreStructuralStatus core_structural_softening_snapshot(const CoreStructuralSoftening *o,CoreStructuralSofteningSnapshot *out,CoreStructuralDiagnostic *d){
    if(!o||!out)return invalid(d,"Missing snapshot owner/output");
    *out=o->accepted;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_softening_trial(const CoreStructuralSoftening *o,double strain,CoreStructuralSofteningTrial *out,CoreStructuralDiagnostic *d){
    if(!o||!out)return invalid(d,"Missing trial owner/output");
    if(o->generation==UINT64_MAX||o->accepted.state.step>=UINT64_C(1000000))return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Softening history exhausted");
    const CoreStructuralSofteningMaterial *m=&o->accepted.material;
    const CoreStructuralSofteningState *old=&o->accepted.state;
    CoreStructuralSofteningTrial t={.owner=o,.generation=o->generation};
    CoreStructuralStatus status=cs_softening_state(m,strain,fmax(old->maximum_strain,strain),old->step+1,o->accepted.law,&t.state,d);
    if(status!=CORE_STRUCTURAL_OK)return status;
    double E=m->youngs_modulus_pa,H=m->hardening_modulus_pa,q0=m->initiation_plastic_strain;
    double s0=m->yield_stress_pa+H*q0,e0=q0+s0/E,ef=q0+2*(m->fracture_energy_j_m2/s0)/m->band_length_m;
    t.tangent_pa=(1-t.state.damage)*E;
    if(strain>old->maximum_strain){
        if(strain>e0)t.tangent_pa=-s0/(ef-e0);
        else if(E*strain>m->yield_stress_pa)t.tangent_pa=E*(H/(E+H));
    }
    if(!isfinite(t.tangent_pa))return invalid(d,"Softening tangent overflow");
    *out=t;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_softening_commit(CoreStructuralSoftening *o,const CoreStructuralSofteningTrial *t,CoreStructuralDiagnostic *d){
    if(!o||!t||t->owner!=o||t->generation!=o->generation)return invalid(d,"Foreign or stale softening trial");
    CoreStructuralSofteningTrial expected;CoreStructuralStatus status=core_structural_softening_trial(o,t->state.strain,&expected,d);if(status!=CORE_STRUCTURAL_OK)return status;
    if(!cs_softening_same(&t->state,&expected.state)||t->tangent_pa!=expected.tangent_pa)return invalid(d,"Modified softening trial");
    o->accepted.state=expected.state;o->generation++;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_softening_restore(CoreStructuralSoftening *o,const CoreStructuralSofteningSnapshot *s,CoreStructuralDiagnostic *d){
    if(!o||!s||o->generation==UINT64_MAX)return invalid(d,"Missing/exhausted restore owner");
    CoreStructuralStatus status=cs_softening_validate(s,d);if(status!=CORE_STRUCTURAL_OK)return status;
    const CoreStructuralSofteningMaterial *a=&o->accepted.material,*b=&s->material;
    if(o->accepted.law!=s->law||a->youngs_modulus_pa!=b->youngs_modulus_pa||a->yield_stress_pa!=b->yield_stress_pa||a->hardening_modulus_pa!=b->hardening_modulus_pa||a->initiation_plastic_strain!=b->initiation_plastic_strain||a->fracture_energy_j_m2!=b->fracture_energy_j_m2||a->band_length_m!=b->band_length_m)return invalid(d,"Snapshot material differs from owner");
    o->accepted=*s;o->generation++;return CORE_STRUCTURAL_OK;
}
