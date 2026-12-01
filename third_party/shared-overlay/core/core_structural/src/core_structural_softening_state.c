#include "core_structural_softening_internal.h"
#include <float.h>
#include <math.h>
#include <string.h>
_Static_assert(sizeof(double)==8&&DBL_MANT_DIG==53&&DBL_MAX_EXP==1024,"Softening codec requires binary64");
#define F(x) offsetof(CoreStructuralSofteningState,x)
static const size_t fields[]={F(strain),F(maximum_strain),F(plastic_strain),F(damage),F(stress_pa),F(elastic_energy_j_m3),F(hardening_energy_j_m3),F(plastic_dissipation_j_m3),F(damage_dissipation_j_m3),F(work_j_m3)};
static double get(const CoreStructuralSofteningState *s,size_t i){double v;memcpy(&v,(const unsigned char *)s+fields[i],8);return v;}
static CoreStructuralStatus invalid(CoreStructuralDiagnostic *d,const char *text){return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,text);}
CoreStructuralStatus cs_softening_state(const CoreStructuralSofteningMaterial *m,double strain,double maximum,uint64_t step,uint32_t law,CoreStructuralSofteningState *out,CoreStructuralDiagnostic *d){
    double E=m->youngs_modulus_pa,Y=m->yield_stress_pa,H=m->hardening_modulus_pa,q0=m->initiation_plastic_strain,G=m->fracture_energy_j_m2,h=m->band_length_m;
    if(!isfinite(E)||E<=0||!isfinite(Y)||Y<=0||!isfinite(H)||H<0||!isfinite(E+H)||!isfinite(q0)||q0<=0||q0>.005||!isfinite(G)||G<=0||!isfinite(h)||h<=0)return invalid(d,"Invalid E/Y/H, initiation, energy or band length");
    double s0=Y+H*q0,e0=q0+s0/E,ef=q0+2*(G/s0)/h;
    if(!isfinite(H/E)||!isfinite(Y/E)||!isfinite(G/h)||!isfinite(s0)||!isfinite(e0)||!isfinite(ef)||e0<=q0||ef-e0<=1e-8*fmax(e0,ef)||ef>.01)return invalid(d,"Softening requires resolved positive branch width, no local snap-back and terminal strain <=0.01");
    if(!isfinite(strain)||!isfinite(maximum)||(law==1&&strain<0)||fabs(strain)>.01||maximum<0||maximum<strain||maximum>ef||step>UINT64_C(1000000)||(!step&&(strain!=0||maximum!=0)))return invalid(d,"Invalid strain/history or terminal-strain overshoot");
    CoreStructuralSofteningState s={.step=step,.strain=strain,.maximum_strain=maximum};
    s.plastic_strain=fmin(q0,fmax(0,(maximum-Y/E)/(1+H/E)));
    if(maximum>=e0)s.plastic_strain=q0;
    if(law==1&&strain<s.plastic_strain)return invalid(d,"Tension-only softening refuses compression/closure below retained plastic strain");
    if(law==2&&E*(strain-s.plastic_strain)<-(Y+H*s.plastic_strain)-1e-6)return invalid(d,"Oriented unloading reached reverse yield; no reverse plastic law");
    double r=maximum>e0?(maximum-e0)/(ef-e0):0;
    if(r>0)s.damage=fmin(1,fmax(0,1-(s0/E)*((ef-maximum)/(ef-e0))/(maximum-q0)));
    s.stress_pa=(1-s.damage)*E*(strain-s.plastic_strain);
    s.elastic_energy_j_m3=.5*s.stress_pa*(strain-s.plastic_strain);
    s.hardening_energy_j_m3=.5*(H*s.plastic_strain)*s.plastic_strain;
    s.plastic_dissipation_j_m3=Y*s.plastic_strain;
    s.damage_dissipation_j_m3=(G/h)*r;
    s.work_j_m3=s.elastic_energy_j_m3+s.hardening_energy_j_m3+s.plastic_dissipation_j_m3+s.damage_dissipation_j_m3;
    for(size_t i=0;i<10;i++)if(!isfinite(get(&s,i)))return invalid(d,"Softening state overflow");
    *out=s;return CORE_STRUCTURAL_OK;
}
bool cs_softening_same(const CoreStructuralSofteningState *a,const CoreStructuralSofteningState *b){
    if(a->step!=b->step)return false;
    for(size_t i=0;i<10;i++)if(get(a,i)!=get(b,i))return false;
    return true;
}
CoreStructuralStatus cs_softening_validate(const CoreStructuralSofteningSnapshot *s,CoreStructuralDiagnostic *d){
    if(!s||s->schema!=1||(s->law!=1&&s->law!=2))return invalid(d,"Unknown softening schema/law");
    CoreStructuralSofteningState expected;CoreStructuralStatus status=cs_softening_state(&s->material,s->state.strain,s->state.maximum_strain,s->state.step,s->law,&expected,d);if(status!=CORE_STRUCTURAL_OK)return status;
    if(!cs_softening_same(&s->state,&expected))return invalid(d,"Softening snapshot violates history/energy consistency");
    return CORE_STRUCTURAL_OK;
}
static void put(unsigned char *b,uint64_t v,size_t n){for(size_t i=0;i<n;i++)b[i]=(unsigned char)(v>>(8*i));}
static uint64_t take(const unsigned char *b,size_t n){uint64_t v=0;for(size_t i=0;i<n;i++)v|=(uint64_t)b[i]<<(8*i);return v;}
CoreStructuralStatus core_structural_softening_encode(const CoreStructuralSofteningSnapshot *s,unsigned char *out,size_t n,CoreStructuralDiagnostic *d){
    if(!out||n!=CORE_STRUCTURAL_SOFTENING_CHECKPOINT_BYTES)return invalid(d,"Softening checkpoint needs exactly152 bytes");
    CoreStructuralStatus status=cs_softening_validate(s,d);if(status!=CORE_STRUCTURAL_OK)return status;
    unsigned char bytes[152]={0};memcpy(bytes,"CSSOF001",8);put(bytes+8,s->schema,4);put(bytes+12,s->law,4);put(bytes+16,s->state.step,8);
    double values[16]={s->material.youngs_modulus_pa,s->material.yield_stress_pa,s->material.hardening_modulus_pa,s->material.initiation_plastic_strain,s->material.fracture_energy_j_m2,s->material.band_length_m};
    for(size_t i=0;i<10;i++)values[6+i]=get(&s->state,i);
    for(size_t i=0;i<16;i++){uint64_t bits;memcpy(&bits,&values[i],8);put(bytes+24+8*i,bits,8);}
    memcpy(out,bytes,sizeof(bytes));return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus core_structural_softening_decode(const unsigned char *bytes,size_t n,CoreStructuralSofteningSnapshot *out,CoreStructuralDiagnostic *d){
    if(!bytes||!out||n!=152||memcmp(bytes,"CSSOF001",8))return invalid(d,"Invalid softening checkpoint framing");
    CoreStructuralSofteningSnapshot s={0};s.schema=(uint32_t)take(bytes+8,4);s.law=(uint32_t)take(bytes+12,4);s.state.step=take(bytes+16,8);
    double v[16];for(size_t i=0;i<16;i++){uint64_t bits=take(bytes+24+8*i,8);memcpy(&v[i],&bits,8);}
    s.material=(CoreStructuralSofteningMaterial){v[0],v[1],v[2],v[3],v[4],v[5]};for(size_t i=0;i<10;i++)memcpy((unsigned char *)&s.state+fields[i],&v[6+i],8);
    CoreStructuralStatus status=cs_softening_validate(&s,d);if(status!=CORE_STRUCTURAL_OK)return status;
    *out=s;return CORE_STRUCTURAL_OK;
}
