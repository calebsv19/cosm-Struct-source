#include "core_structural_softening_beam_internal.h"
#include "core_structural_internal.h"
#include <math.h>
#include <string.h>
/* A prescribed, dissipative section-cut model. Symmetry makes N=0 exact and
 * admits the first-fiber damage crossing without path-dependent root searches.
 * This is a phenomenological whole-section criterion, not crack propagation. */
CoreStructuralStatus cs_beam_separation_admit(const CoreStructuralSofteningBeamModel *m,double *sag,CoreStructuralDiagnostic *d){
 *sag=0;double critical=m->separation_damage;if(critical==0)return CORE_STRUCTURAL_OK;
 if(!isfinite(critical)||critical<.5||critical>.95||m->fibers%2)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Separation needs symmetric paired fibers and critical damage in[0.5,0.95]");
 double first=INFINITY;
 for(size_t f=0;f<m->fibers;f++){
  size_t j=m->fibers-1-f;const CoreStructuralSofteningMaterial *p=&m->material[f];
  if(m->y_m[f]!=-m->y_m[j]||m->area_m2[f]!=m->area_m2[j]||memcmp(p,&m->material[j],sizeof(*p)))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Section-cut law requires exactly mirrored geometry and materials");
  double E=p->youngs_modulus_pa,q=p->initiation_plastic_strain,S=p->yield_stress_pa+p->hardening_modulus_pa*q;
  double e0=q+S/E,ef=q+2*p->fracture_energy_j_m2/(m->length_m*S),k=(1-critical)*E*(ef-e0);
  double e=(S*ef+k*q)/(S+k),candidate=e*m->length_m*m->length_m/(8*fabs(m->y_m[f]));
  if(!isfinite(candidate)||candidate<=0)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Unresolved section-cut threshold");first=fmin(first,candidate);
 }
 *sag=first;return CORE_STRUCTURAL_OK;
}
CoreStructuralStatus cs_beam_separate(const CoreStructuralSofteningBeamModel *model,CoreStructuralSoftening **points,CoreStructuralSofteningBeamResult *r,CoreStructuralSofteningBeamCancel cb,void *ctx,CoreStructuralDiagnostic *d){
 /* Private temporary owner: release applied end moments at the event while
  * keeping plastic/damage history. Failure/cancel never touches the live owner.
  * The two halves retain this self-equilibrated residual curvature; fixture
  * translations used to show the open cut are presentation only. */
 CoreStructuralSofteningBeam temporary={0};temporary.model=*model;temporary.model.separation_damage=0;temporary.accepted=*r;
 for(size_t p=0;p<2*model->fibers;p++)temporary.points[p]=points[p];
 CoreStructuralSofteningBeamResult released;CoreStructuralStatus status=core_structural_softening_beam_unload(&temporary,r->step,cb,ctx,&released,d);
 for(size_t p=0;p<2*model->fibers;p++)points[p]=temporary.points[p];
 if(status!=CORE_STRUCTURAL_OK)return status;
 double loss=r->elastic_energy_j-released.elastic_energy_j;
 if(!isfinite(loss)||loss<0||fabs(released.moment_nm)>1e-6||fabs(released.axial_force_n)>1e-7)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Section-cut release equilibrium/energy refused");
 for(size_t p=0;p<2*model->fibers;p++)if(released.material[p].damage!=r->material[p].damage||released.material[p].plastic_strain!=r->material[p].plastic_strain)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Section-cut release would change damage/plastic history");
 released.step=r->step;released.separated=true;released.separation_sag_m=r->sag_m;released.separation_moment_nm=r->moment_nm;released.separation_dissipation_j=loss;
 /* work is total input through the break; released stored energy is explicitly
  * assigned to an unresolved dissipative cut event, never to kinetic energy. */
 released.work_j=r->work_j;released.moment_nm=0;released.axial_force_n=0;memset(released.reaction,0,sizeof(released.reaction));*r=released;return CORE_STRUCTURAL_OK;
}
