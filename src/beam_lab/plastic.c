#include "plastic.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
void ss_lab_plastic_destroy(SSLabPlastic *s){core_structural_fiber_beam_destroy(s->owner);memset(s,0,sizeof(*s));}
bool ss_lab_plastic_step(SSLabPlastic *s,SSLabParameters p,size_t iterations,SSLabSolution *out){
 if(!s||!out)return false;
 if(!p.plastic||(p.support!=0&&p.support!=2)||p.position!=.5||!isfinite(p.temperature_c)||p.temperature_c< -100||p.temperature_c>200||!isfinite(p.gradient_k)||fabs(p.gradient_k)>(p.support==2?160:40)||!p.epoch||!isfinite(p.load_n)||p.load_n<0||p.load_n>SS_LAB_PLASTIC_MAX_LOAD){snprintf(out->error,sizeof(out->error),"Outside qualified plastic force / temperature / gradient / support bounds");return false;}
 if(s->owner&&s->epoch==p.epoch&&s->model.fixed[6]!=(p.support==2)){snprintf(out->error,sizeof(out->error),"Support changes require a virgin reset");return false;}
 if(s->owner&&s->epoch==p.epoch&&memcmp(&s->profile,&p.material_profile,sizeof(s->profile))){snprintf(out->error,sizeof(out->error),"Material changes require a virgin reset");return false;}
 CoreStructuralDiagnostic diagnostic={0};
 if(!s->owner||s->epoch!=p.epoch){
  /* Build the replacement owner privately; the old owner survives admission failure. */
  CoreStructuralFiberBeamModel model;CoreStructuralFiberThermalLaw law;ss_material_beam_model(&p.material_profile,p.support,&model,&law);
  CoreStructuralFiberBeam *owner=NULL;if(core_structural_fiber_beam_create_thermal(&model,&law,&owner,&diagnostic)!=CORE_STRUCTURAL_OK){snprintf(out->error,sizeof(out->error),"%.180s",diagnostic.message);return false;}
  ss_lab_plastic_destroy(s);s->owner=owner;s->model=model;s->law=law;s->epoch=p.epoch;s->profile=p.material_profile;
 }
 CoreStructuralFiberBeamTarget target={0};target.load[4]=-p.load_n;CoreStructuralFiberTemperature temperatures={0};for(unsigned i=0;i<32;i++)temperatures.kelvin[i]=273.15+p.temperature_c+p.gradient_k*s->model.fiber_y_m[i%16]/.1;
 CoreStructuralFiberBeamResult candidate={0};CoreStructuralStatus status=core_structural_fiber_beam_step_thermal(s->owner,s->accepted.step,&target,&temperatures,iterations,NULL,NULL,&candidate,&diagnostic);
 if(status!=CORE_STRUCTURAL_OK){snprintf(out->error,sizeof(out->error),"%.180s",diagnostic.message);return false;}
 s->accepted=candidate;s->peak_load=fmax(s->peak_load,p.load_n);
 *out=(SSLabSolution){.parameters=p,.model=s->model,.law=s->law,.result=candidate,.ok=true,.peak_load=s->peak_load};return true;
}
