#include "core_structural_loaded_frame_internal.h"
#include <math.h>
#include <string.h>
static double residual(SlWork *w,double factor,double *rn,double *rm){
 const CoreStructuralDynamicView *v=w->view;size_t n=v->free_coordinates;memset(w->residual,0,n*sizeof(double));
 for(size_t i=0;i<v->coordinates;i++)for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)w->residual[v->map_columns[p]]+=v->map_values[p]*(w->g[i]-factor*w->force[i]);
 *rn=*rm=0;double norm=0;
 for(size_t i=0;i<n;i++){double r=fabs(w->residual[i]);if(v->order[v->free_full_indices[i]].component==2)*rm=fmax(*rm,r);else *rn=fmax(*rn,r);norm=fmax(norm,r);}
 return norm;
}
CoreStructuralStatus sl_equilibrate(SlWork *w,CoreStructuralLoadedEquilibrium *out,CoreStructuralDiagnostic *d){
 const CoreStructuralDynamicView *v=w->view;size_t n=v->free_coordinates,f=v->coordinates;double rn=0,rm=0;
 for(size_t load_step=1;load_step<=8;load_step++){
  double factor=(double)load_step/8;bool accepted=false;
  for(size_t iteration=0;iteration<60;iteration++){
   CoreStructuralStatus status=sl_evaluate(w,w->u,d);if(status!=CORE_STRUCTURAL_OK)return status;sl_pullback(w);
   double norm=residual(w,factor,&rn,&rm);out->iterations++;
   /* Absolute force/moment gates are separate from potentially large held energy. */
   if(norm<=1e-7){status=sd_solve(w->reduced,w->residual,n,w->step,d);if(status!=CORE_STRUCTURAL_OK)return status;accepted=true;break;}
   for(size_t i=0;i<n;i++)w->residual[i]=-w->residual[i];
   status=sd_solve(w->reduced,w->residual,n,w->step,d);if(status!=CORE_STRUCTURAL_OK)return status;
   double old_energy=w->energy,old_work=0,descent=0;
   for(size_t i=0;i<f;i++)old_work+=factor*w->force[i]*w->u[i];
   for(size_t i=0;i<n;i++)descent-=w->residual[i]*w->step[i];
   bool found=false;double scale=1;
   for(size_t line=0;line<24;line++,scale*=.5){
    for(size_t i=0;i<f;i++){w->trial[i]=w->u[i];for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)w->trial[i]+=scale*v->map_values[p]*w->step[v->map_columns[p]];}
    status=sl_evaluate(w,w->trial,d);if(status!=CORE_STRUCTURAL_OK)continue;
    double work=0;for(size_t i=0;i<f;i++)work+=factor*w->force[i]*w->trial[i];
    if(w->energy-work<=old_energy-old_work+1e-4*scale*descent+1e-14){memcpy(w->u,w->trial,f*sizeof(double));found=true;break;}
   }
   if(!found)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Loaded equilibrium line search failed");
  }
  if(!accepted)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Loaded equilibrium Newton limit reached");
  out->load_steps=load_step;
 }
 out->coordinates=f;out->energy_j=w->energy;out->residual_n=rn;out->residual_nm=rm;
 memcpy(out->displacement,w->u,f*sizeof(double));memcpy(out->internal,w->g,f*sizeof(double));
 for(size_t i=0;i<f;i++)out->reaction[i]=w->g[i]-w->force[i];
 return CORE_STRUCTURAL_OK;
}
