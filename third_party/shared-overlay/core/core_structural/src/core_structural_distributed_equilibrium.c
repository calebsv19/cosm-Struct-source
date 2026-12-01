#include "core_structural_loaded_frame_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
/* Energy-globalized static search: diagonal shifts affect only search directions,
 * never accepted force/energy/tangent. Original residual and unshifted PSD gate
 * decide equilibrium. Slack loaded directions can move into tension. */
CoreStructuralStatus sl_distributed_equilibrate(SlWork *w,CoreStructuralLoadedEquilibrium *out,CoreStructuralDiagnostic *d){
 const CoreStructuralDynamicView *v=w->view;size_t n=v->free_coordinates,f=v->coordinates;
 double *scratch=core_calloc(n*n+n+1,sizeof(double));if(!scratch)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Distributed equilibrium scratch");
 double *scale=scratch+n*n;double radius=1e300;
 for(size_t e=0;e<w->model->member_count;e++){
  const CoreStructuralMember *m=&w->model->members[e];const CoreStructuralNode *a=&w->model->nodes[cs_find(w->model->nodes,w->model->node_count,sizeof(*a),m->node_a)],*b=&w->model->nodes[cs_find(w->model->nodes,w->model->node_count,sizeof(*b),m->node_b)];radius=fmin(radius,.002*hypot(a->x_m-b->x_m,a->y_m-b->y_m));
 }
 CoreStructuralStatus status=CORE_STRUCTURAL_OK;double rn=0,rm=0;
 for(size_t load=1;load<=8;load++){
  double fraction=(double)load/8;bool accepted=false;
  for(size_t it=0;it<600;it++){
   status=sl_evaluate(w,w->u,d);if(status!=CORE_STRUCTURAL_OK)goto done;sl_pullback(w);out->iterations++;
   memset(w->residual,0,n*sizeof(double));for(size_t i=0;i<f;i++)for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)w->residual[v->map_columns[p]]+=v->map_values[p]*(fraction*w->force[i]-w->g[i]);
   rn=rm=0;for(size_t i=0;i<n;i++){double x=fabs(w->residual[i]);if(v->order[v->free_full_indices[i]].component==2)rm=fmax(rm,x);else rn=fmax(rn,x);}
   if(fmax(rn,rm)<=1e-7){CoreStructuralBraceStability stability;status=sl_tangent_psd(w->reduced,n,&stability,d);if(status!=CORE_STRUCTURAL_OK)goto done;accepted=true;break;}
   double maximum=0;for(size_t i=0;i<n;i++)maximum=fmax(maximum,fabs(w->reduced[i*n+i]));for(size_t i=0;i<n;i++)scale[i]=fmax(fabs(w->reduced[i*n+i]),fmax(1.,maximum*1e-6));
   bool found=false;double shift=0,old=w->energy;for(size_t i=0;i<f;i++)old-=fraction*w->force[i]*w->u[i];
   for(size_t metric=0;metric<20&&!found;metric++,shift=shift?shift*10:1e-8){
    memcpy(scratch,w->reduced,n*n*sizeof(double));for(size_t i=0;i<n;i++)scratch[i*n+i]+=shift*scale[i];
    CoreStructuralDiagnostic td={0};status=sd_solve(scratch,w->residual,n,w->step,&td);if(status!=CORE_STRUCTURAL_OK)continue;
    double extent=0,descent=0;for(size_t i=0;i<n;i++){extent=fmax(extent,fabs(w->step[i]));descent+=w->step[i]*w->residual[i];}if(!(descent>0))continue;
    double alpha=extent>radius?radius/extent:1;
    for(size_t line=0;line<30;line++,alpha*=.5){
     for(size_t i=0;i<f;i++){w->trial[i]=w->u[i];for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)w->trial[i]+=alpha*v->map_values[p]*w->step[v->map_columns[p]];}
     status=sl_evaluate(w,w->trial,&td);if(status!=CORE_STRUCTURAL_OK)continue;
     double potential=w->energy;for(size_t i=0;i<f;i++)potential-=fraction*w->force[i]*w->trial[i];
     /* Near equilibrium, total potential differences lose the Newton
      * correction in roundoff. Require improvement of the original residual
      * instead of accepting an energy-equal, vanishing line-search step. */
     double next_norm=0;
     if(fmax(rn,rm)<1e-4)for(size_t j=0;j<n;j++){double r=0;for(size_t i=0;i<f;i++)for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)if(v->map_columns[p]==j)r+=v->map_values[p]*(fraction*w->force[i]-w->g[i]);next_norm=fmax(next_norm,fabs(r));}
     bool near=fmax(rn,rm)<1e-4;
     bool improves=near?((next_norm<fmax(rn,rm)*(1-1e-4*alpha)||next_norm<=1e-7)&&potential<=old+1e-12*fmax(1.,fabs(old))):potential<=old-1e-4*alpha*descent+1e-14;
     if(improves){memcpy(w->u,w->trial,f*sizeof(double));found=true;break;}
    }
   }
   if(!found){status=cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Distributed static energy search failed; no equilibrium admitted");goto done;}
  }
  if(!accepted){char message[192];snprintf(message,sizeof(message),"Distributed static iteration limit: load %zu, residual %.12g N / %.12g Nm; no equilibrium admitted",load,rn,rm);status=cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,message);goto done;}out->load_steps=load;
 }
 out->coordinates=f;out->energy_j=w->energy;out->residual_n=rn;out->residual_nm=rm;memcpy(out->displacement,w->u,f*sizeof(double));memcpy(out->internal,w->g,f*sizeof(double));for(size_t i=0;i<f;i++)out->reaction[i]=w->g[i]-w->force[i];
 status=CORE_STRUCTURAL_OK;if(d)memset(d,0,sizeof(*d));
done:core_free(scratch);return status;
}
