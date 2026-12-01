#include "core_structural_nonlinear_frame_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
void core_structural_nonlinear_frame_destroy(CoreStructuralNonlinearFrame *o){if(o){core_structural_loaded_frame_destroy(o->loaded);core_free(o->storage);core_free(o);}}
const CoreStructuralNonlinearState *core_structural_nonlinear_frame_state(const CoreStructuralNonlinearFrame *o){return o?&o->accepted:NULL;}
const CoreStructuralLoadedEquilibrium *core_structural_nonlinear_frame_equilibrium(const CoreStructuralNonlinearFrame *o){return o?&o->loaded->equilibrium:NULL;}
const CoreStructuralDynamicView *core_structural_nonlinear_frame_operators(const CoreStructuralNonlinearFrame *o){return o?o->work.view:NULL;}
void sn_expand(const CoreStructuralDynamicView *v,const double *q,double *u){
 for(size_t i=0;i<v->coordinates;i++){u[i]=0;for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)u[i]+=v->map_values[p]*q[v->map_columns[p]];}
}
CoreStructuralStatus sn_evaluate(CoreStructuralNonlinearFrame *o,const double *q,CoreStructuralDiagnostic *d){
 SlWork *w=&o->work;sn_expand(w->view,q,w->u);
 for(size_t i=0;i<w->view->coordinates;i++)w->u[i]+=o->loaded->equilibrium.displacement[i];
 CoreStructuralStatus status=sl_evaluate(w,w->u,d);if(status==CORE_STRUCTURAL_OK)sl_pullback(w);return status;
}
CoreStructuralStatus core_structural_nonlinear_frame_create(const CoreStructuralModel *m,const CoreStructuralFrameInertia *mass,const CoreStructuralTransientSettings *settings,const double *excitation,size_t count,CoreStructuralNonlinearFrame **out,CoreStructuralDiagnostic *d){
 return core_structural_nonlinear_frame_create_braces(m,mass,settings,excitation,count,NULL,0,out,d);
}
static CoreStructuralStatus create(const CoreStructuralModel *m,const CoreStructuralFrameInertia *mass,const CoreStructuralTransientSettings *settings,const double *excitation,size_t count,const CoreStructuralBraceLaw *laws,size_t law_count,bool distributed,CoreStructuralNonlinearFrame **out,CoreStructuralDiagnostic *d){
 if(!out)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing nonlinear owner");
 CoreStructuralNonlinearFrame *o=core_calloc(1,sizeof(*o));if(!o)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Nonlinear owner allocation failed");
 CoreStructuralStatus status=sl_create_braces(m,mass,settings,excitation,count,laws,law_count,distributed,&o->loaded,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 const CoreStructuralDynamicView *v=core_structural_loaded_frame_operators(o->loaded);size_t f=v->coordinates,n=v->free_coordinates;
 size_t persistent=(3*n*n+2*f*f+f)*sizeof(double)+sizeof(*o->loaded->motion)+sizeof(*m)+sizeof(*o->loaded);
 size_t extra=(f*f+5*f+3*n*n+2*n)*sizeof(double)+sizeof(*o);
 /* Include the largest extra PSD/static search workspace in the peak budget. */
 if(v->scratch_estimate_bytes+persistent+extra+(n*n+n+1)*sizeof(double)>128u*1024u*1024u){status=cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Combined nonlinear-frame storage exceeds128MiB");goto done;}
 o->storage=core_calloc(f*f+5*f+3*n*n+2*n,sizeof(double));if(!o->storage){status=cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Nonlinear scratch allocation failed");goto done;}
 SlWork *w=&o->work;w->model=o->loaded->motion->model;w->view=v;w->brace=o->loaded->brace;w->slack=o->loaded->slack;
 w->k=o->storage;w->g=w->k+f*f;w->u=w->g+f;w->force=w->u+f;w->trial=w->force+f;w->reduced=w->trial+f;w->residual=w->reduced+n*n;w->step=w->residual+n;o->effective=w->step+n;o->factor=o->effective+n*n;
 for(size_t a=0;a<m->node_count;a++)for(size_t i=0;i<f;i++)if(v->order[i].component==0&&!strcmp(v->order[i].id,m->nodes[a].id)){w->node[a]=i/3;break;}
 for(size_t i=0;i<f;i++)o->held[i]=o->loaded->equilibrium.internal[i]-o->loaded->equilibrium.reaction[i];
 o->accepted.coordinates=n;o->accepted.strain_energy_j=o->loaded->equilibrium.energy_j;
 status=sn_evaluate(o,o->accepted.u,d);
 if(status==CORE_STRUCTURAL_OK){core_structural_nonlinear_frame_destroy(*out);*out=o;o=NULL;if(d)memset(d,0,sizeof(*d));}
done:core_structural_nonlinear_frame_destroy(o);return status;
}

CoreStructuralStatus core_structural_nonlinear_frame_create_braces(const CoreStructuralModel *m,const CoreStructuralFrameInertia *mass,const CoreStructuralTransientSettings *settings,const double *excitation,size_t count,const CoreStructuralBraceLaw *laws,size_t law_count,CoreStructuralNonlinearFrame **out,CoreStructuralDiagnostic *d){return create(m,mass,settings,excitation,count,laws,law_count,false,out,d);}
CoreStructuralStatus core_structural_nonlinear_frame_create_distributed_braces(const CoreStructuralModel *m,const CoreStructuralFrameInertia *mass,const CoreStructuralTransientSettings *settings,const double *excitation,size_t count,const CoreStructuralBraceLaw *laws,size_t law_count,CoreStructuralNonlinearFrame **out,CoreStructuralDiagnostic *d){return create(m,mass,settings,excitation,count,laws,law_count,true,out,d);}
CoreStructuralStatus core_structural_nonlinear_frame_brace_stability(CoreStructuralNonlinearFrame *o,CoreStructuralBraceStability *out,CoreStructuralDiagnostic *d){
 if(!o||!out)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing brace stability owner/output");
 CoreStructuralStatus s=sn_evaluate(o,o->accepted.u,d);if(s!=CORE_STRUCTURAL_OK)return s;
#ifdef CORE_STRUCTURAL_SKYLINE
 size_t n=o->work.view->free_coordinates;
 if(sd_factor(o->work.reduced,n,o->factor,d)==CORE_STRUCTURAL_OK){*out=(CoreStructuralBraceStability){.rank=n};if(d)memset(d,0,sizeof(*d));return CORE_STRUCTURAL_OK;}
#endif
 return sl_tangent_psd(o->work.reduced,o->work.view->free_coordinates,out,d);
}
