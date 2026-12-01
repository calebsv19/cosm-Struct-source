#include "core_structural_loaded_frame_internal.h"
#include "core_base.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
typedef struct SlLimit {double translation;} SlLimit;
static CoreStructuralStatus perturbation(const CoreStructuralTransient *o,const CoreStructuralTransientState *state,CoreStructuralDiagnostic *d){
 const CoreStructuralDynamicView *v=core_structural_transient_operators(o);const SlLimit *limit=o->validation_context;
 for(size_t i=0;i<v->coordinates;i++){double value=0;for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)value+=v->map_values[p]*state->physical.u[v->map_columns[p]];
  if(fabs(value)>(v->order[i].component==2?.01:limit->translation))return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,v->order[i].id,"Loaded tangent perturbation bound reached; nonlinear trajectory required");}
 return CORE_STRUCTURAL_OK;
}
void core_structural_loaded_frame_destroy(CoreStructuralLoadedFrame *o){if(o){core_structural_transient_destroy(o->motion);core_free(o);}}
const CoreStructuralLoadedEquilibrium *core_structural_loaded_frame_equilibrium(const CoreStructuralLoadedFrame *o){return o?&o->equilibrium:NULL;}
const CoreStructuralDynamicView *core_structural_loaded_frame_operators(const CoreStructuralLoadedFrame *o){return o?core_structural_transient_operators(o->motion):NULL;}
const CoreStructuralTransientState *core_structural_loaded_frame_state(const CoreStructuralLoadedFrame *o){return o?core_structural_transient_state(o->motion):NULL;}
CoreStructuralStatus core_structural_loaded_frame_modes(const CoreStructuralLoadedFrame *o,size_t count,CoreStructuralModalResult *out,CoreStructuralDiagnostic *d){return o?core_structural_dynamic_modes(o->motion->system,count,out,d):cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing loaded owner");}
CoreStructuralStatus core_structural_loaded_frame_step(CoreStructuralLoadedFrame *o,uint64_t tick,double factor,CoreStructuralDiagnostic *d){return o?core_structural_transient_step(o->motion,tick,factor,d):cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing loaded owner");}
CoreStructuralStatus core_structural_loaded_frame_forces(const CoreStructuralLoadedFrame *o,CoreStructuralTransientForces *out,CoreStructuralDiagnostic *d){return o?core_structural_transient_forces(o->motion,out,d):cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing loaded owner");}
CoreStructuralStatus core_structural_loaded_frame_create(const CoreStructuralModel *m,const CoreStructuralFrameInertia *mass,const CoreStructuralTransientSettings *settings,const double *excitation,size_t count,CoreStructuralLoadedFrame **out,CoreStructuralDiagnostic *d){
 return core_structural_loaded_frame_create_braces(m,mass,settings,excitation,count,NULL,0,out,d);
}
CoreStructuralStatus core_structural_loaded_frame_create_braces(const CoreStructuralModel *m,const CoreStructuralFrameInertia *mass,const CoreStructuralTransientSettings *settings,const double *excitation,size_t count,const CoreStructuralBraceLaw *laws,size_t law_count,CoreStructuralLoadedFrame **out,CoreStructuralDiagnostic *d){
 return sl_create_braces(m,mass,settings,excitation,count,laws,law_count,false,out,d);
}
CoreStructuralStatus sl_create_braces(const CoreStructuralModel *m,const CoreStructuralFrameInertia *mass,const CoreStructuralTransientSettings *settings,const double *excitation,size_t count,const CoreStructuralBraceLaw *laws,size_t law_count,bool distributed,CoreStructuralLoadedFrame **out,CoreStructuralDiagnostic *d){
 if(!m||!out||!excitation)
  return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing loaded frame model/owner/excitation");
 CoreStructuralStatus admission=core_structural_validate(m,d);if(admission!=CORE_STRUCTURAL_OK)return admission;
 if(count!=3*m->node_count||m->profile!=CORE_STRUCTURAL_FRAME_2D||m->member_count>CORE_STRUCTURAL_LOADED_MEMBERS)
  return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Loaded frame requires bounded planar model and authored nodal excitation");
 for(size_t i=0;i<count;i++)if(!isfinite(excitation[i]))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Nonfinite excitation");
 for(size_t i=0;i<3;i++)if(m->gravity_m_s2[i]!=0)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Author held self/payload weight explicitly as nodal loads");
 for(size_t i=0;i<m->load_count;i++)if(m->loads[i].kind!=CORE_STRUCTURAL_NODAL)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Loaded frame currently admits nodal dead loads only");
 for(size_t i=0;i<m->member_count;i++)if(m->members[i].release_a||m->members[i].release_b)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Use explicit coincident joint nodes instead of end releases");
 CoreStructuralLoadedFrame *o=core_calloc(1,sizeof(*o));if(!o)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Loaded frame allocation failed");
 CoreStructuralStatus status=CORE_STRUCTURAL_OK;o->distributed=distributed;
 if(law_count>m->member_count||(law_count&&!laws)){status=cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid brace selection");goto done;}
 for(size_t i=0;i<law_count;i++){
  if(!memchr(laws[i].member,0,sizeof(laws[i].member))){status=cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Unterminated brace ID");goto done;}
  ptrdiff_t e=cs_find(m->members,m->member_count,sizeof(m->members[0]),laws[i].member);
  if(e<0||o->brace[e]||!isfinite(laws[i].slack_m)||laws[i].slack_m<0){status=cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Unknown/duplicate brace or invalid slack gap");goto done;}
  o->brace[e]=true;o->slack[e]=laws[i].slack_m;
 }
 if(distributed){
  if(!law_count||!mass){status=cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Distributed braces require axial mass selection");goto done;}
  for(size_t i=0;i<law_count;i++){bool found=false;for(size_t j=0;j<mass->axial_member_count;j++)found=found||!strcmp(laws[i].member,mass->axial_members[j]);if(!found){status=cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,laws[i].member,"Distributed brace requires reference-linear translational mass");goto done;}}
 }
 status=core_structural_transient_create(m,mass,settings,CORE_STRUCTURAL_INITIAL_ZERO,0,0,NULL,NULL,0,&o->motion,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 const CoreStructuralDynamicView *v=core_structural_transient_operators(o->motion);size_t f=v->coordinates,n=v->free_coordinates;
 if(f>CORE_STRUCTURAL_LOADED_FULL||n>CORE_STRUCTURAL_TRANSIENT_FREE){char text[128];snprintf(text,sizeof(text),"Loaded frame exceeds%u full/%u free coordinates",CORE_STRUCTURAL_LOADED_FULL,CORE_STRUCTURAL_TRANSIENT_FREE);status=cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,text);goto done;}
 size_t motion_bytes=(3*n*n+2*f*f+f)*sizeof(double)+sizeof(*o->motion)+sizeof(*m);
 size_t extra_bytes=(f*f+5*f+n*n+2*n)*sizeof(double)+sizeof(*o);
 if(v->scratch_estimate_bytes+motion_bytes+extra_bytes>128u*1024u*1024u){status=cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Combined loaded-frame storage exceeds128MiB");goto done;}
 SlWork w={.model=m,.view=v,.brace=o->brace,.slack=o->slack};size_t length=f*f+5*f+n*n+2*n;double *storage=core_calloc(length,sizeof(double));
 if(!storage){status=cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Loaded equilibrium scratch allocation failed");goto done;}
 w.k=storage;w.g=w.k+f*f;w.u=w.g+f;w.force=w.u+f;w.trial=w.force+f;w.reduced=w.trial+f;w.residual=w.reduced+n*n;w.step=w.residual+n;
 for(size_t a=0;a<m->node_count;a++)for(size_t i=0;i<f;i++)if(v->order[i].component==0&&!strcmp(v->order[i].id,m->nodes[a].id)){w.node[a]=i/3;break;}
 memcpy(w.force,o->motion->full_f,f*sizeof(double));
 status=distributed?sl_distributed_equilibrate(&w,&o->equilibrium,d):sl_equilibrate(&w,&o->equilibrium,d);
 if(status==CORE_STRUCTURAL_OK){
  memcpy(o->motion->system->data,w.reduced,n*n*sizeof(double));memcpy(o->motion->full_k,w.k,f*f*sizeof(double));
  memset(o->motion->full_f,0,f*sizeof(double));memset((double *)v->force,0,n*sizeof(double));
  for(size_t a=0;a<m->node_count;a++)for(size_t j=0;j<3;j++)o->motion->full_f[3*w.node[a]+j]=excitation[3*a+j];
  for(size_t i=0;i<f;i++)for(size_t p=v->map_offsets[i];p<v->map_offsets[i+1];p++)((double *)v->force)[v->map_columns[p]]+=v->map_values[p]*o->motion->full_f[i];
  status=core_structural_dynamic_rayleigh(o->motion->system,settings->alpha_m,settings->beta_k,o->motion->c,n*n,d);
  if(status==CORE_STRUCTURAL_OK){
   for(size_t i=0;i<n*n;i++)w.reduced[i]=v->mass[i]+.5*settings->dt_s*o->motion->c[i]+.25*settings->dt_s*settings->dt_s*v->stiffness[i];
   status=sd_factor(w.reduced,n,o->motion->factor,d);
  }
 }
 core_free(storage);
 if(status==CORE_STRUCTURAL_OK){
  SlLimit *limit=core_calloc(1,sizeof(*limit));if(!limit)status=cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Perturbation bound allocation failed");
  else {double minimum=1e300;for(size_t i=0;i<m->member_count;i++){const CoreStructuralMember *member=&m->members[i];const CoreStructuralNode *a=&m->nodes[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),member->node_a)],*b=&m->nodes[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),member->node_b)];minimum=fmin(minimum,hypot(b->x_m-a->x_m,b->y_m-a->y_m));}limit->translation=.001*minimum;o->motion->validation_context=limit;o->motion->validate_candidate=perturbation;}
 }
 if(status==CORE_STRUCTURAL_OK){if(d)memset(d,0,sizeof(*d));core_structural_loaded_frame_destroy(*out);*out=o;o=NULL;}
done:core_structural_loaded_frame_destroy(o);return status;
}
