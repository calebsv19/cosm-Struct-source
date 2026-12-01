#include "core_structural_plastic_frame_internal.h"
#include "core_base.h"
#include <math.h>
void core_structural_plastic_frame_destroy(CoreStructuralPlasticFrame *o){if(o){for(size_t j=0;j<o->model.joints;j++)core_structural_uniaxial_destroy(o->joint_points[j]);for(size_t i=0;i<2*o->model.members*o->model.fibers;i++)core_structural_uniaxial_destroy(o->points[i]);core_free(o);}}
CoreStructuralStatus core_structural_plastic_frame_create(const CoreStructuralPlasticFrameModel *m,CoreStructuralPlasticFrame **out,CoreStructuralDiagnostic *d){
 if(!m||!out||*out||m->nodes<2||m->nodes>9||m->joints>8||m->nodes+m->joints>9||!m->members||m->members>8||m->fibers<2||m->fibers>16)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Plastic frame bounds:2..9 nodes,1..8 members,2..16 fibers");
 if(m->corotational&&(!isfinite(m->maximum_chord_rotation_rad)||m->maximum_chord_rotation_rad<=0||m->maximum_chord_rotation_rad>.75))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Corotational chord rotation bound must be(0,.75]rad");
 for(size_t i=0;i<m->nodes;i++)if(!isfinite(m->x_m[i])||!isfinite(m->y_m[i]))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Nonfinite plastic frame node");
 bool reached[9]={true};for(size_t e=0;e<m->members;e++)if(m->member[e].node_a>=m->nodes||m->member[e].node_b>=m->nodes||m->member[e].node_a==m->member[e].node_b)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Invalid plastic frame member endpoints");
 for(size_t pass=0;pass<m->nodes;pass++)for(size_t e=0;e<m->members;e++){size_t a=m->member[e].node_a,b=m->member[e].node_b;if(reached[a]||reached[b])reached[a]=reached[b]=true;}
 for(size_t i=0;i<m->nodes;i++)if(!reached[i])return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Plastic frame must be a connected graph");
 for(size_t j=0;j<m->joints;j++){const CoreStructuralPlasticFrameJoint *v=&m->joint[j];if(v->member>=m->members||v->end>1||!isfinite(v->stiffness_nm_per_rad)||v->stiffness_nm_per_rad<1||v->stiffness_nm_per_rad>1e12)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Invalid elastic rotational joint");for(size_t k=0;k<j;k++)if(m->joint[k].member==v->member&&m->joint[k].end==v->end)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Duplicate rotational joint endpoint");}
 CoreStructuralPlasticFrame *o=core_calloc(1,sizeof(*o));if(!o)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Plastic frame allocation");o->model=*m;for(size_t j=0;j<m->joints;j++){o->model.fixed[3*(m->nodes+j)]=o->model.fixed[3*(m->nodes+j)+1]=true;o->model.fixed[3*(m->nodes+j)+2]=false;}o->accepted.joints=m->joints;o->accepted.state.elements=m->members;o->accepted.state.fibers=m->fibers;
 for(size_t e=0;e<m->members;e++){
  CoreStructuralFiberBeamModel b;double c,s;cs_plastic_frame_member(m,e,&b,&c,&s);CoreStructuralFiberBeam *beam=NULL;CoreStructuralStatus status=core_structural_fiber_beam_create(&b,&beam,d);
  if(status!=CORE_STRUCTURAL_OK){core_structural_plastic_frame_destroy(o);return status;}
  for(size_t p=0;p<2*m->fibers;p++){o->points[2*e*m->fibers+p]=beam->points[p];beam->points[p]=NULL;}core_structural_fiber_beam_destroy(beam);
 }
 for(size_t j=0;j<m->joints;j++){CoreStructuralStatus status=cs_pf_joint_law_create(m,j,&o->joint_points[j],d);if(status!=CORE_STRUCTURAL_OK){core_structural_plastic_frame_destroy(o);return status;}}
 *out=o;return cs_diagnostic(d,CORE_STRUCTURAL_OK,NULL,"Created connected plastic frame");
}
CoreStructuralStatus core_structural_plastic_frame_read(const CoreStructuralPlasticFrame *o,CoreStructuralPlasticFrameResult *out,CoreStructuralDiagnostic *d){if(!o||!out)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing plastic frame read owner/output");*out=o->accepted;return CORE_STRUCTURAL_OK;}
static CoreStructuralStatus evaluate(const void *m,const CoreStructuralFiberBeamTarget *t,CsFiberWork *w,CoreStructuralDiagnostic *d){return cs_plastic_frame_evaluate(m,t,w,NULL,d);}
CoreStructuralStatus core_structural_plastic_frame_step(CoreStructuralPlasticFrame *o,uint64_t expected,const CoreStructuralPlasticFrameTarget *target,size_t limit,CoreStructuralFiberBeamCancel cancel,void *context,CoreStructuralPlasticFrameResult *out,CoreStructuralDiagnostic *d){
 if(!o||!target||!out||o->busy||expected!=o->accepted.state.step||!limit||limit>64)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing/stale/reentrant plastic frame step or iteration bound");
 if(expected>=CORE_STRUCTURAL_UNIAXIAL_MAX_STEPS)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Plastic frame history exhausted");
 CoreStructuralPlasticFrameTarget input=*target;for(size_t i=0;i<27;i++)if(!isfinite(input.load[i])||!isfinite(input.displacement[i])||(!o->model.fixed[i]&&input.displacement[i]!=0)||(i>=3*o->model.nodes&&(input.load[i]!=0||input.displacement[i]!=0)))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid plastic frame target");
 CsFiberWork *w=core_calloc(1,sizeof(*w));if(!w)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Plastic frame work allocation");o->busy=true;w->result=o->accepted.state;w->result.step++;
 size_t points=2*o->model.members*o->model.fibers;CoreStructuralStatus status=CORE_STRUCTURAL_OK;CoreStructuralPlasticFrameResult result={0};
 for(size_t p=0;p<points;p++){
  if(cs_fiber_cancel(cancel,context,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}CoreStructuralUniaxialSnapshot snapshot;status=core_structural_uniaxial_snapshot(o->points[p],&snapshot,d);if(status!=CORE_STRUCTURAL_OK)goto done;
  status=core_structural_uniaxial_create(&snapshot.material,&w->points[p],d);if(status!=CORE_STRUCTURAL_OK)goto done;status=core_structural_uniaxial_restore(w->points[p],&snapshot,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 }
 for(size_t j=0;j<o->model.joints;j++)if(o->joint_points[j]){
  if(cs_fiber_cancel(cancel,context,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}CoreStructuralUniaxialSnapshot snap;status=core_structural_uniaxial_snapshot(o->joint_points[j],&snap,d);if(status==CORE_STRUCTURAL_OK)status=core_structural_uniaxial_create(&snap.material,&w->joint_points[j],d);if(status==CORE_STRUCTURAL_OK)status=core_structural_uniaxial_restore(w->joint_points[j],&snap,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 }
 CsFiberSystem system={.dofs=3*(o->model.nodes+o->model.joints),.fixed=o->model.fixed,.energy_line_search=o->model.corotational,.model=&o->model,.evaluate=evaluate};for(size_t e=0;e<o->model.members;e++)for(size_t f=0;f<o->model.fibers;f++){const CoreStructuralPlasticFrameMember *m=&o->model.member[e];double v=m->fiber_area_m2[f]*m->material[f].yield_stress_pa;system.force_scale+=v;system.moment_scale+=v*fabs(m->fiber_y_m[f]);}
 if(!isfinite(system.force_scale)||!isfinite(system.moment_scale)){status=cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Plastic frame force scales overflow");goto done;}
 status=cs_fiber_system_solve(&system,&input,w,limit,cancel,context,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 status=cs_plastic_frame_evaluate(&o->model,&input,w,result.member_local_end,d);if(status!=CORE_STRUCTURAL_OK)goto done;
 for(size_t p=0;p<points;p++){if(cs_fiber_cancel(cancel,context,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}status=core_structural_uniaxial_commit(w->points[p],&w->trials[p],d);if(status!=CORE_STRUCTURAL_OK)goto done;}
 for(size_t j=0;j<o->model.joints;j++)if(w->joint_points[j]&&!o->model.joint_released[j]){if(cs_fiber_cancel(cancel,context,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}status=core_structural_uniaxial_commit(w->joint_points[j],&w->joint_trials[j],d);if(status!=CORE_STRUCTURAL_OK)goto done;}
 if(cs_fiber_cancel(cancel,context,d)){status=CORE_STRUCTURAL_CANCELLED;goto done;}
 for(size_t j=0;j<o->model.joints;j++){CoreStructuralUniaxial *old=o->joint_points[j];o->joint_points[j]=w->joint_points[j];w->joint_points[j]=old;}
 for(size_t p=0;p<points;p++){CoreStructuralUniaxial *old=o->points[p];o->points[p]=w->points[p];w->points[p]=old;}result.state=w->result;if(o->model.corotational)cs_frame_stability(&o->model,w->stiffness,&result.stability);cs_pf_joint_result(&o->model,w,&result);o->accepted=result;*out=result;cs_diagnostic(d,CORE_STRUCTURAL_OK,NULL,"Accepted globally converged connected plastic frame increment");
 done:for(size_t j=0;j<o->model.joints;j++)core_structural_uniaxial_destroy(w->joint_points[j]);for(size_t p=0;p<points;p++)core_structural_uniaxial_destroy(w->points[p]);core_free(w);o->busy=false;return status;
}
