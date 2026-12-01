#include "core_structural_progressive_frame_internal.h"
#include <math.h>
#include <string.h>
void cs_pg_publish(CoreStructuralProgressiveFrame *o){
 CoreStructuralPlasticFrameResult *r=&o->response.accepted.frame;
 if(o->accepted.events){const CoreStructuralProgressiveEvent *e=&o->accepted.event[0];r->failure_reached=true;r->failed_joint=e->joint;r->failure_factor=e->load_factor;r->accepted_factor=e->load_factor;r->joint_failure_threshold_rad=e->threshold_rad;r->joint_failure_sampled_rad=e->sampled_rotation_rad;r->event_dissipation_j=o->response.accepted.removed_elastic_j;memcpy(r->pre_joint_moment_nm,e->pre_moment_nm,sizeof(r->pre_joint_moment_nm));memcpy(r->post_joint_moment_nm,e->post_moment_nm,sizeof(r->post_joint_moment_nm));}
 o->accepted.motion=o->response.accepted;
}
CoreStructuralStatus cs_pg_release(CoreStructuralProgressiveFrame *o,size_t joint,double threshold,CoreStructuralFiberBeamCancel cb,void *ctx,CoreStructuralDiagnostic *d){
 if(o->accepted.events>=2||o->response.active->model.joint_released[joint])return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Progressive event cap or repeated joint release");
 CoreStructuralFrameMotionState before=o->response.accepted;CoreStructuralProgressiveEvent *e=&o->accepted.event[o->accepted.events];memset(e,0,sizeof(*e));e->joint=joint;e->tick=before.tick;e->time_s=before.time_s;e->load_factor=before.frame.accepted_factor;e->threshold_rad=threshold;e->sampled_rotation_rad=before.frame.joint_accumulated_rotation_rad[joint];double moment=before.frame.joint_moment_nm[joint],K=o->model.frame.joint[joint].stiffness_nm_per_rad;e->removed_elastic_j=.5*moment*(moment/K);if(!isfinite(e->removed_elastic_j)||e->removed_elastic_j<0)return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Progressive removed spring energy invalid");memcpy(e->pre_moment_nm,before.frame.joint_moment_nm,sizeof(e->pre_moment_nm));
 o->response.active->model.joint_released[joint]=true;CoreStructuralStatus status=cs_motion_initialize(&o->response,cb,ctx,d);if(status!=CORE_STRUCTURAL_OK)return status;
 if(memcmp(before.frame.state.displacement,o->response.accepted.frame.state.displacement,sizeof(before.frame.state.displacement))||memcmp(before.velocity,o->response.accepted.velocity,sizeof(before.velocity)))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Release must preserve pose and velocity exactly");
 memcpy(e->post_moment_nm,o->response.accepted.frame.joint_moment_nm,sizeof(e->post_moment_nm));o->response.accepted.removed_elastic_j=before.removed_elastic_j+e->removed_elastic_j;
 /* First event defines a post-release energy reference. Later events remove
  * exactly their stored spring energy from that reference, keeping the running
  * dynamic defect/work ledger continuous. No event impulse or external work. */
 if(o->accepted.events)o->response.accepted.initial_internal_work_j=before.initial_internal_work_j-e->removed_elastic_j;
 o->accepted.events++;return CORE_STRUCTURAL_OK;
}
