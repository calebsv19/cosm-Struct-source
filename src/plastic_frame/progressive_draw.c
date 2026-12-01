#include "lab.h"
#include <stdio.h>
bool ss_pf_progressive_readouts(KitRenderContext *ctx,KitRenderFrame *f,SSGeometryFrame *store,SSPlasticFrameLab *s,int w,int h){
 const CoreStructuralProgressiveFrameState *v=&s->progressive;char row[SS_TEXT_BYTES];bool ok=true;
 #define ROW(y) do{ok=ss_ui_experiment_text(ctx,f,store,w,h,40,y,row,false)&&ok;}while(0)
 snprintf(row,sizeof(row),"Progressive response | %zu / %u releases | t %.3f / %.3f s | deformation x%.3g",v->events,s->doc.secondary_enabled?2:1,v->motion.time_s,s->doc.motion_settings.maximum_ticks*s->doc.motion_settings.dt_s,s->magnification);ROW(h-265);
 for(size_t j=0;j<2;j++){snprintf(row,sizeof(row),"Roof %s | %s | q %.3f / %.3f mrad | moment %.3f kNm | relative rotation %.3f mrad",j?"b":"a",s->accepted.joint_failed[j]?"RELEASED":"ACTIVE",1000*s->accepted.joint_accumulated_rotation_rad[j],1000*(j==s->doc.joint_failure_end?s->doc.joint_failure_rotation:s->doc.secondary_rotation),s->accepted.joint_moment_nm[j]/1000,1000*s->accepted.joint_rotation_rad[j]);ROW(h-230+(int)j*35);}
 if(v->events==2)snprintf(row,sizeof(row),"Event 1: load %.6f | Event 2: tick %llu at %.3f s | no position or velocity jump",v->event[0].load_factor,(unsigned long long)v->event[1].tick,v->event[1].time_s);else snprintf(row,sizeof(row),"%s | secondary checks only during physical-time motion",v->events?"Primary released; load held":"Load toward primary rotation threshold");ROW(h-160);
 snprintf(row,sizeof(row),"Kinetic %.5g J | damping %.5g J | energy defect %.3g J | removed spring energy %.5g J",v->motion.kinetic_j,v->motion.damping_work_j,v->motion.energy_balance_j,v->motion.removed_elastic_j);ROW(h-125);
 snprintf(row,sizeof(row),"Dynamic residual %.3g N / %.3g Nm | %u refused | secondary event resolved at dt %.4g s",s->accepted.state.residual_n,s->accepted.state.residual_nm,s->refused,s->doc.motion_settings.dt_s);ROW(h-90);return ok;
 #undef ROW
}
