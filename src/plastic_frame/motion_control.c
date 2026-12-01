#include "lab.h"
#include <math.h>
bool ss_pf_motion_request(SSPlasticFrameLab *s,unsigned ticks){
 if(!s||!s->doc.motion||!s->accepted.failure_reached||!ticks||ticks>32||ticks>s->doc.motion_settings.maximum_ticks-s->motion.tick||s->requested_revision==UINT64_MAX)return false;pthread_mutex_lock(&s->mutex);bool ok=!s->stopping&&s->count==0&&s->settled_revision==s->requested_revision;if(ok){SSPFCommand c={.factor=s->accepted_factor,.epoch=s->epoch,.revision=++s->requested_revision,.ticks=ticks};s->queue[s->head]=c;s->count=1;pthread_cond_signal(&s->changed);}pthread_mutex_unlock(&s->mutex);return ok;
}
void ss_pf_motion_advance(SSPlasticFrameLab *s,double dt){
 if(!s||!s->motion_playing||!isfinite(dt)||dt<0)return;if(s->motion.tick>=s->doc.motion_settings.maximum_ticks){s->motion_playing=false;return;}/* Quarter-speed viewing changes playback pacing only. Never enlarge physical dt. */
 s->motion_clock=fmin(.032,s->motion_clock+fmin(.1,dt)*.25);unsigned ticks=(unsigned)floor(s->motion_clock/s->doc.motion_settings.dt_s+1e-10);if(ticks>32)ticks=32;uint64_t left=s->doc.motion_settings.maximum_ticks-s->motion.tick;if(ticks>left)ticks=(unsigned)left;if(ticks&&ss_pf_motion_request(s,ticks))s->motion_clock-=ticks*s->doc.motion_settings.dt_s;
}
