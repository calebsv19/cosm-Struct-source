#include "lab.h"
void ss_pf_joint_select(SSPlasticFrameLab *s,unsigned i){if(!s||!s->doc.joint_compare||i>2)return;s->joint_view=i;if(s->accepted_revision)s->accepted=s->joint_results[i];}
