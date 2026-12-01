#ifndef SS_DESKTOP_STUDY_PROOF_H
#define SS_DESKTOP_STUDY_PROOF_H
#include "study_controller.h"
typedef struct SSStudyProof {const char *path,*mode;unsigned stage,frames_while_worker;bool ran,cancelled;double shared_baseline_high,auto_baseline_high;float zoom,pan;bool camera_preserved;} SSStudyProof;
void ss_study_proof_step(SSStudyProof *p,SSStudyController *c,SSWorkbenchView *v,SSInspection *s);
void ss_study_proof_write(const SSStudyProof *p,const SSStudyController *c,const SSWorkbenchView *v,const SSInspection *s);
#endif
