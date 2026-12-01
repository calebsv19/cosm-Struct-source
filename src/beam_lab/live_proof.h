#ifndef SS_LAB_LIVE_PROOF_H
#define SS_LAB_LIVE_PROOF_H
#include "lab.h"
#include <stdio.h>
/* Opt-in native acceptance observer; no effect in normal interactive sessions. */
bool ss_lab_live_proof(SSLab *,double,const char *,FILE *,char capture[4096]);
#endif
