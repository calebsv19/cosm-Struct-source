#ifndef SS_SOFTENING_BEAM_LAB_H
#define SS_SOFTENING_BEAM_LAB_H
#include "document.h"
#include <stdio.h>
#include "../beam_lab/ordinary_ui.h"
typedef struct SSSofteningBeamLab {
 SSSofteningBeamDocument doc;CoreStructuralSofteningBeam *owner;CoreStructuralSofteningBeamResult accepted;
 cJSON *document;char path[4096],error[192];SSOrdinaryUi ordinary;
 unsigned published,refused;bool slider,browser,ramping;double seconds,start;
 double sag_history[512],moment_history[512];unsigned history_count;
} SSSofteningBeamLab;
struct SSLab;
bool ss_sb_open(struct SSLab *,const char *);
void ss_sb_destroy(SSSofteningBeamLab *);
bool ss_sb_set(SSSofteningBeamLab *,double);
bool ss_sb_release(SSSofteningBeamLab *);
bool ss_sb_reset(SSSofteningBeamLab *);
bool ss_sb_save(SSSofteningBeamLab *,const char *);
bool ss_sb_event(SSSofteningBeamLab *,const SDL_Event *,int,int);
void ss_sb_advance(SSSofteningBeamLab *,double);
bool ss_sb_draw(KitRenderContext *,SSSofteningBeamLab *,int,int);
cJSON *ss_sb_readback(const SSSofteningBeamLab *);
bool ss_sb_proof(struct SSLab *,double,const char *,FILE *,char[4096]);
#endif
