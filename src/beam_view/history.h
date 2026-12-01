#ifndef SS_BEAM_HISTORY_H
#define SS_BEAM_HISTORY_H
#include "core_structural_fiber_thermal.h"
#include "cJSON.h"
#define SS_BEAM_STEPS 64u
#define SS_BEAM_FROZEN_BYTES (16u*1024u*1024u)
#define SS_BEAM_INPUT_BYTES (2u*1024u*1024u)
typedef struct SSBeamHistory {
 CoreStructuralFiberBeamModel model;
 CoreStructuralFiberThermalLaw law;
 bool thermal, frozen;
 char provenance_json[8192],thermal_source_sha256[65];
 uint64_t sample[64],time_num[64],time_den[64];
 size_t count;
 char title[80],sha256[65],label[SS_BEAM_STEPS][80];
 CoreStructuralFiberBeamResult result[SS_BEAM_STEPS];
} SSBeamHistory;
/* Authored documents replay ordered steps through the shared numerical owner.
 * Whole-document publication is transactional; failure leaves *accepted intact.
 * This is replay from source, not a material checkpoint restore. */
bool ss_beam_parse_model(SSBeamHistory *,const cJSON *);
bool ss_beam_frozen_replace(SSBeamHistory **,const cJSON *,char error[192]);
char *ss_beam_print(const cJSON *);
bool ss_beam_replace_cancel(SSBeamHistory **,const char *,size_t,CoreStructuralFiberBeamCancel,void *,char error[192]);
bool ss_beam_replace(SSBeamHistory **accepted,const char *bytes,size_t length,char error[192]);
bool ss_beam_open_cancel(SSBeamHistory **,const char *,CoreStructuralFiberBeamCancel,void *,char error[192]);
bool ss_beam_open(SSBeamHistory **accepted,const char *path,char error[192]);
cJSON *ss_beam_result_json(const SSBeamHistory *,size_t frame);
#endif
