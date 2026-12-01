#ifndef SS_RESULTS_STUDY_H
#define SS_RESULTS_STUDY_H
#include "fields.h"
typedef struct SSStudy {cJSON *root;unsigned selected;bool baseline_mode,shared;SSInspection baseline;SSRange ranges[18];char range_profile[24];char error[160];} SSStudy;
bool ss_study_replace(SSStudy *study,const char *bytes,size_t size);
void ss_study_destroy(SSStudy *study);
bool ss_study_show(SSStudy *study,SSInspection *snapshot,unsigned index);
const cJSON *ss_study_cases(const SSStudy *study);
const cJSON *ss_study_bundle(const SSStudy *study,unsigned index);
SSRange ss_study_range(SSStudy *study,const SSInspection *snapshot,unsigned quantity);
cJSON *ss_study_comparison(const SSStudy *study,const SSInspection *snapshot,const SSSelection *selection,unsigned quantity);
bool ss_study_governing(const SSInspection *snapshot,SSSelection *selection);
#endif
