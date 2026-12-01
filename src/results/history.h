#ifndef SS_HISTORY_H
#define SS_HISTORY_H
#include "fields.h"
typedef struct SSHistory {cJSON *root;unsigned selected;double cursor;bool playing,shared;unsigned changes;char error[160];} SSHistory;
bool ss_history_replace(SSHistory *,SSInspection *,const char *,size_t);
bool ss_history_show(SSHistory *,SSInspection *,unsigned);
bool ss_history_advance(SSHistory *,SSInspection *,double elapsed);
char *ss_history_print(const cJSON *);
void ss_history_destroy(SSHistory *);
const cJSON *ss_history_frame(const SSHistory *);
const char *ss_history_quantity(unsigned);
double ss_history_value(const cJSON *,unsigned,bool *);
SSRange ss_history_range(const SSHistory *,const SSInspection *,unsigned);
#endif
