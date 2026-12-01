#ifndef SS_RESULTS_FIELDS_H
#define SS_RESULTS_FIELDS_H
#include "../inspection/snapshot.h"
#include "../inspection/entities.h"
typedef struct SSQuantity {const char *name,*key,*units,*basis;int component;bool nodal,positive,ratio;} SSQuantity;
typedef struct SSRange {double low,high,observed_low,observed_high;size_t count,unavailable;} SSRange;
bool ss_limits_assessed(const SSInspection *s);
const cJSON *ss_result(const SSInspection *s);
const cJSON *ss_result_record(const cJSON *result,const char *kind,const char *id);
const SSQuantity *ss_quantity(const char *profile,unsigned index);
unsigned ss_quantity_count(const char *profile);
bool ss_value(const cJSON *record,const SSQuantity *q,double *value);
bool ss_polynomial(const cJSON *record,const char *key,unsigned count,double t,double *value);
bool ss_frame_point(const cJSON *model,const cJSON *member,const cJSON *result,double t,double magnification,SSPoint *point);
bool ss_mesh_point(const cJSON *result,const char *id,double magnification,bool deform,SSPoint *point);
bool ss_field_value(const cJSON *model,const cJSON *result,const cJSON *cell,unsigned point,const SSQuantity *q,double *value);
SSRange ss_field_range(const cJSON *model,const cJSON *result,const SSQuantity *q);
bool ss_result_pick(const SSView *view,const cJSON *result,const SSQuantity *q,float x,float y,SSSelection *out);
cJSON *ss_quantity_readout(const SSInspection *s,const SSSelection *selection,unsigned quantity);
cJSON *ss_result_inspector(const SSInspection *s,const SSSelection *selection);
#endif
