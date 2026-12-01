#ifndef SS_ENTITIES_H
#define SS_ENTITIES_H
#include "../viewport/view.h"
typedef struct SSSelection {char kind[24],id[96];unsigned overlap,point;} SSSelection;
const cJSON *ss_entity(const cJSON *model,const char *kind,const char *id);
bool ss_node(const cJSON *model,const char *id,SSPoint *p);
SSPoint ss_panel_point(const SSPoint points[4],double u,double v);
bool ss_panel(const cJSON *model,const cJSON *panel,SSPoint p[4]);
bool ss_region(const cJSON *model,const char *id,SSPoint *a,SSPoint *b);
bool ss_anchor(const cJSON *model,const char *kind,const cJSON *entity,SSPoint *p);
void ss_selection_reconcile(SSSelection *s,const cJSON *model);
bool ss_pick(const SSView *view,const cJSON *model,float x,float y,unsigned cycle,SSSelection *out);
#endif
