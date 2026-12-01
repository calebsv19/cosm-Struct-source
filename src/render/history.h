#ifndef SS_RENDER_HISTORY_H
#define SS_RENDER_HISTORY_H
#include "physical.h"
#include "../results/history.h"
bool ss_history_draw(KitRenderContext *,KitRenderFrame *,const SSView *,const SSInspection *,const SSHistory *,const SSPhysicalView *,SSGeometryFrame *);
cJSON *ss_history_inspector(const SSInspection *,const SSSelection *,unsigned);
bool ss_history_pick(const SSView *,const SSInspection *,unsigned,float,float,SSSelection *);
#endif
