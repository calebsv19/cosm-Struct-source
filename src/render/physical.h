#ifndef SS_RENDER_PHYSICAL_H
#define SS_RENDER_PHYSICAL_H
#include "geometry.h"
#include "../results/fields.h"
typedef struct SSPhysicalView {unsigned quantity;double magnification;bool results,deformation,shared_range;SSRange range;} SSPhysicalView;
bool ss_physical_draw(KitRenderContext *,KitRenderFrame *frame,const SSView *view,const SSInspection *snapshot,const SSSelection *selection,const SSPhysicalView *settings,SSGeometryFrame *text);
KitRenderColor ss_field_color(double value,const SSRange *range,bool ratio);
#endif
