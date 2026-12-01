#ifndef SS_GEOMETRY_H
#define SS_GEOMETRY_H
#include "kit_render.h"
#include "../inspection/entities.h"
#define SS_TEXT_CAP 4096
#define SS_TEXT_BYTES 160
typedef struct SSGeometryFrame {char (*labels)[SS_TEXT_BYTES];size_t count,capacity;bool valid;} SSGeometryFrame;
bool ss_geometry_draw(KitRenderContext *ctx,KitRenderFrame *frame,const SSView *view,const cJSON *model,const SSSelection *selection,bool labels,SSGeometryFrame *storage);
bool ss_geometry_label(KitRenderContext *ctx,KitRenderFrame *f,SSGeometryFrame *s,const SSView *view,float x,float y,const char *text);
void ss_support_dofs(const cJSON *model,const cJSON *entity,char out[48]);
void ss_load_vector(const cJSON *model,const cJSON *load,double *fx,double *fy,double *normal,double *moment);
#endif
