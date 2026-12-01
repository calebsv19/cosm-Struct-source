#ifndef SS_VIEW_H
#define SS_VIEW_H
#include "core_viewport2d.h"
#include "../inspection/snapshot.h"
typedef struct SSPoint {double x,y;} SSPoint;
enum {SS_VIEW_RIGHT=366,SS_VIEW_BOTTOM=196};
typedef struct SSView {CoreViewport2D camera;float x,y,width,height;double origin_x,origin_y;unsigned generation;bool ready;} SSView;
void ss_view_init(SSView *v);
SSView ss_view_plot(const SSView *view,bool plate_inset);
bool ss_view_layout(SSView *v,int width,int height);
bool ss_view_fit(SSView *v,const cJSON *model);
bool ss_view_project(const SSView *v,SSPoint p,float *x,float *y);
bool ss_view_unproject(const SSView *v,float x,float y,SSPoint *p);
bool ss_view_contains(const SSView *v,float x,float y);
bool ss_view_zoom(SSView *v,float x,float y,float factor);
bool ss_view_pan(SSView *v,float dx,float dy);
#endif
