#ifndef SS_SPATIAL_UI_LAYOUT_H
#define SS_SPATIAL_UI_LAYOUT_H
#include "view.h"
#define S3_UI_PREV 301u
#define S3_UI_PLAY 302u
#define S3_UI_NEXT 303u
#define S3_UI_FIELD 304u
#define S3_UI_SCALE 305u
#define S3_UI_SHAPE 306u
#define S3_UI_FIT 307u
#define S3_UI_COMPARE 308u
#define S3_UI_AXES 309u
#define S3_UI_LABELS 310u
#define S3_UI_REGION 311u
#define S3_UI_GOVERNING 312u
static inline KitRenderRect s3_ui_timeline(const S3View *v){return (KitRenderRect){v->x,v->y+v->h+45,v->w,34};}
static inline bool s3_ui_contains(KitRenderRect b,int x,int y){return x>=b.x&&x<b.x+b.width&&y>=b.y&&y<b.y+b.height;}
#endif
