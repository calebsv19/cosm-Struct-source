#ifndef SS_BEAM_LAYOUT_H
#define SS_BEAM_LAYOUT_H
#include "view.h"
#include <math.h>
/* Drawing and pointer admission share logical-pixel regions. */
typedef struct SSBeamLayout {KitRenderRect beam,map,chart,timeline;float cell_height,side;} SSBeamLayout;
static inline SSBeamLayout ss_beam_layout(int w,int h,size_t fibers){
 float width=w-440,beam_height=.22f*h,cell=fminf(12,144.f/(fibers?fibers:1));
 float map_top=140+beam_height+40,chart_top=map_top+cell*fibers+72;
 return (SSBeamLayout){{30,140,width,beam_height},{30,map_top,width,cell*fibers},{30,chart_top,width,h-152-chart_top},{30,h-84,width,36},cell,w-375};
}
static inline bool ss_beam_contains(KitRenderRect r,int x,int y){return x>=r.x&&x<r.x+r.width&&y>=r.y&&y<r.y+r.height;}
#define SS_BEAM_PREV 201u
#define SS_BEAM_PLAY 202u
#define SS_BEAM_NEXT 203u
#define SS_BEAM_FIELD 204u
#define SS_BEAM_SCALE 205u
#define SS_BEAM_SHAPE 206u
#define SS_BEAM_FIT 207u
#endif
