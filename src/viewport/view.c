#include "view.h"
#include <math.h>
#include <string.h>
void ss_view_init(SSView *v){memset(v,0,sizeof(*v));core_viewport2d_init(&v->camera);v->camera.min_zoom=1e-6f;v->camera.max_zoom=1e6f;}
SSView ss_view_plot(const SSView *v,bool inset){SSView out=*v;out.y+=88;out.height-=88+(inset?120:0);out.camera.pan_y-=88;return out;}
bool ss_view_layout(SSView *v,int w,int h){float nw=(float)w-SS_VIEW_RIGHT,nh=(float)h-SS_VIEW_BOTTOM;if(nw<=0||nh<=0)return false;if(v->width>0&&v->height>0)core_viewport2d_pan_by(&v->camera,(nw-v->width)*.5f,(nh-v->height)*.5f);v->x=24;v->y=84;v->width=nw;v->height=nh;return true;}
bool ss_view_fit(SSView *v,const cJSON *model){
 const cJSON *nodes=cJSON_GetObjectItemCaseSensitive(model,"nodes"),*n=NULL;double lo_x=INFINITY,hi_x=-INFINITY,lo_y=INFINITY,hi_y=-INFINITY;
 cJSON_ArrayForEach(n,nodes){const cJSON *x=cJSON_GetObjectItemCaseSensitive(n,"x_m"),*y=cJSON_GetObjectItemCaseSensitive(n,"y_m");if(!cJSON_IsNumber(x)||!cJSON_IsNumber(y)||!isfinite(x->valuedouble)||!isfinite(y->valuedouble))return false;lo_x=fmin(lo_x,x->valuedouble);hi_x=fmax(hi_x,x->valuedouble);lo_y=fmin(lo_y,y->valuedouble);hi_y=fmax(hi_y,y->valuedouble);}
 double dx=hi_x-lo_x,dy=hi_y-lo_y;if(!isfinite(dx)||!isfinite(dy)||dx>1e12||dy>1e12||v->width<=0||v->height<=0)return false;
 SSView next=*v;next.origin_x=lo_x+dx*.5;next.origin_y=lo_y+dy*.5;
 const cJSON *profile=cJSON_GetObjectItemCaseSensitive(model,"profile");bool plate=cJSON_IsString(profile)&&!strcmp(profile->valuestring,"plate_2d");float bottom=plate?120:0;
 if(core_viewport2d_reset_to_fit(&next.camera,fmaxf(1,v->width-140),fmaxf(1,v->height-88-bottom-80),(float)fmax(dx,.1),(float)fmax(dy,.1)).code!=CORE_OK)return false;
 next.camera.pan_x=v->width*.5f;next.camera.pan_y=(v->height+88-bottom)*.5f;next.ready=true;*v=next;return true;
}
bool ss_view_project(const SSView *v,SSPoint p,float *x,float *y){double lx=p.x-v->origin_x,ly=v->origin_y-p.y;if(!v->ready||!isfinite(lx)||!isfinite(ly)||fabs(lx)>1e12||fabs(ly)>1e12)return false;if(core_viewport2d_content_to_screen(&v->camera,(float)lx,(float)ly,x,y).code!=CORE_OK)return false;*x+=v->x;*y+=v->y;return isfinite(*x)&&isfinite(*y);}
bool ss_view_unproject(const SSView *v,float x,float y,SSPoint *p){float lx,ly;if(!v->ready||core_viewport2d_screen_to_content(&v->camera,x-v->x,y-v->y,&lx,&ly).code!=CORE_OK)return false;p->x=v->origin_x+lx;p->y=v->origin_y-ly;return isfinite(p->x)&&isfinite(p->y);}
bool ss_view_contains(const SSView *v,float x,float y){return isfinite(x)&&isfinite(y)&&x>=v->x&&y>=v->y&&x<=v->x+v->width&&y<=v->y+v->height;}
bool ss_view_zoom(SSView *v,float x,float y,float f){return v->ready&&ss_view_contains(v,x,y)&&core_viewport2d_zoom_at_screen_anchor(&v->camera,x-v->x,y-v->y,f).code==CORE_OK;}
bool ss_view_pan(SSView *v,float dx,float dy){CoreViewport2D next=v->camera;if(!v->ready||core_viewport2d_pan_by(&next,dx,dy).code!=CORE_OK||core_viewport2d_validate(&next).code!=CORE_OK)return false;v->camera=next;return true;}
