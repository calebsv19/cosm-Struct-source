#include "geometry.h"
#include "kit_ui.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static const KitRenderColor steel={135,190,225,255},selected={255,217,90,255},support={120,230,165,255},load_color={255,142,118,255};
static bool line(KitRenderFrame *f,float x,float y,float ex,float ey,float thick,KitRenderColor c){KitRenderLineCommand cmd={{x,y},{ex,ey},thick,c,kit_render_identity_transform()};return kit_render_push_line(f,&cmd).code==CORE_OK;}
static bool box(KitRenderFrame *f,float x,float y,float side,KitRenderColor c){KitRenderRectCommand r={{x-side*.5f,y-side*.5f,side,side},0,c,kit_render_identity_transform()};return kit_render_push_rect(f,&r).code==CORE_OK;}
bool ss_geometry_label(KitRenderContext *ctx, KitRenderFrame *f, SSGeometryFrame *s,
                       const SSView *view, float x, float y, const char *text) {
 const float margin=6;
 float width=view->width-2*margin,height=view->height-2*margin;
 if(width<=0||height<=0||!*text)return true;
 KitUiContext ui;
 if(kit_ui_context_init(&ui,ctx).code!=CORE_OK)return false;
 const CoreFontTextSizeTier tiers[]={CORE_FONT_TEXT_SIZE_BASIC,CORE_FONT_TEXT_SIZE_CAPTION};
 char fitted[SS_TEXT_BYTES];
 KitUiTextFitResult fit;
 if(kit_ui_fit_text_to_rect(&ui,text,CORE_FONT_ROLE_UI_REGULAR,tiers,2,width,height,
                            fitted,sizeof(fitted),&fit).code!=CORE_OK)return false;
 if(!fitted[0])return true;
 if(s->count>=s->capacity){s->valid=false;return false;}
 char *saved=s->labels[s->count++];
 snprintf(saved,SS_TEXT_BYTES,"%s",fitted);
 float left=view->x+margin,top=view->y+margin;
 float label_x=fmaxf(left,fminf(x,left+width-fit.width_px));
 float label_y=fmaxf(top+fit.height_px*.5f,fminf(y,top+height-fit.height_px*.5f));
 KitRenderTextCommand label={{label_x,label_y},saved,CORE_FONT_ROLE_UI_REGULAR,fit.text_tier,
                             CORE_THEME_COLOR_TEXT_PRIMARY,kit_render_identity_transform()};
 if(kit_render_push_text(f,&label).code!=CORE_OK)s->valid=false;
 return s->valid;
}
static bool highlight(const SSSelection *s,const char *kind,const cJSON *e){return !strcmp(s->kind,kind)&&!strcmp(s->id,ss_string(e,"id"));}
static bool world_line(KitRenderFrame *f,const SSView *v,SSPoint a,SSPoint b,float thick,KitRenderColor color){float ax,ay,bx,by;return ss_view_project(v,a,&ax,&ay)&&ss_view_project(v,b,&bx,&by)&&line(f,ax,ay,bx,by,thick,color);}
static double number(const cJSON *e,const char *key){const cJSON *n=cJSON_GetObjectItemCaseSensitive(e,key);return cJSON_IsNumber(n)?n->valuedouble:0;}
void ss_support_dofs(const cJSON *m,const cJSON *e,char out[48]){bool plate=!strcmp(ss_string(m,"profile"),"plate_2d"),edge=cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(e,"edge_basis"));const char *global[]={"ux","uy","rz"},*local[]={"un","ut","rz"},*plates[]={"w","rx","ry"},*plate_edge[]={"w","rn","rt"};const char **names=plate?(edge?plate_edge:plates):(edge?local:global);unsigned mask=(unsigned)number(e,"dof_mask");out[0]=0;for(int i=0;i<3;i++)if(mask&(1u<<(plate?i+3:i))){if(out[0])strcat(out,"/");strcat(out,names[i]);}}
static double component(const cJSON *e,int i){const cJSON *n=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(e,"components"),i);return cJSON_IsNumber(n)?n->valuedouble:0;}
void ss_load_vector(const cJSON *m,const cJSON *e,double *fx,double *fy,double *normal,double *moment){bool plate=!strcmp(ss_string(m,"profile"),"plate_2d");*fx=component(e,0);*fy=component(e,1);*normal=plate?component(e,3):0;*moment=plate?0:component(e,2);if(!strcmp(ss_string(e,"kind"),"uniform_local")){const cJSON *member=ss_entity(m,"members",ss_string(e,"target"));SSPoint a,b;if(ss_node(m,ss_string(member,"node_a"),&a)&&ss_node(m,ss_string(member,"node_b"),&b)){double dx=b.x-a.x,dy=b.y-a.y,len=hypot(dx,dy),x=*fx,y=*fy;if(len>0){*fx=(x*dx-y*dy)/len;*fy=(x*dy+y*dx)/len;}}}if(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(e,"edge_basis"))){SSPoint a,b;if(ss_region(m,ss_string(e,"target"),&a,&b)){double dx=b.x-a.x,dy=b.y-a.y,len=hypot(dx,dy),n=*fx,t=*fy;if(len>0){*fx=(n*dy+t*dx)/len;*fy=(-n*dx+t*dy)/len;}}}if(!strcmp(ss_string(e,"kind"),"pressure"))*normal=number(e,"pressure_pa");}
static bool arrow(KitRenderFrame *f,float x,float y,double dx,double dy,KitRenderColor c){double n=hypot(dx,dy);if(n==0)return true;float ux=(float)(dx/n),uy=(float)(-dy/n),sx=x-30*ux,sy=y-30*uy;return line(f,sx,sy,x,y,2,c)&&line(f,x,y,x-8*ux+4*uy,y-8*uy-4*ux,2,c)&&line(f,x,y,x-8*ux-4*uy,y-8*uy+4*ux,2,c);}
static bool normal_glyph(KitRenderFrame *f,float x,float y,double value,KitRenderColor c){if(!value)return true;bool ok=true;for(int i=0;i<12;i++){double a=i*6.28318530718/12,b=(i+1)*6.28318530718/12;ok=line(f,x+8*(float)cos(a),y+8*(float)sin(a),x+8*(float)cos(b),y+8*(float)sin(b),1.5f,c)&&ok;}if(value>0)ok=box(f,x,y,3,c)&&ok;else ok=line(f,x-4,y-4,x+4,y+4,1.5,c)&&line(f,x-4,y+4,x+4,y-4,1.5,c)&&ok;return ok;}
static bool moment_glyph(KitRenderFrame *f,float x,float y,double moment,KitRenderColor c){if(!moment)return true;bool ok=true;double sign=moment>0?1:-1;for(int i=0;i<10;i++){double a=sign*i*.5,b=sign*(i+1)*.5;ok=line(f,x+12*(float)cos(a),y-12*(float)sin(a),x+12*(float)cos(b),y-12*(float)sin(b),1.5,c)&&ok;}double a=sign*5;float ex=x+12*(float)cos(a),ey=y-12*(float)sin(a);return arrow(f,ex,ey,-sign*sin(a),sign*cos(a),c)&&ok;}
bool ss_geometry_draw(KitRenderContext *ctx,KitRenderFrame *f,const SSView *v,const cJSON *m,const SSSelection *s,bool labels,SSGeometryFrame *store){
 if(!v->ready||!m)return true;bool ok=true;const cJSON *e=NULL;char label[160];
 cJSON_ArrayForEach(e,cJSON_GetObjectItemCaseSensitive(m,"panels")){SSPoint p[4];if(!ss_panel(m,e,p))return false;KitRenderColor c=highlight(s,"panels",e)?selected:steel;for(int i=0;i<4;i++)ok=world_line(f,v,p[i],p[(i+1)%4],2,c)&&ok;SSPoint center;float x,y;if(labels&&ss_anchor(m,"panels",e,&center)&&ss_view_project(v,center,&x,&y)&&ss_view_contains(v,x,y)){snprintf(label,sizeof(label),"%s | t=%.4g m",ss_string(e,"id"),number(e,"thickness_m"));ok=ss_geometry_label(ctx,f,store,v,x+8,y+8,label)&&ok;}}
 cJSON_ArrayForEach(e,cJSON_GetObjectItemCaseSensitive(m,"members")){SSPoint a,b;float ax,ay,bx,by;if(!ss_node(m,ss_string(e,"node_a"),&a)||!ss_node(m,ss_string(e,"node_b"),&b)||!ss_view_project(v,a,&ax,&ay)||!ss_view_project(v,b,&bx,&by))return false;ok=line(f,ax,ay,bx,by,highlight(s,"members",e)?4:3,highlight(s,"members",e)?selected:steel)&&ok;if(labels&&ss_view_contains(v,(ax+bx)*.5f,(ay+by)*.5f))ok=ss_geometry_label(ctx,f,store,v,(ax+bx)*.5f+8,(ay+by)*.5f-22,ss_string(e,"id"))&&ok;for(int i=0;i<2;i++){const cJSON *release=cJSON_GetObjectItemCaseSensitive(e,i?"release_b":"release_a");if(cJSON_IsTrue(release)){float x=i?bx:ax,y=i?by:ay;ok=normal_glyph(f,x,y,1,selected)&&ok;}}}
 cJSON_ArrayForEach(e,cJSON_GetObjectItemCaseSensitive(m,"regions")){SSPoint a,b;if(ss_region(m,ss_string(e,"id"),&a,&b)){ok=world_line(f,v,a,b,highlight(s,"regions",e)?5:1,(KitRenderColor){106,140,176,255})&&ok;}}
 const char *point_kinds[]={"nodes","supports","region_supports","connections","attachments"};
 for(int k=0;k<5;k++)cJSON_ArrayForEach(e,cJSON_GetObjectItemCaseSensitive(m,point_kinds[k])){SSPoint p;float x,y;if(!ss_anchor(m,point_kinds[k],e,&p)||!ss_view_project(v,p,&x,&y))continue;KitRenderColor c=highlight(s,point_kinds[k],e)?selected:k==1||k==2?support:steel;if(k==0){ok=box(f,x,y,highlight(s,"nodes",e)?8:5,c)&&ok;if(labels&&ss_view_contains(v,x,y))ok=ss_geometry_label(ctx,f,store,v,x+8,y-24,ss_string(e,"id"))&&ok;}
  else if(k==1||k==2){ok=line(f,x,y,x-10,y+15,2,c)&&line(f,x,y,x+10,y+15,2,c)&&line(f,x-14,y+15,x+14,y+15,2,c)&&ok;char dofs[48];ss_support_dofs(m,e,dofs);snprintf(label,sizeof(label),"%s [%s%s]",ss_string(e,"id"),dofs,cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(e,"edge_basis"))?" edge":"");if(labels&&ss_view_contains(v,x,y)){ok=ss_geometry_label(ctx,f,store,v,x+14,y+20,label)&&ok;}if(k==2){SSPoint a,b;if(ss_region(m,ss_string(e,"region"),&a,&b))ok=world_line(f,v,a,b,4,c)&&ok;}}
  else{ok=normal_glyph(f,x,y,-1,c)&&ok;snprintf(label,sizeof(label),"%s (%s)",ss_string(e,"id"),ss_string(e,"kind"));if(labels&&ss_view_contains(v,x,y))ok=ss_geometry_label(ctx,f,store,v,x+14,y-12,label)&&ok;}
 }
 cJSON_ArrayForEach(e,cJSON_GetObjectItemCaseSensitive(m,"loads")){SSPoint p;float x,y;if(!ss_anchor(m,"loads",e,&p)||!ss_view_project(v,p,&x,&y))continue;double fx,fy,normal,moment;ss_load_vector(m,e,&fx,&fy,&normal,&moment);const char *kind=ss_string(e,"kind");KitRenderColor color=highlight(s,"loads",e)?selected:load_color;
  bool distributed=!strcmp(kind,"uniform_local")||!strcmp(kind,"uniform_global")||!strcmp(kind,"edge_traction")||!strcmp(kind,"edge_line");
  if(distributed){SSPoint a,b;bool ends=false;if(!strcmp(kind,"edge_traction")||!strcmp(kind,"edge_line"))ends=ss_region(m,ss_string(e,"target"),&a,&b);else{const cJSON *member=ss_entity(m,"members",ss_string(e,"target"));ends=ss_node(m,ss_string(member,"node_a"),&a)&&ss_node(m,ss_string(member,"node_b"),&b);}if(ends)for(int i=0;i<3;i++){SSPoint q={a.x+(b.x-a.x)*(i+1)/4,a.y+(b.y-a.y)*(i+1)/4};float qx,qy;if(ss_view_project(v,q,&qx,&qy))ok=arrow(f,qx,qy,fx,fy,color)&&ok;}}
  else ok=arrow(f,x,y,fx,fy,color)&&ok;
  ok=normal_glyph(f,x,y,normal,color)&&ok;if(moment){ok=moment_glyph(f,x+20,y,moment,color)&&ok;if(labels&&ss_view_contains(v,x,y)){snprintf(label,sizeof(label),"%s moment %.4g N m",!strcmp(ss_string(m,"profile"),"plate_2d")?"Mx/My":"Mz",moment);ok=ss_geometry_label(ctx,f,store,v,x+34,y-42,label)&&ok;}}
  if(!strcmp(ss_string(m,"profile"),"plate_2d")&&(component(e,4)||component(e,5))&&ss_view_contains(v,x,y)){snprintf(label,sizeof(label),"Mx %.4g / My %.4g N m",component(e,4),component(e,5));ok=ss_geometry_label(ctx,f,store,v,x+20,y-24,label)&&ok;}
  if(!strcmp(kind,"pressure")){SSPoint q[4];const cJSON *panel=ss_entity(m,"panels",ss_string(e,"target"));if(ss_panel(m,panel,q)){double uv[4]={0,0,1,1};const cJSON *patch=cJSON_GetObjectItemCaseSensitive(e,"patch");if(cJSON_IsArray(patch)){if(cJSON_GetArraySize(patch)!=4)continue;bool valid=true;for(int j=0;j<4;j++){const cJSON *entry=cJSON_GetArrayItem(patch,j);if(!cJSON_IsNumber(entry)){valid=false;break;}uv[j]=entry->valuedouble;}if(!valid)continue;}SSPoint r[4];for(int j=0;j<4;j++){double u=j==0||j==3?uv[0]:uv[2],t=j<2?uv[1]:uv[3];r[j]=ss_panel_point(q,u,t);}for(int j=0;j<4;j++)ok=world_line(f,v,r[j],r[(j+1)%4],2,color)&&ok;}}
  if(labels){const char *units=!strcmp(kind,"edge_traction")||!strcmp(kind,"pressure")?"Pa":distributed?"N/m":"N";snprintf(label,sizeof(label),"%s: %s world (%.4g, %.4g, %.4g) %s",ss_string(e,"id"),kind,fx,fy,normal,units);ok=ss_geometry_label(ctx,f,store,v,x+12,y+42,label)&&ok;}
 }
 return ok&&store->valid;
}
