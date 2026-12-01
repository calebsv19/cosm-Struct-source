#include "entities.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
const cJSON *ss_entity(const cJSON *m,const char *kind,const char *id){const cJSON *v=NULL;cJSON_ArrayForEach(v,cJSON_GetObjectItemCaseSensitive(m,kind))if(!strcmp(ss_string(v,"id"),id))return v;return NULL;}
bool ss_node(const cJSON *m,const char *id,SSPoint *p){const cJSON *n=ss_entity(m,"nodes",id),*x=cJSON_GetObjectItemCaseSensitive(n,"x_m"),*y=cJSON_GetObjectItemCaseSensitive(n,"y_m");if(!cJSON_IsNumber(x)||!cJSON_IsNumber(y))return false;p->x=x->valuedouble;p->y=y->valuedouble;return isfinite(p->x)&&isfinite(p->y);}
SSPoint ss_panel_point(const SSPoint p[4],double u,double v){double w[4]={(1-u)*(1-v),u*(1-v),u*v,(1-u)*v};SSPoint out={0};for(int i=0;i<4;i++){out.x+=w[i]*p[i].x;out.y+=w[i]*p[i].y;}return out;}
bool ss_panel(const cJSON *m,const cJSON *panel,SSPoint p[4]){const cJSON *nodes=cJSON_GetObjectItemCaseSensitive(panel,"nodes");for(int i=0;i<4;i++){const cJSON *id=cJSON_GetArrayItem(nodes,i);if(!cJSON_IsString(id)||!ss_node(m,id->valuestring,&p[i]))return false;}return true;}
bool ss_region(const cJSON *m,const char *id,SSPoint *a,SSPoint *b){const cJSON *r=ss_entity(m,"regions",id),*edge=cJSON_GetObjectItemCaseSensitive(r,"edge"),*start=cJSON_GetObjectItemCaseSensitive(r,"start"),*end=cJSON_GetObjectItemCaseSensitive(r,"end");SSPoint p[4];if(!cJSON_IsNumber(edge)||!cJSON_IsNumber(start)||!cJSON_IsNumber(end)||!ss_panel(m,ss_entity(m,"panels",ss_string(r,"panel")),p))return false;int i=edge->valueint;if(i<0||i>3)return false;int j=(i+1)%4;*a=(SSPoint){p[i].x+(p[j].x-p[i].x)*start->valuedouble,p[i].y+(p[j].y-p[i].y)*start->valuedouble};*b=(SSPoint){p[i].x+(p[j].x-p[i].x)*end->valuedouble,p[i].y+(p[j].y-p[i].y)*end->valuedouble};return true;}
bool ss_anchor(const cJSON *m,const char *kind,const cJSON *e,SSPoint *p){
 SSPoint a,b,q[4];if(!strcmp(kind,"nodes"))return ss_node(m,ss_string(e,"id"),p);
 if(!strcmp(kind,"supports"))return ss_node(m,ss_string(e,"node"),p);
 if(!strcmp(kind,"connections"))return ss_node(m,ss_string(e,"node_a"),p);
 if(!strcmp(kind,"panels")){if(!ss_panel(m,e,q))return false;*p=(SSPoint){0,0};for(int i=0;i<4;i++){p->x+=q[i].x/4;p->y+=q[i].y/4;}return true;}
 if(!strcmp(kind,"members")){if(!ss_node(m,ss_string(e,"node_a"),&a)||!ss_node(m,ss_string(e,"node_b"),&b))return false;*p=(SSPoint){a.x+(b.x-a.x)*.5,a.y+(b.y-a.y)*.5};return true;}
 if(!strcmp(kind,"regions")||!strcmp(kind,"region_supports")||!strcmp(kind,"attachments")){const char *id=!strcmp(kind,"regions")?ss_string(e,"id"):ss_string(e,!strcmp(kind,"attachments")?"region_a":"region");if(!ss_region(m,id,&a,&b))return false;*p=(SSPoint){a.x+(b.x-a.x)*.5,a.y+(b.y-a.y)*.5};return true;}
 if(!strcmp(kind,"loads")){const char *target=ss_string(e,"target"),*type=ss_string(e,"kind");if(!strcmp(type,"nodal"))return ss_node(m,target,p);if(!strcmp(type,"uniform_local")||!strcmp(type,"uniform_global"))return ss_anchor(m,"members",ss_entity(m,"members",target),p);if(!strcmp(type,"pressure")){const cJSON *panel=ss_entity(m,"panels",target),*patch=cJSON_GetObjectItemCaseSensitive(e,"patch");if(!ss_panel(m,panel,q))return false;double u=.5,t=.5;if(cJSON_IsArray(patch)){if(cJSON_GetArraySize(patch)!=4)return false;for(int i=0;i<4;i++)if(!cJSON_IsNumber(cJSON_GetArrayItem(patch,i)))return false;u=(cJSON_GetArrayItem(patch,0)->valuedouble+cJSON_GetArrayItem(patch,2)->valuedouble)*.5;t=(cJSON_GetArrayItem(patch,1)->valuedouble+cJSON_GetArrayItem(patch,3)->valuedouble)*.5;}*p=ss_panel_point(q,u,t);return true;}if(ss_region(m,target,&a,&b)){*p=(SSPoint){a.x+(b.x-a.x)*.5,a.y+(b.y-a.y)*.5};return true;}}

 return false;
}
void ss_selection_reconcile(SSSelection *s,const cJSON *m){if(s->id[0]&&!ss_entity(m,s->kind,s->id))memset(s,0,sizeof(*s));}
typedef struct Candidate {double distance;unsigned priority;const char *kind,*id;} Candidate;
static int compare(const void *ap,const void *bp){const Candidate *a=ap,*b=bp;if(a->priority!=b->priority)return a->priority<b->priority?-1:1;if(a->distance!=b->distance)return a->distance<b->distance?-1:1;int k=strcmp(a->kind,b->kind);return k?k:strcmp(a->id,b->id);}
static double segment(float x,float y,float ax,float ay,float bx,float by){double dx=bx-ax,dy=by-ay,l=dx*dx+dy*dy,t=l?((x-ax)*dx+(y-ay)*dy)/l:0;t=fmax(0,fmin(1,t));return hypot(x-ax-t*dx,y-ay-t*dy);}
static bool clip_segment(const SSView *v,float *ax,float *ay,float *bx,float *by){double dx=*bx-*ax,dy=*by-*ay,t0=0,t1=1,p[4]={-dx,dx,-dy,dy},q[4]={*ax-v->x,v->x+v->width-*ax,*ay-v->y,v->y+v->height-*ay};for(int i=0;i<4;i++){if(p[i]==0){if(q[i]<0)return false;}else{double t=q[i]/p[i];if(p[i]<0){if(t>t1)return false;t0=fmax(t0,t);}else{if(t<t0)return false;t1=fmin(t1,t);}}}float x=*ax,y=*ay;*ax=x+(float)(t0*dx);*ay=y+(float)(t0*dy);*bx=x+(float)(t1*dx);*by=y+(float)(t1*dy);return true;}
bool ss_pick(const SSView *v,const cJSON *m,float x,float y,unsigned cycle,SSSelection *out){
 if(!v->ready||!ss_view_contains(v,x,y))return false;
 Candidate c[2048];size_t count=0;const char *kinds[]={"nodes","members","panels","connections","supports","regions","region_supports","attachments","loads"};
 for(unsigned k=0;k<9;k++){const cJSON *e=NULL;cJSON_ArrayForEach(e,cJSON_GetObjectItemCaseSensitive(m,kinds[k])){SSPoint p;float px,py;double d=INFINITY;unsigned priority=0;
  if(ss_anchor(m,kinds[k],e,&p)&&ss_view_project(v,p,&px,&py)&&ss_view_contains(v,px,py))d=hypot(x-px,y-py);
  if(k==1){SSPoint a,b;float ax,ay,bx,by;if(ss_node(m,ss_string(e,"node_a"),&a)&&ss_node(m,ss_string(e,"node_b"),&b)&&ss_view_project(v,a,&ax,&ay)&&ss_view_project(v,b,&bx,&by)&&clip_segment(v,&ax,&ay,&bx,&by))d=segment(x,y,ax,ay,bx,by);priority=1;}
  if(k==2){SSPoint q[4];float qx[4],qy[4];bool valid=ss_panel(m,e,q),inside=false;for(int i=0;i<4&&valid;i++)valid=ss_view_project(v,q[i],&qx[i],&qy[i]);if(valid){for(int i=0,j=3;i<4;j=i++)if((qy[i]>y)!=(qy[j]>y)&&x<(qx[j]-qx[i])*(y-qy[i])/(qy[j]-qy[i])+qx[i])inside=!inside;if(inside)d=0;}priority=2;}
  if((k==5||k==6)&&d>12){SSPoint a,b;float ax,ay,bx,by;const char *region=k==5?ss_string(e,"id"):ss_string(e,"region");if(ss_region(m,region,&a,&b)&&ss_view_project(v,a,&ax,&ay)&&ss_view_project(v,b,&bx,&by)&&clip_segment(v,&ax,&ay,&bx,&by)){d=segment(x,y,ax,ay,bx,by);priority=1;}}
  if(d<=12&&count<2048)c[count++]=(Candidate){d,priority,kinds[k],ss_string(e,"id")};
 }}
 if(!count){memset(out,0,sizeof(*out));return false;}qsort(c,count,sizeof(*c),compare);const Candidate *picked=&c[cycle%count];snprintf(out->kind,sizeof(out->kind),"%s",picked->kind);snprintf(out->id,sizeof(out->id),"%s",picked->id);out->overlap=(unsigned)count;out->point=0;return true;
}
