#include "document.h"
#include <math.h>
/* Bounds of exactly the polyline the viewport draws, including reference shape. */
void ss_pf_projection_bounds(const CoreStructuralPlasticFrameModel *m,const CoreStructuralFiberBeamResult *r,double mag,double bounds[4]){
 double xmin=m->x_m[0],xmax=xmin,ymin=m->y_m[0],ymax=ymin;
 for(size_t e=0;e<m->members;e++){
  size_t a=m->member[e].node_a,b=m->member[e].node_b;double dx=m->x_m[b]-m->x_m[a],dy=m->y_m[b]-m->y_m[a],L=hypot(dx,dy),c=dx/L,s=dy/L,u[6]={0};
  for(unsigned end=0;end<2;end++){size_t n=end?b:a;u[3*end]=c*r->displacement[3*n]+s*r->displacement[3*n+1];u[3*end+1]=-s*r->displacement[3*n]+c*r->displacement[3*n+1];size_t rotation=3*n+2;for(size_t k=0;k<m->joints;k++)if(m->joint[k].member==e&&m->joint[k].end==end)rotation=3*(m->nodes+k)+2;u[3*end+2]=r->displacement[rotation];xmin=fmin(xmin,m->x_m[n]);xmax=fmax(xmax,m->x_m[n]);ymin=fmin(ymin,m->y_m[n]);ymax=fmax(ymax,m->y_m[n]);}
  for(unsigned j=0;j<=40;j++){double t=j/40.,axial=(1-t)*u[0]+t*u[3],v=(1-3*t*t+2*t*t*t)*u[1]+L*(t-2*t*t+t*t*t)*u[2]+(3*t*t-2*t*t*t)*u[4]+L*(-t*t+t*t*t)*u[5],x=m->x_m[a]+dx*t+mag*(c*axial-s*v),y=m->y_m[a]+dy*t+mag*(s*axial+c*v);if(m->corotational)ss_pf_geometry_point(m,r,e,t,&x,&y);xmin=fmin(xmin,x);xmax=fmax(xmax,x);ymin=fmin(ymin,y);ymax=fmax(ymax,y);}
 }
 double width=fmax(.1,xmax-xmin),height=fmax(.1,ymax-ymin);bounds[0]=(xmin+xmax-width)/2;bounds[1]=(ymin+ymax-height)/2;bounds[2]=width;bounds[3]=height;
}
