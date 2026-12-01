#include "scene.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
/* Degree<=3 stationary-root isolation on monotone intervals; evaluation in
 * long double and normalized coefficients avoids physical-unit scale choices. */
static long double value(const double *p,unsigned degree,long double t){long double y=p[degree];while(degree)y=y*t+p[--degree];return y;}
static unsigned roots(const double *input,unsigned degree,double *out){
 double p[5]={0},scale=0;for(unsigned i=0;i<=degree;i++)scale=fmax(scale,fabs(input[i]));if(!scale)return 0;for(unsigned i=0;i<=degree;i++)p[i]=input[i]/scale;while(degree&&p[degree]==0)degree--;if(!degree)return 0;
 if(degree==1){double t=-p[0]/p[1];if(t>=0&&t<=1){out[0]=t;return 1;}return 0;}
 double d[4],critical[4],bounds[6]={0};for(unsigned i=1;i<=degree;i++)d[i-1]=i*p[i];unsigned n=roots(d,degree-1,critical),count=0;for(unsigned i=0;i<n;i++)bounds[i+1]=critical[i];bounds[n+1]=1;
 for(unsigned i=0;i<n+2;i++)if(fabsl(value(p,degree,bounds[i]))<=1e-14L){if(count<4)out[count++]=bounds[i];}
 for(unsigned i=0;i<n+1;i++){long double lo=bounds[i],hi=bounds[i+1],a=value(p,degree,lo),b=value(p,degree,hi);if((a<0&&b>0)||(a>0&&b<0)){for(unsigned j=0;j<80;j++){long double mid=(lo+hi)/2,f=value(p,degree,mid);if((a<0&&f<0)||(a>0&&f>0)){lo=mid;a=f;}else hi=mid;}double t=(double)((lo+hi)/2);bool duplicate=false;for(unsigned j=0;j<count;j++)if(fabs(out[j]-t)<1e-13)duplicate=true;if(!duplicate&&count<4)out[count++]=t;}}
 for(unsigned i=0;i<count;i++)for(unsigned j=i+1;j<count;j++)if(out[j]<out[i]){double t=out[i];out[i]=out[j];out[j]=t;}return count;
}
static const CoreStructuralNode *node(const CoreStructuralModel *m,const char *id){for(size_t i=0;i<m->node_count;i++)if(!strcmp(m->nodes[i].id,id))return &m->nodes[i];return NULL;}
static const CoreStructuralNodeResult *result_node(const CoreStructuralFrameResult *r,const char *id){for(size_t i=0;i<r->node_count;i++)if(!strcmp(r->nodes[i].id,id))return &r->nodes[i];return NULL;}
bool ss_assessment_frame(const SSScene *s,SSSceneResult *r,CoreStructuralDiagnostic *d){
 if(!s->assessment.enabled)return true;SSAssessmentResult *a=&r->assessment;const SSAssessment *request=&s->assessment;const CoreStructuralNode *first=node(&r->model,request->reference[0]),*last=node(&r->model,request->reference[1]);double L=hypot(last->x_m-first->x_m,last->y_m-first->y_m),c=(last->x_m-first->x_m)/L,sn=(last->y_m-first->y_m)/L;
 for(unsigned i=0;i<2;i++){const CoreStructuralNodeResult *n=result_node(&r->result,request->reference[i]);if(!n)goto fail;a->reference_displacement[i]=-sn*n->ux_m+c*n->uy_m;snprintf(a->reference[i],48,"%s",request->reference[i]);}double delta=a->reference_displacement[1]-a->reference_displacement[0];bool selected=false;
 for(size_t i=0;i<request->count;i++){
  const CoreStructuralMember *m=&r->model.members[request->member[i]];const CoreStructuralNode *na=node(&r->model,m->node_a),*nb=node(&r->model,m->node_b);const CoreStructuralMemberResult *f=NULL;for(size_t j=0;j<r->result.member_count;j++)if(!strcmp(r->result.members[j].id,m->id))f=&r->result.members[j];if(!f)goto fail;
  double length=hypot(nb->x_m-na->x_m,nb->y_m-na->y_m),mc=(nb->x_m-na->x_m)/length,ms=(nb->y_m-na->y_m)/length,offset=((na->x_m-first->x_m)*c+(na->y_m-first->y_m)*sn)/L,normal[5],relative[5],derivative[4];
  for(unsigned j=0;j<5;j++){normal[j]=(sn*ms+c*mc)*f->transverse_displacement_coefficients_m[j]+(j<3?(-sn*mc+c*ms)*f->axial_displacement_coefficients_m[j]:0);relative[j]=normal[j];}relative[0]-=a->reference_displacement[0]+offset*delta;relative[1]-=length/L*delta;
  for(unsigned mode=0;mode<2;mode++){const double *p=mode?normal:relative;for(unsigned j=1;j<5;j++)derivative[j-1]=j*p[j];for(unsigned j=0;j<4;j++)if(!isfinite(derivative[j]))goto fail;double candidates[6]={0,1};unsigned count=2+roots(derivative,3,candidates+2);for(unsigned k=0;k<count;k++){double t=candidates[k],v=(double)value(p,4,t);if(!isfinite(v))goto fail;if(mode){a->absolute_maximum=fmax(a->absolute_maximum,fabs(v));continue;}if(!selected||fabs(v)>a->maximum){selected=true;a->maximum=fabs(v);a->signed_value=v;a->x=na->x_m+(nb->x_m-na->x_m)*t;a->y=na->y_m+(nb->y_m-na->y_m)*t;a->station=(offset+t*length/L)*L;a->reference_value=a->reference_displacement[0]+(offset+t*length/L)*delta;double u=(double)value(f->axial_displacement_coefficients_m,2,t),w=(double)value(f->transverse_displacement_coefficients_m,4,t);a->ux=mc*u-ms*w;a->uy=ms*u+mc*w;snprintf(a->entity,96,"%s",m->id);}}}
 }
 a->available=true;a->limit=request->limit;snprintf(a->id,48,"%s",request->id);return true;
 fail:d->status=CORE_STRUCTURAL_NUMERICAL_FAILURE;snprintf(d->message,sizeof(d->message),"Whole-span assessment refused missing/nonfinite recovered fields");return false;
}
