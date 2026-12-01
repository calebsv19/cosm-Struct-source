#include "scene.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
bool ss_assessment_surface(const SSScene *s,SSSceneResult *r,CoreStructuralDiagnostic *d){
 if(!s->assessment.enabled)return true;const SSAssessment *request=&s->assessment;SSAssessmentResult *a=&r->assessment;const CoreStructuralPlateResult *p=&r->plate;double x[3],y[3],z[3];
 for(unsigned i=0;i<3;i++){const CoreStructuralNode *n=NULL;for(size_t j=0;j<r->model.node_count;j++)if(!strcmp(r->model.nodes[j].id,request->reference[i]))n=&r->model.nodes[j];if(!n)goto fail;x[i]=n->x_m;y[i]=n->y_m;bool found=false;for(size_t j=0;j<p->mesh.node_count;j++)if(fabs(p->mesh.nodes[j].x_m-x[i])<1e-12&&fabs(p->mesh.nodes[j].y_m-y[i])<1e-12){z[i]=p->nodes[j].w_m;found=true;}if(!found)goto fail;a->reference_displacement[i]=z[i];snprintf(a->reference[i],48,"%s",request->reference[i]);}
 double det=(x[1]-x[0])*(y[2]-y[0])-(x[2]-x[0])*(y[1]-y[0]);if(!isfinite(det)||det==0)goto fail;double bx=((z[1]-z[0])*(y[2]-y[0])-(z[2]-z[0])*(y[1]-y[0]))/det,by=((x[1]-x[0])*(z[2]-z[0])-(x[2]-x[0])*(z[1]-z[0]))/det;
 double xmin=s->origin_x+request->bounds[0]*s->width,ymin=s->origin_y+request->bounds[1]*s->depth,xmax=s->origin_x+request->bounds[2]*s->width,ymax=s->origin_y+request->bounds[3]*s->depth;bool selected=false;
 for(size_t i=0;i<p->mesh.cell_count;i++){
  const CoreStructuralMeshCell *cell=&p->mesh.cells[i];const CoreStructuralMeshNode *lo=&p->mesh.nodes[cell->nodes[0]],*hi=&p->mesh.nodes[cell->nodes[2]];double xx[2]={fmax(xmin,lo->x_m),fmin(xmax,hi->x_m)},yy[2]={fmax(ymin,lo->y_m),fmin(ymax,hi->y_m)};if(xx[0]>xx[1]||yy[0]>yy[1])continue;
  for(unsigned j=0;j<4;j++){double px=xx[j%2],py=yy[j/2],u=(px-lo->x_m)/(hi->x_m-lo->x_m),v=(py-lo->y_m)/(hi->y_m-lo->y_m),w=(1-u)*(1-v)*p->nodes[cell->nodes[0]].w_m+u*(1-v)*p->nodes[cell->nodes[1]].w_m+u*v*p->nodes[cell->nodes[2]].w_m+(1-u)*v*p->nodes[cell->nodes[3]].w_m,reference=z[0]+bx*(px-x[0])+by*(py-y[0]),relative=w-reference;if(!isfinite(relative))goto fail;a->absolute_maximum=fmax(a->absolute_maximum,fabs(w));if(!selected||fabs(relative)>a->maximum){selected=true;a->maximum=fabs(relative);a->signed_value=relative;a->x=px;a->y=py;a->reference_value=reference;a->w=w;snprintf(a->entity,96,"%s",cell->id);}}
 }
 if(!selected)goto fail;a->available=a->surface=true;a->limit=request->limit;snprintf(a->id,48,"%s",request->id);return true;
 fail:d->status=CORE_STRUCTURAL_NUMERICAL_FAILURE;snprintf(d->message,sizeof(d->message),"Surface assessment refused missing/nonfinite reference or recovered fields");return false;
}
