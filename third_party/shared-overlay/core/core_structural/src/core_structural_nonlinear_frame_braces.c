#include "core_structural_nonlinear_frame_internal.h"
#include <math.h>
void sn_brace_states(const CoreStructuralNonlinearFrame *o,const double *q,unsigned char *state){
 double u[CORE_STRUCTURAL_LOADED_FULL];const CoreStructuralModel *m=o->work.model;sn_expand(o->work.view,q,u);
 for(size_t i=0;i<o->work.view->coordinates;i++)u[i]+=o->loaded->equilibrium.displacement[i];
 for(size_t e=0;e<m->member_count;e++)if(o->loaded->brace[e]){
  const CoreStructuralMember *v=&m->members[e];size_t a=(size_t)cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node_a),b=(size_t)cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node_b);
  double rx=m->nodes[b].x_m-m->nodes[a].x_m,ry=m->nodes[b].y_m-m->nodes[a].y_m,L=hypot(rx,ry),dx=u[3*o->work.node[b]]-u[3*o->work.node[a]],dy=u[3*o->work.node[b]+1]-u[3*o->work.node[a]+1];
  double ext=(2*(rx*dx+ry*dy)+dx*dx+dy*dy)/(hypot(rx+dx,ry+dy)+L);state[e]=ext>o->loaded->slack[e]?2:1;
 }
}
