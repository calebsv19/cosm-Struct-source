#include "../src/scene_lab/scene.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"FAIL %d %s\n",__LINE__,#x);exit(1);}}while(0)
static void near(double a,double b,double tolerance){CHECK(fabs(a-b)<=tolerance+1e-10*fabs(b));}
int main(int argc,char **argv){CHECK(argc==3);SSScene *s=calloc(1,sizeof(*s));SSSceneResult *r=calloc(1,sizeof(*r));CHECK(s&&r);CoreStructuralDiagnostic d={0};cJSON *root=ss_scene_read(argv[1],s,&d);CHECK(root&&s->assessment.enabled);CHECK(ss_scene_solve(s,10000,.37,r,&d));double original=r->assessment.maximum;
 for(size_t i=0;i<r->result.node_count;i++)for(size_t j=0;j<r->model.node_count;j++)if(!strcmp(r->result.nodes[i].id,r->model.nodes[j].id))r->result.nodes[i].uy_m+=.01+.002*r->model.nodes[j].x_m;
 for(size_t i=0;i<r->result.member_count;i++)for(size_t j=0;j<r->model.member_count;j++)if(!strcmp(r->result.members[i].id,r->model.members[j].id)){double a=0,b=0;for(size_t n=0;n<r->model.node_count;n++){if(!strcmp(r->model.nodes[n].id,r->model.members[j].node_a))a=r->model.nodes[n].x_m;if(!strcmp(r->model.nodes[n].id,r->model.members[j].node_b))b=r->model.nodes[n].x_m;}r->result.members[i].transverse_displacement_coefficients_m[0]+=.01+.002*a;r->result.members[i].transverse_displacement_coefficients_m[1]+=.002*(b-a);}
 memset(&r->assessment,0,sizeof(r->assessment));CHECK(ss_assessment_frame(s,r,&d));near(r->assessment.maximum,original,1e-12);near(r->assessment.reference_displacement[0],.01,1e-12);near(r->assessment.reference_displacement[1],.026,1e-12);
 /* Exact quartic bubbles, flat stationary maximum, unit-scale extremes and
  * rotated global coordinates exercise roots independently of a solve. */
 s->assessment.count=1;s->assessment.member[0]=0;snprintf(s->assessment.reference[0],48,"%s",r->model.members[0].node_a);snprintf(s->assessment.reference[1],48,"%s",r->model.members[0].node_b);s->assessment.limit=.002;
 for(size_t n=0;n<r->result.node_count;n++)r->result.nodes[n].ux_m=r->result.nodes[n].uy_m=0;
 for(unsigned mode=0;mode<3;mode++)for(unsigned j=0;j<3;j++){
  double amplitude=(double[]){.005,1e-200,1e200}[j];CoreStructuralMemberResult *m=&r->result.members[0];memset(m->axial_displacement_coefficients_m,0,sizeof(m->axial_displacement_coefficients_m));double *p=m->transverse_displacement_coefficients_m;memset(p,0,5*sizeof(double));if(mode==1){p[1]=8*amplitude;p[2]=-24*amplitude;p[3]=32*amplitude;p[4]=-16*amplitude;}else{p[2]=-16*amplitude;p[3]=32*amplitude;p[4]=-16*amplitude;}
  if(mode==2){for(size_t n=0;n<r->model.node_count;n++)if(!strcmp(r->model.nodes[n].id,s->assessment.reference[1])){r->model.nodes[n].x_m=1.2;r->model.nodes[n].y_m=1.6;}}
  memset(&r->assessment,0,sizeof(r->assessment));CHECK(ss_assessment_frame(s,r,&d));near(r->assessment.maximum,amplitude,amplitude*1e-10);near(r->assessment.station,1,1e-7);CHECK((r->assessment.signed_value>0)==(mode==1));
 }
 /* Deterministic mixed quartics: dense power-basis reference independently
  * checks every reported maximum against the complete interval. */
 unsigned seed=1234567;
 for(unsigned trial=0;trial<200;trial++){
  double *p=r->result.members[0].transverse_displacement_coefficients_m;p[0]=0;p[1]=0;
  for(unsigned j=2;j<5;j++){seed=1664525u*seed+1013904223u;p[j]=((int)(seed%2001)-1000)*1e-5;p[1]-=p[j];}
  memset(&r->assessment,0,sizeof(r->assessment));CHECK(ss_assessment_frame(s,r,&d));double peak=0;
  for(unsigned k=0;k<=2000;k++){double t=k/2000.,v=p[1]*t+p[2]*t*t+p[3]*t*t*t+p[4]*t*t*t*t;peak=fmax(peak,fabs(v));}
  CHECK(r->assessment.maximum>=peak-1e-14);CHECK(r->assessment.maximum-peak<1e-7);
 }
 cJSON_Delete(root);root=ss_scene_read(argv[2],s,&d);CHECK(root&&s->surface&&s->assessment.enabled);CHECK(ss_surface_solve(s,200,.5,.5,r,&d));double bounds[4]={.2,.3,.7,.8};memcpy(s->assessment.bounds,bounds,sizeof(bounds));
 for(unsigned mode=0;mode<2;mode++){
  for(size_t n=0;n<r->plate.mesh.node_count;n++){double u=r->plate.mesh.nodes[n].x_m/s->width,v=r->plate.mesh.nodes[n].y_m/s->depth;r->plate.nodes[n].w_m=.01+.002*u+.003*v+(mode?.004*u*v:0);}
  memset(&r->assessment,0,sizeof(r->assessment));CHECK(ss_assessment_surface(s,r,&d));near(r->assessment.maximum,mode?.004*.7*.8:0,1e-12);near(r->assessment.absolute_maximum,.01+.002*.7+.003*.8+(mode?.004*.7*.8:0),1e-12);
  if(mode){near(r->assessment.x,.7*s->width,1e-12);near(r->assessment.y,.8*s->depth,1e-12);near(r->assessment.reference_value,.01+.002*.7+.003*.8,1e-12);}
 }
 cJSON_Delete(root);free(s);free(r);printf("PASS serviceability field/reference checks=%u\n",checks);return 0;}
