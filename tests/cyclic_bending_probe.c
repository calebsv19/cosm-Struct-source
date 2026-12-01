/* Nonuniform plastic-bending diagnostic through the public owner only. */
#include "../src/plastic_frame/document.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>

static CoreStructuralDiagnostic diagnostic;
static void require(bool ok){if(!ok){fprintf(stderr,"nonuniform: %s\n",diagnostic.message);exit(1);}}
static void array(const double *x,size_t n){printf("[");for(size_t i=0;i<n;i++)printf("%s%.17g",i?",":"",x[i]);printf("]");}
static CoreStructuralPlasticFrame *create(CoreStructuralPlasticFrameModel *m){CoreStructuralPlasticFrame *o=NULL;require(core_structural_plastic_frame_create(m,&o,&diagnostic)==CORE_STRUCTURAL_OK);return o;}
static void emit(const CoreStructuralPlasticFrameModel *m,const CoreStructuralPlasticFrameResult *r,unsigned phase,double factor,double external){
 unsigned n=(unsigned)m->members,F=(unsigned)m->fibers;double fx=0,fy=0,moment=0;
 for(unsigned i=0;i<=n;i++){double a=r->state.applied[3*i]+r->state.reaction[3*i],b=r->state.applied[3*i+1]+r->state.reaction[3*i+1];fx+=a;fy+=b;moment+=m->x_m[i]*b+r->state.applied[3*i+2]+r->state.reaction[3*i+2];}
 printf("{\"phase\":%u,\"factor\":%.17g,\"step\":%llu,\"elastic_j\":%.17g,\"hardening_j\":%.17g,\"dissipation_j\":%.17g,\"internal_work_j\":%.17g,\"external_trapezoid_j\":%.17g,\"balance\":[%.17g,%.17g,%.17g],\"residual_n\":%.17g,\"residual_nm\":%.17g,\"displacement\":",phase,factor,(unsigned long long)r->state.step,r->state.elastic_energy_j,r->state.hardening_energy_j,r->state.dissipation_j,r->state.internal_work_j,external,fx,fy,moment,r->state.residual_n,r->state.residual_nm);
 array(r->state.displacement,3*(n+1));printf(",\"support\":");array(r->state.reaction,3);printf(",\"samples\":[");
 for(unsigned j=0;j<=16;j++){
  double x=.5*j/16.;unsigned e=0;while(e+1<n&&x>=m->x_m[e+1])e++;double h=m->x_m[e+1]-m->x_m[e],t=(x-m->x_m[e])/h,t2=t*t,t3=t2*t;
  const double *a=r->state.displacement+3*e,*b=a+3;
  double v=(2*t3-3*t2+1)*a[1]+h*(t3-2*t2+t)*a[2]+(-2*t3+3*t2)*b[1]+h*(t3-t2)*b[2];
  double theta=(6*t2-6*t)*a[1]/h+(3*t2-4*t+1)*a[2]+(-6*t2+6*t)*b[1]/h+(3*t2-2*t)*b[2];
  double kappa=(12*t-6)*a[1]/(h*h)+(6*t-4)*a[2]/h+(-12*t+6)*b[1]/(h*h)+(6*t-2)*b[2]/h;
  double sample[]={(1-t)*a[0]+t*b[0],v,theta,kappa};if(j)printf(",");array(sample,4);
 }
 printf("],\"sections\":[");
 for(unsigned g=0;g<2*n;g++){
  double h=m->x_m[g/2+1]-m->x_m[g/2],x=m->x_m[g/2]+h*(.5+(g%2?1:-1)/sqrt(12.)),q=0;
  for(unsigned f=0;f<F;f++)q=fmax(q,r->state.material[g*F+f].accumulated_plastic_strain);
  printf("%s{\"x_m\":%.17g,\"curvature_per_m\":%.17g,\"moment_nm\":%.17g,\"axial_n\":%.17g,\"q_max\":%.17g}",g?",":"",x,r->state.curvature_per_m[g],r->state.moment_nm[g],r->state.axial_force_n[g],q);
 }
 printf("],\"one_sided_curvature\":[");
 for(unsigned e=0;e<n;e++){
  double h=m->x_m[e+1]-m->x_m[e];const double *a=r->state.displacement+3*e,*b=a+3;
  for(unsigned j=0;j<2;j++){double t=j,k=(12*t-6)*a[1]/(h*h)+(6*t-4)*a[2]/h+(-12*t+6)*b[1]/(h*h)+(6*t-2)*b[2]/h;printf("%s[%.17g,%.17g]",e||j?",":"",m->x_m[e+j],k);}
 }
 printf("],\"end_forces\":[");for(unsigned e=0;e<n;e++){if(e)printf(",");array(r->member_local_end[e],6);}printf("],\"points\":[");
 for(unsigned p=0;p<2*n*F;p++){const CoreStructuralUniaxialState *s=&r->state.material[p];double v[]={s->strain,s->plastic_strain,s->accumulated_plastic_strain,s->stress_pa};if(p)printf(",");array(v,4);}printf("]}");
}
typedef struct Cancel {unsigned calls,stop;} Cancel;
static bool cancel_at(void *ctx){Cancel *c=ctx;return c->calls++==c->stop;}
static unsigned cancellation_proof(CoreStructuralPlasticFrame *owner,unsigned n,double peak){
 CoreStructuralPlasticFrameTarget target={0};target.load[3*n+1]=-peak;
 CoreStructuralPlasticFrameResult checkpoint,expected;require(core_structural_plastic_frame_read(owner,&checkpoint,&diagnostic)==CORE_STRUCTURAL_OK);
 CoreStructuralPlasticFrame *copy=NULL;require(core_structural_plastic_frame_clone(owner,&copy,NULL,NULL,&diagnostic)==CORE_STRUCTURAL_OK);Cancel count={0,UINT_MAX};
 require(core_structural_plastic_frame_step(copy,checkpoint.state.step,&target,64,cancel_at,&count,&expected,&diagnostic)==CORE_STRUCTURAL_OK);core_structural_plastic_frame_destroy(copy);
 unsigned positions[]={0,1,count.calls/2,count.calls-1};require(count.calls>1);
 for(unsigned i=0;i<4;i++){
  copy=NULL;require(core_structural_plastic_frame_clone(owner,&copy,NULL,NULL,&diagnostic)==CORE_STRUCTURAL_OK);
  CoreStructuralPlasticFrameResult output,before,read;memset(&output,0x5a,sizeof(output));memcpy(&before,&output,sizeof(output));Cancel c={0,positions[i]};
  require(core_structural_plastic_frame_step(copy,checkpoint.state.step,&target,64,cancel_at,&c,&output,&diagnostic)==CORE_STRUCTURAL_CANCELLED);
  require(!memcmp(&before,&output,sizeof(output)));require(core_structural_plastic_frame_read(copy,&read,&diagnostic)==CORE_STRUCTURAL_OK);require(!memcmp(&read,&checkpoint,sizeof(read)));
  require(core_structural_plastic_frame_step(copy,checkpoint.state.step,&target,64,NULL,NULL,&output,&diagnostic)==CORE_STRUCTURAL_OK);require(!memcmp(&output,&expected,sizeof(output)));core_structural_plastic_frame_destroy(copy);
 }
 return 4;
}
int main(int argc,char **argv){
 if(argc!=5)return 2;unsigned path=(unsigned)strtoul(argv[1],NULL,10),mesh=(unsigned)strtoul(argv[2],NULL,10),section=(unsigned)strtoul(argv[3],NULL,10),inc=(unsigned)strtoul(argv[4],NULL,10);
 if(path>3||mesh>3||section>3||(inc!=1&&inc!=2&&inc!=6))return 2;
 const double levels[4][9]={{0,1,0,-1,0,1,0},{0,1,0,1,0,1,0},{0,1,0,-1,0,1,0,-1,0},{0,1,.4,-.6,.25,-1,0,.75,0}};unsigned phases=path<2?7:9;
 unsigned n=mesh==0?2:mesh==1?4:8,F=section==0?4:section==1?8:16;
 CoreStructuralPlasticFrameModel m={0};m.nodes=n+1;m.members=n;m.fibers=F;m.fixed[0]=m.fixed[1]=m.fixed[2]=true;
 double graded[]={0,.005,.015,.03,.05,.075,.10,.14,.5},mass=0,peak=path==0?1000:2200;
 for(unsigned i=0;i<=n;i++)m.x_m[i]=mesh==3?graded[i]:.5*i/n;
 SSPlasticFrameDocument doc={0};cJSON *member=cJSON_CreateObject();cJSON_AddStringToObject(member,"section_integration","composite_lobatto16");require(ss_pf_section_decode(member,&doc,0,.05,.02));cJSON_Delete(member);
 for(unsigned e=0;e<n;e++){
  m.member[e].node_a=e;m.member[e].node_b=e+1;
  for(unsigned f=0;f<F;f++){
   double y=section==3?doc.model.member[0].fiber_y_m[f]:.02*((f+.5)/F-.5),area=section==3?doc.model.member[0].fiber_area_m2[f]:.001/F;
   m.member[e].fiber_y_m[f]=y;m.member[e].fiber_area_m2[f]=area;m.member[e].material[f]=(CoreStructuralUniaxialMaterial){2e11,2.5e8,2e10};mass+=7850*area*(m.x_m[e+1]-m.x_m[e]);
  }
 }
 CoreStructuralPlasticFrame *owner=create(&m),*shadow=NULL;CoreStructuralPlasticFrameResult r;require(core_structural_plastic_frame_read(owner,&r,&diagnostic)==CORE_STRUCTURAL_OK);
 double external=0;unsigned rollback=0,clone_checks=0;
 printf("{\"physical_mass_kg\":%.17g,\"frames\":[",mass);emit(&m,&r,0,0,0);
 for(unsigned leg=1;leg<phases;leg++){
  for(unsigned j=1;j<=inc;j++){
   double factor=levels[path][leg-1]+(levels[path][leg]-levels[path][leg-1])*j/inc;CoreStructuralPlasticFrameTarget t={0};t.load[3*n+1]=peak*factor;CoreStructuralPlasticFrameResult next;
   if(core_structural_plastic_frame_step(owner,r.state.step,&t,64,NULL,NULL,&next,&diagnostic)!=CORE_STRUCTURAL_OK){fprintf(stderr,"cyclic p%u m%u s%u i%u leg%u: %s\n",path,mesh,section,inc,leg,diagnostic.message);return 1;}
   if(shadow){CoreStructuralPlasticFrameResult replay;require(core_structural_plastic_frame_step(shadow,r.state.step,&t,64,NULL,NULL,&replay,&diagnostic)==CORE_STRUCTURAL_OK);require(!memcmp(&next,&replay,sizeof(next)));clone_checks++;}
   external+=.5*(r.state.applied[3*n+1]+t.load[3*n+1])*(next.state.displacement[3*n+1]-r.state.displacement[3*n+1]);r=next;
  }
  printf(",");emit(&m,&r,leg,levels[path][leg],external);
  if(path==2&&mesh==3&&section==3&&inc==6){
   if(leg==1)rollback=cancellation_proof(owner,n,peak);
   if(leg==3)require(core_structural_plastic_frame_clone(owner,&shadow,NULL,NULL,&diagnostic)==CORE_STRUCTURAL_OK);
  }
 }
 printf("],\"rollback_positions\":%u,\"clone_replay_checks\":%u}\n",rollback,clone_checks);core_structural_plastic_frame_destroy(shadow);core_structural_plastic_frame_destroy(owner);return 0;
}
