/* Nonuniform plastic-bending diagnostic through the public owner only. */
#include "../src/plastic_frame/document.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
int main(int argc,char **argv){
 if(argc!=5)return 2;bool plastic=!strcmp(argv[1],"plastic");if(!plastic&&strcmp(argv[1],"elastic"))return 2;
 unsigned n=8,F=16,inc=(unsigned)strtoul(argv[4],NULL,10);
 if((strcmp(argv[2],"uniform")&&strcmp(argv[2],"graded"))||(strcmp(argv[3],"midpoint16")&&strcmp(argv[3],"composite_lobatto16"))||(inc!=1&&inc!=4&&inc!=8))return 2;
 CoreStructuralPlasticFrameModel m={0};m.nodes=n+1;m.members=n;m.fibers=F;m.fixed[0]=m.fixed[1]=m.fixed[2]=true;
 double inertia=0,ymax=0,mass=0;
 double graded[]={0,.005,.015,.03,.05,.075,.10,.14,.5};
 for(unsigned i=0;i<=n;i++)m.x_m[i]=!strcmp(argv[2],"graded")?graded[i]:.5*i/n;
 for(unsigned e=0;e<n;e++){
  m.member[e].node_a=e;m.member[e].node_b=e+1;
  SSPlasticFrameDocument doc={0};cJSON *member=cJSON_CreateObject();cJSON_AddStringToObject(member,"section_integration",argv[3]);require(ss_pf_section_decode(member,&doc,0,.05,.02));cJSON_Delete(member);
  for(unsigned f=0;f<F;f++){
   double y=doc.model.member[0].fiber_y_m[f],area=doc.model.member[0].fiber_area_m2[f];m.member[e].fiber_y_m[f]=y;m.member[e].fiber_area_m2[f]=area;
   m.member[e].material[f]=(CoreStructuralUniaxialMaterial){2e11,2.5e8,2e10};mass+=7850*area*(m.x_m[e+1]-m.x_m[e]);
   if(e==0){inertia+=area*y*y;ymax=fmax(ymax,fabs(y));}
  }
 }
 CoreStructuralPlasticFrame *o=create(&m);CoreStructuralPlasticFrameResult r;
 require(core_structural_plastic_frame_read(o,&r,&diagnostic)==CORE_STRUCTURAL_OK);
 double levels[]={0,.65,.85,1,.5,0},peak=plastic?2200:1000,external=0;
 printf("{\"fiber_y_m\":");array(m.member[0].fiber_y_m,F);printf(",\"fiber_area_m2\":");array(m.member[0].fiber_area_m2,F);printf(",\"case\":\"%s\",\"members\":%u,\"fibers\":%u,\"increments\":%u,\"physical_mass_kg\":%.17g,\"frames\":[",argv[1],n,F,inc,mass);emit(&m,&r,0,0,0);
 for(unsigned leg=1;leg<6;leg++){
  for(unsigned j=1;j<=inc;j++){
   double factor=levels[leg-1]+(levels[leg]-levels[leg-1])*j/inc;CoreStructuralPlasticFrameTarget t={0};t.load[3*n+1]=peak*factor;CoreStructuralPlasticFrameResult next;
   if(core_structural_plastic_frame_step(o,r.state.step,&t,64,NULL,NULL,&next,&diagnostic)!=CORE_STRUCTURAL_OK){fprintf(stderr,"case%s n%u f%u i%u phase%u: %s\n",argv[1],n,F,inc,leg,diagnostic.message);core_structural_plastic_frame_destroy(o);return 1;}
   external+=.5*(r.state.applied[3*n+1]+t.load[3*n+1])*(next.state.displacement[3*n+1]-r.state.displacement[3*n+1]);r=next;
  }
  printf(",");emit(&m,&r,leg,levels[leg],external);
 }
 core_structural_plastic_frame_destroy(o);
 /* Bracket the first sampled-section yield from a fresh, independent history.
  * These are measured before/after states, not a root-load failure criterion. */
 o=create(&m);double first_x=m.x_m[1]*(.5-1/sqrt(12.)),onset=2.5e8*inertia/ymax/(.5-first_x),q[2]={0};r=(CoreStructuralPlasticFrameResult){0};
 for(unsigned j=0;j<2;j++){
  CoreStructuralPlasticFrameTarget t={0};t.load[3*n+1]=onset*(j?1.0001:.9999);
  require(core_structural_plastic_frame_step(o,r.state.step,&t,64,NULL,NULL,&r,&diagnostic)==CORE_STRUCTURAL_OK);
  for(unsigned p=0;p<2*n*F;p++)q[j]=fmax(q[j],r.state.material[p].accumulated_plastic_strain);
 }
 printf("],\"sampled_onset\":{\"low_force_n\":%.17g,\"high_force_n\":%.17g,\"low_q\":%.17g,\"high_q\":%.17g}}\n",onset*.9999,onset*1.0001,q[0],q[1]);core_structural_plastic_frame_destroy(o);return 0;
}
