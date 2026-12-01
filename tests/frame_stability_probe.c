/* Public-owner acceptance plus explicitly isolated test-only candidate spectrum.
 * No production state is modified through the private evaluator. */
#include "core_structural_plastic_frame_internal.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static CoreStructuralDiagnostic diagnostic;
static void require(bool ok) {
 if(!ok){fprintf(stderr,"stability probe: %s\n",diagnostic.message);exit(1);}
}
static CoreStructuralPlasticFrameModel model(unsigned n,unsigned fibers,const char *support) {
 CoreStructuralPlasticFrameModel m={0};m.nodes=n+1;m.members=n;m.fibers=fibers;
 m.corotational=true;m.maximum_chord_rotation_rad=.75;
 m.fixed[0]=m.fixed[1]=true;m.fixed[2]=!strcmp(support,"cantilever");
 if(!strcmp(support,"pinned"))m.fixed[3*n+1]=true;
 if(!strcmp(support,"free"))m.fixed[0]=m.fixed[1]=false;
 for(unsigned i=0;i<=n;i++)m.x_m[i]=2.*i/n;
 for(unsigned e=0;e<n;e++){
  m.member[e].node_a=e;m.member[e].node_b=e+1;
  for(unsigned f=0;f<fibers;f++){
   m.member[e].fiber_y_m[f]=.02*((f+.5)/fibers-.5);
   m.member[e].fiber_area_m2[f]=.05*.02/fibers;
   m.member[e].material[f]=(CoreStructuralUniaxialMaterial){2e11,1e9,5e9};
  }
 }
 return m;
}
static CoreStructuralPlasticFrame *create(CoreStructuralPlasticFrameModel *m) {
 CoreStructuralPlasticFrame *o=NULL;
 require(core_structural_plastic_frame_create(m,&o,&diagnostic)==CORE_STRUCTURAL_OK);return o;
}
static void array(const double *v,size_t n){printf("[");for(size_t i=0;i<n;i++)printf("%s%.17g",i?",":"",v[i]);printf("]");}
static CoreStructuralFrameStability candidate(CoreStructuralPlasticFrame *o,double P,double K[27][27]) {
 CsFiberWork w={0};CoreStructuralPlasticFrameTarget t={0};
 for(size_t p=0;p<2*o->model.members*o->model.fibers;p++)w.points[p]=o->points[p];
 for(size_t i=0;i<o->model.nodes;i++)w.result.displacement[3*i]=-P*o->model.x_m[i]/2e8;
 require(cs_corotational_evaluate(&o->model,&t,&w,NULL,&diagnostic)==CORE_STRUCTURAL_OK);
 CoreStructuralFrameStability st;cs_frame_stability(&o->model,w.stiffness,&st);
 if(K)memcpy(K,w.stiffness,sizeof(w.stiffness));return st;
}
static void refusal(CoreStructuralPlasticFrame *o,CoreStructuralPlasticFrameTarget *t,size_t iterations,const char *label) {
 CoreStructuralPlasticFrameResult before,after,out,sentinel;
 require(core_structural_plastic_frame_read(o,&before,&diagnostic)==CORE_STRUCTURAL_OK);
 memset(&out,0x5a,sizeof(out));sentinel=out;
 CoreStructuralStatus s=core_structural_plastic_frame_step(o,before.state.step,t,iterations,NULL,NULL,&out,&diagnostic);
 require(core_structural_plastic_frame_read(o,&after,&diagnostic)==CORE_STRUCTURAL_OK);
 bool atomic=!memcmp(&before,&after,sizeof(before))&&!memcmp(&out,&sentinel,sizeof(out));
 printf("\"%s\":{\"status\":%d,\"underconstrained\":%s,\"nonconvergence\":%s,\"atomic\":%s,\"mechanism_message\":%s,\"instability_message\":%s}",label,(int)s,s==CORE_STRUCTURAL_UNDERCONSTRAINED?"true":"false",s==CORE_STRUCTURAL_NONCONVERGENCE?"true":"false",atomic?"true":"false",strstr(diagnostic.message,"Mechanism")?"true":"false",strstr(diagnostic.message,"Instability")?"true":"false");
 require(s!=CORE_STRUCTURAL_OK&&atomic);
}
int main(int argc,char **argv) {
 if(argc!=4)return 2;
 const char *support=argv[1];unsigned n=(unsigned)strtoul(argv[2],NULL,10),F=(unsigned)strtoul(argv[3],NULL,10);
 if((n!=2&&n!=4&&n!=8)||(F!=4&&F!=8&&F!=16))return 2;
 CoreStructuralPlasticFrameModel m=model(n,F,support);CoreStructuralPlasticFrame *o=create(&m);
 printf("{\"support\":\"%s\",\"members\":%u,\"fibers\":%u,",support,n,F);
 if(!strcmp(support,"free")||!strcmp(support,"root_pin")){
  CoreStructuralFrameStability st;require(core_structural_plastic_frame_stability(o,&st,&diagnostic)==CORE_STRUCTURAL_OK);
  printf("\"zero_modes\":%zu,\"negative_modes\":%zu,",st.zero_modes,st.negative_modes);
  CoreStructuralPlasticFrameTarget t={0};refusal(o,&t,64,"refusal");printf("}\n");core_structural_plastic_frame_destroy(o);return 0;
 }
 if(strcmp(support,"pinned")&&strcmp(support,"cantilever"))return 2;
 double I=.05*pow(.02,3)/12,Pe=(support[0]=='p'?1:.25)*acos(-1)*acos(-1)*2e11*I/4;
 double low=0,high=2*Pe;
 for(unsigned k=0;k<40;k++){double mid=(low+high)/2;CoreStructuralFrameStability st=candidate(o,mid,NULL);if(st.minimum_scaled_eigenvalue>1e-10)low=mid;else high=mid;}
 double critical=(low+high)/2,K[27][27];CoreStructuralFrameStability unstable=candidate(o,1.01*critical,K);
 printf("\"critical_low_n\":%.17g,\"critical_high_n\":%.17g,\"negative_modes\":%zu,\"candidate_mode\":",low,high,unstable.negative_modes);array(unstable.mode,3*m.nodes);
 printf(",\"candidate_tangent\":[");for(size_t i=0;i<3*m.nodes;i++){if(i)printf(",");array(K[i],3*m.nodes);}printf("],\"responses\":[");
 core_structural_plastic_frame_destroy(o);bool first=true;
 double factors[]={-.5,0,.25,.5,.75};unsigned increments[]={1,4};
 for(unsigned f=0;f<5;f++)for(unsigned z=0;z<2;z++){
  o=create(&m);CoreStructuralPlasticFrameResult r={0};CoreStructuralPlasticFrameTarget t={0};
  for(unsigned k=1;k<=increments[z];k++){
   t.load[3*n]=-Pe*factors[f]*k/increments[z];t.load[3*(support[0]=='p'?n/2:n)+1]=.01*k/increments[z];
   require(core_structural_plastic_frame_step(o,r.state.step,&t,64,NULL,NULL,&r,&diagnostic)==CORE_STRUCTURAL_OK);
  }
  double balance[3]={0},pmax=0;
  for(size_t i=0;i<m.nodes;i++){double fx=r.state.applied[3*i]+r.state.reaction[3*i],fy=r.state.applied[3*i+1]+r.state.reaction[3*i+1];balance[0]+=fx;balance[1]+=fy;balance[2]+=(m.x_m[i]+r.state.displacement[3*i])*fy-r.state.displacement[3*i+1]*fx+r.state.applied[3*i+2]+r.state.reaction[3*i+2];}
  for(size_t p=0;p<2*n*F;p++)pmax=fmax(pmax,r.state.material[p].accumulated_plastic_strain);
  printf("%s{\"factor\":%.17g,\"increments\":%u,\"lambda\":%.17g,\"plastic_strain\":%.17g,\"residual_n\":%.17g,\"residual_nm\":%.17g,\"correction_m\":%.17g,\"correction_rad\":%.17g,\"iterations\":%zu,\"displacement\":",first?"":",",factors[f],increments[z],r.stability.minimum_scaled_eigenvalue,pmax,r.state.residual_n,r.state.residual_nm,r.state.correction_m,r.state.correction_rad,r.state.iterations);first=false;array(r.state.displacement,3*m.nodes);printf(",\"balance\":");array(balance,3);printf("}");core_structural_plastic_frame_destroy(o);
 }
 printf("],");o=create(&m);CoreStructuralPlasticFrameTarget t={0};t.load[3*n]=-.9*critical;CoreStructuralPlasticFrameResult r;
 require(core_structural_plastic_frame_step(o,0,&t,64,NULL,NULL,&r,&diagnostic)==CORE_STRUCTURAL_OK);
 t.load[3*n]=-1.01*critical;refusal(o,&t,64,"unstable_refusal");core_structural_plastic_frame_destroy(o);printf(",");
 o=create(&m);t=(CoreStructuralPlasticFrameTarget){0};t.load[3*n]=-Pe*.5;t.load[3*(support[0]=='p'?n/2:n)+1]=.01;refusal(o,&t,1,"numerical_refusal");core_structural_plastic_frame_destroy(o);printf("}\n");return 0;
}
