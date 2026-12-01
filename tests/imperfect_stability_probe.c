/* Public equilibrium, with private point access ONLY for canonical rollback
 * readback. No private candidate solve is used for imperfect responses. */
#include "core_structural_plastic_frame_internal.h"
#include "core_structural_joint_failure.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static CoreStructuralDiagnostic d;
static size_t calls, cancel_at;
static void require(bool value){if(!value){fprintf(stderr,"imperfect probe: %s\n",d.message);exit(1);}}
static bool cancel(void *unused){(void)unused;return ++calls==cancel_at;}
static void array(const double *v,size_t n){putchar('[');for(size_t i=0;i<n;i++)printf("%s%.17g",i?",":"",v[i]);putchar(']');}
static CoreStructuralPlasticFrameModel model(unsigned n,const char *support,double a,double angle){
 CoreStructuralPlasticFrameModel m={0};m.nodes=n+1;m.members=n;m.fibers=16;m.corotational=true;m.maximum_chord_rotation_rad=.75;
 m.fixed[0]=m.fixed[1]=true;m.fixed[2]=!strcmp(support,"cantilever");if(!strcmp(support,"pinned"))m.fixed[3*n+1]=true;
 for(unsigned i=0;i<=n;i++){double x=2.*i/n,y=a*(!strcmp(support,"cantilever")?1-cos(acos(-1)*i/(2*n)):sin(acos(-1)*i/n));m.x_m[i]=cos(angle)*x-sin(angle)*y;m.y_m[i]=sin(angle)*x+cos(angle)*y;}
 for(unsigned e=0;e<n;e++){m.member[e].node_a=e;m.member[e].node_b=e+1;for(unsigned f=0;f<16;f++){m.member[e].fiber_y_m[f]=.02*((f+.5)/16-.5);m.member[e].fiber_area_m2[f]=.001/16;m.member[e].material[f]=(CoreStructuralUniaxialMaterial){2e11,1e9,5e9};}}
 return m;
}
static CoreStructuralPlasticFrame *create(CoreStructuralPlasticFrameModel *m){CoreStructuralPlasticFrame *o=NULL;require(core_structural_plastic_frame_create(m,&o,&d)==CORE_STRUCTURAL_OK);return o;}
static void checkpoint(CoreStructuralPlasticFrame *o,unsigned char bytes[256][112]){
 memset(bytes,0,256*112);for(size_t i=0;i<2*o->model.members*o->model.fibers;i++){CoreStructuralUniaxialSnapshot snap;require(core_structural_uniaxial_snapshot(o->points[i],&snap,&d)==CORE_STRUCTURAL_OK);require(core_structural_uniaxial_encode(&snap,bytes[i],112,&d)==CORE_STRUCTURAL_OK);}
}
static void row(CoreStructuralPlasticFrame *o,CoreStructuralPlasticFrameResult *r,double factor){
 double balance[3]={0},pmax=0;for(size_t i=0;i<o->model.nodes;i++){double fx=r->state.applied[3*i]+r->state.reaction[3*i],fy=r->state.applied[3*i+1]+r->state.reaction[3*i+1];balance[0]+=fx;balance[1]+=fy;balance[2]+=(o->model.x_m[i]+r->state.displacement[3*i])*fy-(o->model.y_m[i]+r->state.displacement[3*i+1])*fx+r->state.applied[3*i+2]+r->state.reaction[3*i+2];}
 for(size_t i=0;i<2*o->model.members*16;i++)pmax=fmax(pmax,r->state.material[i].accumulated_plastic_strain);
 printf("{\"factor\":%.17g,\"lambda\":%.17g,\"plastic\":%.17g,\"displacement\":",factor,r->stability.minimum_scaled_eigenvalue,pmax);array(r->state.displacement,3*o->model.nodes);printf(",\"reaction\":");array(r->state.reaction,3*o->model.nodes);printf(",\"balance\":");array(balance,3);putchar('}');
}
static void release_case(void){
 CoreStructuralJointFailureModel m={0};m.frame=model(1,"cantilever",0,0);m.frame.joints=1;m.frame.joint[0]=(CoreStructuralPlasticFrameJoint){0,0,1e6};m.frame.joint_law[0].yield_moment_nm=10;m.frame.joint_law[0].hardening_nm_per_rad=1e3;m.accumulated_rotation_rad=.0002;m.load[4]=-20;
 CoreStructuralPlasticFrame *plain=create(&m.frame);CoreStructuralFrameStability initial,released;require(core_structural_plastic_frame_stability(plain,&initial,&d)==CORE_STRUCTURAL_OK);core_structural_plastic_frame_destroy(plain);m.frame.joint_released[0]=true;plain=create(&m.frame);require(core_structural_plastic_frame_stability(plain,&released,&d)==CORE_STRUCTURAL_OK);core_structural_plastic_frame_destroy(plain);m.frame.joint_released[0]=false;
 CoreStructuralJointFailure *o=NULL;require(core_structural_joint_failure_create(&m,&o,&d)==CORE_STRUCTURAL_OK);CoreStructuralPlasticFrameResult before,out,after,sentinel;require(core_structural_joint_failure_step(o,0,.1,64,NULL,NULL,&before,&d)==CORE_STRUCTURAL_OK);memset(&out,0x5a,sizeof(out));sentinel=out;CoreStructuralStatus status=core_structural_joint_failure_step(o,before.state.step,1,64,NULL,NULL,&out,&d);char message[sizeof(d.message)];memcpy(message,d.message,sizeof(message));require(core_structural_joint_failure_read(o,&after,&d)==CORE_STRUCTURAL_OK);bool atomic=!memcmp(&before,&after,sizeof(before))&&!memcmp(&out,&sentinel,sizeof(out));
 printf("{\"initial_lambda\":%.17g,\"released_zero_modes\":%zu,\"released_negative_modes\":%zu,\"status\":\"%s\",\"reason\":\"%s\",\"atomic\":%s,\"last_accepted_factor\":%.17g,\"failure_committed\":%s}\n",initial.minimum_scaled_eigenvalue,released.zero_modes,released.negative_modes,core_structural_status_name(status),message,atomic?"true":"false",after.accepted_factor,after.failure_reached?"true":"false");require(status==CORE_STRUCTURAL_UNDERCONSTRAINED&&atomic);core_structural_joint_failure_destroy(o);
}
int main(int argc,char **argv){
 if(argc==2&&!strcmp(argv[1],"release")){release_case();return 0;}if(argc!=6)return 2;
 const char *support=argv[1];unsigned n=(unsigned)strtoul(argv[2],NULL,10),increments=(unsigned)strtoul(argv[4],NULL,10);double a=strtod(argv[3],NULL),angle=strtod(argv[5],NULL);if((n!=4&&n!=8)||(increments!=1&&increments!=4)||(strcmp(support,"cantilever")&&strcmp(support,"pinned"))||(angle!=0&&strcmp(support,"cantilever")))return 2;
 CoreStructuralPlasticFrameModel m=model(n,support,a,angle);CoreStructuralPlasticFrame *o=create(&m);CoreStructuralPlasticFrameResult r={0};CoreStructuralPlasticFrameTarget t={0};double Pe=acos(-1)*acos(-1)*2e11*.05*pow(.02,3)/12/4*(!strcmp(support,"pinned")?1:.25),factors[]={.25,.5,.75,.9,0},previous=0;
 printf("{\"responses\":[");for(unsigned j=0;j<5;j++){for(unsigned k=1;k<=increments;k++){double f=previous+(factors[j]-previous)*k/increments;t.load[3*n]=-Pe*f*cos(angle);t.load[3*n+1]=-Pe*f*sin(angle);require(core_structural_plastic_frame_step(o,r.state.step,&t,64,NULL,NULL,&r,&d)==CORE_STRUCTURAL_OK);}if(j)putchar(',');row(o,&r,factors[j]);previous=factors[j];}printf("],");
 /* Stable one-iteration refusal, all canonical point bytes and output intact. */
 CoreStructuralPlasticFrameResult before=r,out,sentinel;unsigned char old[256][112],now[256][112];checkpoint(o,old);memset(&out,0x5a,sizeof(out));sentinel=out;t.load[3*n]=-Pe*.5*cos(angle);t.load[3*n+1]=-Pe*.5*sin(angle);CoreStructuralStatus status=core_structural_plastic_frame_step(o,r.state.step,&t,1,NULL,NULL,&out,&d);char reason[sizeof(d.message)];memcpy(reason,d.message,sizeof(reason));require(core_structural_plastic_frame_read(o,&r,&d)==CORE_STRUCTURAL_OK);checkpoint(o,now);bool atomic=!memcmp(&before,&r,sizeof(r))&&!memcmp(old,now,sizeof(old))&&!memcmp(&out,&sentinel,sizeof(out));printf("\"numerical_refusal\":{\"status\":\"%s\",\"reason\":\"%s\",\"atomic\":%s},",core_structural_status_name(status),reason,atomic?"true":"false");require(status==CORE_STRUCTURAL_NONCONVERGENCE&&atomic);
 /* In-solve cancellation then retry matches an independent deep clone. */
 CoreStructuralPlasticFrame *clone=NULL;require(core_structural_plastic_frame_clone(o,&clone,NULL,NULL,&d)==CORE_STRUCTURAL_OK);CoreStructuralPlasticFrameResult expected;require(core_structural_plastic_frame_step(clone,before.state.step,&t,64,NULL,NULL,&expected,&d)==CORE_STRUCTURAL_OK);core_structural_plastic_frame_destroy(clone);calls=0;cancel_at=2*n*16+10;out=sentinel;status=core_structural_plastic_frame_step(o,before.state.step,&t,64,cancel,NULL,&out,&d);require(status==CORE_STRUCTURAL_CANCELLED);require(core_structural_plastic_frame_read(o,&r,&d)==CORE_STRUCTURAL_OK);checkpoint(o,now);atomic=!memcmp(&before,&r,sizeof(r))&&!memcmp(old,now,sizeof(old))&&!memcmp(&out,&sentinel,sizeof(out));require(atomic);require(core_structural_plastic_frame_step(o,before.state.step,&t,64,NULL,NULL,&r,&d)==CORE_STRUCTURAL_OK);bool retry=!memcmp(&r,&expected,sizeof(r));require(retry);printf("\"cancel\":{\"atomic\":%s,\"retry_matches_clone\":%s,\"callback\":%zu}}\n",atomic?"true":"false",retry?"true":"false",cancel_at);core_structural_plastic_frame_destroy(o);return 0;
}
