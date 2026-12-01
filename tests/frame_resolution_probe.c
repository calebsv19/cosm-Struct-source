/* Public-owner diagnostic probe only. No production/private operator access. */
#include "core_structural_plastic_frame.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void array(const char *name,const double *v,size_t n){printf("\"%s\":[",name);for(size_t i=0;i<n;i++)printf("%s%.17g",i?",":"",v[i]);printf("]");}
static void emit(const CoreStructuralPlasticFrameModel *m,const CoreStructuralPlasticFrameResult *r,unsigned phase,double factor,double external){
 size_t n=m->members,F=m->fibers;double L=.5,moment=0;
 for(size_t i=0;i<m->nodes;i++){double fx=r->state.applied[3*i]+r->state.reaction[3*i],fy=r->state.applied[3*i+1]+r->state.reaction[3*i+1];moment+=(m->x_m[i]+(m->corotational?r->state.displacement[3*i]:0))*fy-(m->corotational?r->state.displacement[3*i+1]:0)*fx+r->state.applied[3*i+2]+r->state.reaction[3*i+2];}
 /* Signed global equilibrium resultant (separate from absolute force flow). */
 double rx=0,ry=0;for(size_t i=0;i<m->nodes;i++){rx+=r->state.applied[3*i]+r->state.reaction[3*i];ry+=r->state.applied[3*i+1]+r->state.reaction[3*i+1];}
 printf("{\"phase\":%u,\"factor\":%.17g,\"step\":%llu,\"elastic_j\":%.17g,\"hardening_j\":%.17g,\"dissipation_j\":%.17g,\"internal_work_j\":%.17g,\"external_trapezoid_j\":%.17g,\"residual_n\":%.17g,\"residual_nm\":%.17g,\"force_balance_n\":%.17g,\"moment_balance_nm\":%.17g,",phase,factor,(unsigned long long)r->state.step,r->state.elastic_energy_j,r->state.hardening_energy_j,r->state.dissipation_j,r->state.internal_work_j,external,r->state.residual_n,r->state.residual_nm,hypot(rx,ry),fabs(moment));
 array("tip",r->state.displacement+3*n,3);printf(",");array("mid",r->state.displacement+3*(n/2),3);printf(",");array("support",r->state.reaction,3);printf(",\"sections\":[");
 for(size_t e=0;e<n;e++)for(size_t g=0;g<2;g++){size_t k=2*e+g;double x=L*(e+.5+(g?1:-1)/sqrt(12.))/n;printf("%s{\"reference_station_m\":%.17g,\"moment_nm\":%.17g,\"axial_n\":%.17g,\"curvature_per_m\":%.17g}",k?",":"",x,r->state.moment_nm[k],r->state.axial_force_n[k],r->state.curvature_per_m[k]);}
 printf("],\"end_forces\":[");for(size_t e=0;e<n;e++){if(e)printf(",");printf("[");for(unsigned k=0;k<6;k++)printf("%s%.17g",k?",":"",r->member_local_end[e][k]);printf("]");}printf("],\"points\":[");
 for(size_t p=0;p<2*n*F;p++){const CoreStructuralUniaxialState *s=&r->state.material[p];printf("%s[%.17g,%.17g,%.17g,%.17g]",p?",":"",s->strain,s->plastic_strain,s->accumulated_plastic_strain,s->stress_pa);}printf("]}");
}
int main(int argc,char **argv){if(argc!=5)return 2;bool plastic=!strcmp(argv[1],"plastic_couple");if(!plastic&&strcmp(argv[1],"elastic_force"))return 2;unsigned n=(unsigned)strtoul(argv[2],NULL,10),F=(unsigned)strtoul(argv[3],NULL,10),increments=(unsigned)strtoul(argv[4],NULL,10);if((n!=2&&n!=4&&n!=8)||(F!=4&&F!=8&&F!=16)||(increments!=1&&increments!=4&&increments!=8))return 2;
 CoreStructuralPlasticFrameModel m={0};m.nodes=n+1;m.members=n;m.fibers=F;m.corotational=plastic;m.maximum_chord_rotation_rad=plastic?.75:0;m.fixed[0]=m.fixed[1]=m.fixed[2]=true;for(unsigned i=0;i<=n;i++)m.x_m[i]=.5*i/n;for(unsigned e=0;e<n;e++){m.member[e].node_a=e;m.member[e].node_b=e+1;for(unsigned f=0;f<F;f++){m.member[e].fiber_area_m2[f]=.05*.02/F;m.member[e].fiber_y_m[f]=.02*((f+.5)/F-.5);m.member[e].material[f]=(CoreStructuralUniaxialMaterial){2e11,2.5e8,2e10};}}
 double mass=0;for(unsigned e=0;e<n;e++)for(unsigned f=0;f<F;f++)mass+=7850*m.member[e].fiber_area_m2[f]*(m.x_m[e+1]-m.x_m[e]);
 CoreStructuralPlasticFrame *owner=NULL;CoreStructuralDiagnostic d={0};if(core_structural_plastic_frame_create(&m,&owner,&d)!=CORE_STRUCTURAL_OK){fprintf(stderr,"create: %s\n",d.message);return 1;}CoreStructuralPlasticFrameResult r;core_structural_plastic_frame_read(owner,&r,&d);printf("{\"case\":\"%s\",\"members\":%u,\"fibers\":%u,\"increments_per_leg\":%u,\"physical_mass_kg\":%.17g,\"frames\":[",argv[1],n,F,increments,mass);emit(&m,&r,0,0,0);double external=0,levels[]={0,.5,1,.5,0};
 for(unsigned leg=1;leg<5;leg++){for(unsigned k=1;k<=increments;k++){double factor=levels[leg-1]+(levels[leg]-levels[leg-1])*k/increments;CoreStructuralPlasticFrameTarget target={0};target.load[3*n+(plastic?2:1)]=(plastic?1100:100)*factor;CoreStructuralPlasticFrameResult next;CoreStructuralStatus status=core_structural_plastic_frame_step(owner,r.state.step,&target,64,NULL,NULL,&next,&d);if(status!=CORE_STRUCTURAL_OK){fprintf(stderr,"%s n%u f%u i%u phase%u k%u: %s\n",argv[1],n,F,increments,leg,k,d.message);core_structural_plastic_frame_destroy(owner);return 1;}for(size_t j=0;j<3*m.nodes;j++)external+=.5*(r.state.applied[j]+target.load[j])*(next.state.displacement[j]-r.state.displacement[j]);r=next;}printf(",");emit(&m,&r,leg,levels[leg],external);}
 printf("]}\n");core_structural_plastic_frame_destroy(owner);return 0;
}
