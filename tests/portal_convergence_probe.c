/* Qualification-only portal mesh-allocation geometry; public preload owner unchanged.
 * Private access is read-only tangent/inertia and canonical rollback evidence. */
#include "core_structural_frame_motion_internal.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static CoreStructuralDiagnostic d;
static size_t calls,stop;
static void require(bool ok){if(!ok){fprintf(stderr,"portal convergence probe: %s\n",d.message);exit(1);}}
static bool cancel(void *p){(void)p;return ++calls==stop;}
static void array(const double *v,size_t n){putchar('[');for(size_t i=0;i<n;i++)printf("%s%.17g",i?",":"",v[i]);putchar(']');}
static const unsigned counts[4][3]={{1,1,1},{2,2,2},{3,2,3},{2,4,2}};
static CoreStructuralPlasticFrameModel model(unsigned mesh,const char *support,double angle,double amplitude){
 (void)support;(void)angle;(void)amplitude;CoreStructuralPlasticFrameModel m={0};unsigned n=counts[mesh][0]+counts[mesh][1]+counts[mesh][2];m.nodes=n+1;m.members=n;m.fibers=16;m.corotational=true;m.maximum_chord_rotation_rad=.75;
 for(unsigned j=0;j<3;j++)m.fixed[j]=m.fixed[3*n+j]=true;
 const double x[4]={0,0,2,2},y[4]={0,2,2,0};unsigned node=0;
 for(unsigned leg=0;leg<3;leg++)for(unsigned k=0;k<counts[mesh][leg];k++,node++){double f=(double)k/counts[mesh][leg];m.x_m[node]=(1-f)*x[leg]+f*x[leg+1];m.y_m[node]=(1-f)*y[leg]+f*y[leg+1];}m.x_m[n]=2;
 for(unsigned e=0;e<n;e++){m.member[e].node_a=e;m.member[e].node_b=e+1;for(unsigned f=0;f<16;f++){m.member[e].fiber_y_m[f]=.02*((f+.5)/16-.5);m.member[e].fiber_area_m2[f]=.001/16;m.member[e].material[f]=(CoreStructuralUniaxialMaterial){2e11,1e9,5e9};}}return m;
}
static CoreStructuralFrameVibration *create(CoreStructuralPlasticFrameModel *m,CoreStructuralFrameMotionSettings *s,const double *held,const double *released){CoreStructuralFrameVibration *o=NULL;require(core_structural_frame_vibration_create_preloaded(m,s,held,released,&o,&d)==CORE_STRUCTURAL_OK);return o;}
static void row(const CoreStructuralFrameMotionState *r,size_t n){
 double q=0;for(size_t p=0;p<2*r->frame.state.elements*r->frame.state.fibers;p++)q=fmax(q,r->frame.state.material[p].accumulated_plastic_strain);
 printf("{\"tick\":%llu,\"time_s\":%.17g,\"elastic_j\":%.17g,\"kinetic_j\":%.17g,\"damping_work_j\":%.17g,\"external_work_j\":%.17g,\"energy_balance_j\":%.17g,\"plastic\":%.17g,\"lambda\":%.17g,\"residual_n\":%.17g",(unsigned long long)r->tick,r->time_s,r->frame.state.elastic_energy_j,r->kinetic_j,r->damping_work_j,r->external_work_j,r->energy_balance_j,q,r->frame.stability.minimum_scaled_eigenvalue,r->frame.state.residual_n);
 const double *vectors[]={r->frame.state.displacement,r->velocity,r->frame.state.applied,r->frame.state.reaction,r->inertial,r->damping};const char *names[]={"displacement","velocity","applied","reaction","inertial","damping"};for(unsigned i=0;i<6;i++){printf(",\"%s\":",names[i]);array(vectors[i],n);}putchar('}');
}
static void checkpoint(CoreStructuralFrameVibration *o,unsigned char bytes[256][112]){memset(bytes,0,256*112);for(size_t p=0;p<2*o->motion.active->model.members*16;p++){CoreStructuralUniaxialSnapshot snapshot;require(core_structural_uniaxial_snapshot(o->motion.active->points[p],&snapshot,&d)==CORE_STRUCTURAL_OK);require(core_structural_uniaxial_encode(&snapshot,bytes[p],112,&d)==CORE_STRUCTURAL_OK);}}
static void rollback(CoreStructuralPlasticFrameModel *m,CoreStructuralFrameMotionSettings *s,const double *held,const double *released){
 CoreStructuralFrameVibration *o=create(m,s,held,released);CoreStructuralFrameMotionState expected,before,after,out,sentinel;calls=stop=0;require(core_structural_frame_vibration_step(o,0,cancel,NULL,&expected,&d)==CORE_STRUCTURAL_OK);size_t total=calls;core_structural_frame_vibration_destroy(o);size_t positions[]={1,2*m->members*16+5,total-1,total};
 for(unsigned j=0;j<4;j++){o=create(m,s,held,released);require(core_structural_frame_vibration_read(o,&before,&d)==CORE_STRUCTURAL_OK);unsigned char old[256][112],now[256][112];checkpoint(o,old);memset(&out,0x5a,sizeof(out));sentinel=out;calls=0;stop=positions[j];require(core_structural_frame_vibration_step(o,0,cancel,NULL,&out,&d)==CORE_STRUCTURAL_CANCELLED);require(core_structural_frame_vibration_read(o,&after,&d)==CORE_STRUCTURAL_OK);checkpoint(o,now);require(!memcmp(&before,&after,sizeof(before))&&!memcmp(old,now,sizeof(old))&&!memcmp(&out,&sentinel,sizeof(out)));require(core_structural_frame_vibration_step(o,0,NULL,NULL,&after,&d)==CORE_STRUCTURAL_OK&&!memcmp(&after,&expected,sizeof(after)));out=sentinel;require(core_structural_frame_vibration_step(o,0,NULL,NULL,&out,&d)==CORE_STRUCTURAL_INVALID_ARGUMENT&&!memcmp(&out,&sentinel,sizeof(out)));require(!memcmp(o->motion.model.load,held,27*sizeof(double)));core_structural_frame_vibration_destroy(o);}
 printf("{\"cancellations\":4,\"callback_count\":%zu,\"state_points_output_atomic\":true,\"retry_exact\":true,\"held_load_preserved\":true}\n",total);
}
int main(int argc,char **argv){
 if(argc!=10)return 2;const char *mode=argv[1],*support=argv[2];unsigned mesh=(unsigned)strtoul(argv[3],NULL,10),ticks=(unsigned)strtoul(argv[7],NULL,10);double P=strtod(argv[4],NULL),dt=strtod(argv[5],NULL),alpha=strtod(argv[6],NULL),angle=strtod(argv[8],NULL),amplitude=strtod(argv[9],NULL);if(mesh>3||strcmp(support,"portal")||angle!=0||amplitude!=0)return 2;unsigned n=counts[mesh][0]+counts[mesh][1]+counts[mesh][2];
 CoreStructuralPlasticFrameModel m=model(mesh,support,angle,amplitude);CoreStructuralFrameMotionSettings s={.dt_s=dt,.alpha_m_per_s=alpha,.maximum_ticks=ticks};for(unsigned i=0;i<n;i++)s.density_kg_m3[i]=7850;
 double held[27]={0},released[27]={0};held[3*counts[mesh][0]+1]=-P;held[3*(counts[mesh][0]+counts[mesh][1])+1]=-P;size_t dofs=3*m.nodes;
 if(!strcmp(mode,"refusal")){CoreStructuralFrameVibration *o=NULL;CoreStructuralStatus status=core_structural_frame_vibration_create_preloaded(&m,&s,held,released,&o,&d);printf("{\"status\":\"%s\",\"reason\":\"%s\",\"owner_unpublished\":%s}\n",core_structural_status_name(status),d.message,o?"false":"true");require(status==CORE_STRUCTURAL_UNDERCONSTRAINED&&!o);return 0;}
 if(!strcmp(mode,"history")||!strcmp(mode,"rollback"))for(size_t i=0;i<dofs;i++)if(scanf("%lf",&released[i])!=1)return 2;
 if(!strcmp(mode,"rollback")){rollback(&m,&s,held,released);return 0;}
 CoreStructuralFrameVibration *o=create(&m,&s,held,(double[27]){0});CoreStructuralFrameMotionState base,r;require(core_structural_frame_vibration_read(o,&base,&d)==CORE_STRUCTURAL_OK);
 printf("{\"held_load\":");array(held,dofs);printf(",\"released_load\":");array(released,dofs);printf(",\"equilibrium\":");row(&base,dofs);
 if(!strcmp(mode,"operators")){
  CsFiberWork work={0};CoreStructuralPlasticFrameTarget target={0};work.result=o->motion.active->accepted.state;for(size_t p=0;p<2*m.members*16;p++)work.points[p]=o->motion.active->points[p];memcpy(target.load,held,sizeof(held));require(cs_corotational_evaluate(&m,&target,&work,NULL,&d)==CORE_STRUCTURAL_OK);
  printf(",\"mass\":[");for(size_t i=0;i<dofs;i++){if(i)putchar(',');array(o->motion.mass[i],dofs);}printf("],\"stiffness\":[");for(size_t i=0;i<dofs;i++){if(i)putchar(',');array(work.stiffness[i],dofs);}printf("]}\n");core_structural_frame_vibration_destroy(o);return 0;
 }
 if(strcmp(mode,"stationary")){core_structural_frame_vibration_destroy(o);o=create(&m,&s,held,released);}
 require(core_structural_frame_vibration_read(o,&r,&d)==CORE_STRUCTURAL_OK);printf(",\"frames\":[");row(&r,dofs);for(unsigned k=0;k<ticks;k++){require(core_structural_frame_vibration_step(o,k,NULL,NULL,&r,&d)==CORE_STRUCTURAL_OK);putchar(',');row(&r,dofs);}printf("]}\n");core_structural_frame_vibration_destroy(o);return 0;
}
