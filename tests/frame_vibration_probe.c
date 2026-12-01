/* Public intact pull/release stepping. Private read-only operator/point access
 * is restricted to qualification of the actual inertia and atomic snapshots. */
#include "core_structural_frame_motion_internal.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static CoreStructuralDiagnostic d;
static size_t calls,stop;
static bool cancel(void *p){(void)p;return ++calls==stop;}
static void require(bool ok){if(!ok){fprintf(stderr,"vibration probe: %s\n",d.message);exit(1);}}
static void array(const double *v,size_t n){putchar('[');for(size_t i=0;i<n;i++)printf("%s%.17g",i?",":"",v[i]);putchar(']');}
static CoreStructuralPlasticFrameModel model(unsigned n,const char *support,double angle){
 CoreStructuralPlasticFrameModel m={0};m.nodes=n+1;m.members=n;m.fibers=16;m.corotational=true;m.maximum_chord_rotation_rad=.75;m.fixed[0]=m.fixed[1]=true;m.fixed[2]=!strcmp(support,"cantilever");if(!strcmp(support,"pinned"))m.fixed[3*n+1]=true;
 for(unsigned i=0;i<=n;i++){m.x_m[i]=2.*i/n*cos(angle);m.y_m[i]=2.*i/n*sin(angle);}
 for(unsigned e=0;e<n;e++){m.member[e].node_a=e;m.member[e].node_b=e+1;for(unsigned f=0;f<16;f++){m.member[e].fiber_y_m[f]=.02*((f+.5)/16-.5);m.member[e].fiber_area_m2[f]=.001/16;m.member[e].material[f]=(CoreStructuralUniaxialMaterial){2e11,1e9,5e9};}}return m;
}
static CoreStructuralFrameMotionSettings settings(unsigned n,double dt,double alpha,unsigned ticks,double extra,double rho){CoreStructuralFrameMotionSettings s={.dt_s=dt,.alpha_m_per_s=alpha,.maximum_ticks=ticks};for(unsigned i=0;i<n;i++)s.density_kg_m3[i]=rho;s.added_mass_kg[n]=extra;return s;}
static CoreStructuralFrameVibration *create(CoreStructuralPlasticFrameModel *m,CoreStructuralFrameMotionSettings *s,const double *load){CoreStructuralFrameVibration *o=NULL;require(core_structural_frame_vibration_create(m,s,load,&o,&d)==CORE_STRUCTURAL_OK);return o;}
static void operators(CoreStructuralFrameVibration *o){
 CoreStructuralPlasticFrameModel *m=&o->motion.active->model;CoreStructuralPlasticFrameTarget t={0};CsFiberWork w={0};for(size_t p=0;p<2*m->members*m->fibers;p++)w.points[p]=o->motion.active->points[p];require(cs_corotational_evaluate(m,&t,&w,NULL,&d)==CORE_STRUCTURAL_OK);size_t n=3*m->nodes;
 printf("{\"mass\":[");for(size_t i=0;i<n;i++){if(i)putchar(',');array(o->motion.mass[i],n);}printf("],\"stiffness\":[");for(size_t i=0;i<n;i++){if(i)putchar(',');array(w.stiffness[i],n);}printf("]}\n");
}
static void row(const CoreStructuralFrameMotionState *r,size_t n){
 double q=0;for(size_t i=0;i<2*r->frame.state.elements*r->frame.state.fibers;i++)q=fmax(q,r->frame.state.material[i].accumulated_plastic_strain);
 printf("{\"tick\":%llu,\"time_s\":%.17g,\"kinetic_j\":%.17g,\"elastic_j\":%.17g,\"damping_work_j\":%.17g,\"energy_balance_j\":%.17g,\"initial_j\":%.17g,\"plastic\":%.17g,\"residual_n\":%.17g,\"displacement\":",(unsigned long long)r->tick,r->time_s,r->kinetic_j,r->frame.state.elastic_energy_j,r->damping_work_j,r->energy_balance_j,r->initial_internal_work_j,q,r->frame.state.residual_n);array(r->frame.state.displacement,n);printf(",\"velocity\":");array(r->velocity,n);putchar('}');
}
static void checkpoint(CoreStructuralFrameVibration *o,unsigned char bytes[256][112]){memset(bytes,0,256*112);for(size_t i=0;i<2*o->motion.active->model.members*16;i++){CoreStructuralUniaxialSnapshot snap;require(core_structural_uniaxial_snapshot(o->motion.active->points[i],&snap,&d)==CORE_STRUCTURAL_OK);require(core_structural_uniaxial_encode(&snap,bytes[i],112,&d)==CORE_STRUCTURAL_OK);}}
static void rollback(CoreStructuralPlasticFrameModel *m,CoreStructuralFrameMotionSettings *s,const double *load){
 CoreStructuralFrameVibration *o=create(m,s,load);CoreStructuralFrameMotionState expected,before,after,out,sentinel;calls=stop=0;require(core_structural_frame_vibration_step(o,0,cancel,NULL,&expected,&d)==CORE_STRUCTURAL_OK);size_t total=calls;core_structural_frame_vibration_destroy(o);size_t positions[]={1,2*m->members*16+5,total-1,total};unsigned count=0;
 for(size_t j=0;j<4;j++){o=create(m,s,load);require(core_structural_frame_vibration_read(o,&before,&d)==CORE_STRUCTURAL_OK);unsigned char old[256][112],now[256][112];checkpoint(o,old);memset(&out,0x5a,sizeof(out));sentinel=out;calls=0;stop=positions[j];require(core_structural_frame_vibration_step(o,0,cancel,NULL,&out,&d)==CORE_STRUCTURAL_CANCELLED);require(core_structural_frame_vibration_read(o,&after,&d)==CORE_STRUCTURAL_OK);checkpoint(o,now);require(!memcmp(&before,&after,sizeof(before))&&!memcmp(old,now,sizeof(old))&&!memcmp(&out,&sentinel,sizeof(out)));require(core_structural_frame_vibration_step(o,0,NULL,NULL,&after,&d)==CORE_STRUCTURAL_OK&&!memcmp(&after,&expected,sizeof(after)));out=sentinel;require(core_structural_frame_vibration_step(o,0,NULL,NULL,&out,&d)==CORE_STRUCTURAL_INVALID_ARGUMENT&&!memcmp(&out,&sentinel,sizeof(out)));core_structural_frame_vibration_destroy(o);count++;}
 o=NULL;CoreStructuralPlasticFrameModel bad=*m;bad.fixed[2]=false;require(core_structural_frame_vibration_create(&bad,s,load,&o,&d)==CORE_STRUCTURAL_UNDERCONSTRAINED&&o==NULL);
 CoreStructuralFrameMotionSettings invalid=*s;invalid.density_kg_m3[0]=0;require(core_structural_frame_vibration_create(m,&invalid,load,&o,&d)==CORE_STRUCTURAL_INVALID_ARGUMENT&&o==NULL);
 printf("{\"cancellations\":%u,\"callback_count\":%zu,\"canonical_points_atomic\":true,\"output_atomic\":true,\"retry_exact\":true,\"stale_refused\":true,\"mechanism_refused\":true,\"invalid_density_refused\":true}\n",count,total);
}
int main(int argc,char **argv){
 if(argc!=10)return 2;const char *mode=argv[1],*support=argv[2];unsigned n=(unsigned)strtoul(argv[3],NULL,10),ticks=(unsigned)strtoul(argv[6],NULL,10);double dt=strtod(argv[4],NULL),alpha=strtod(argv[5],NULL),angle=strtod(argv[7],NULL),extra=strtod(argv[8],NULL),rho=strtod(argv[9],NULL);if((n!=2&&n!=4&&n!=8)||(strcmp(support,"cantilever")&&strcmp(support,"pinned"))||(angle!=0&&strcmp(support,"cantilever")))return 2;
 CoreStructuralPlasticFrameModel m=model(n,support,angle);CoreStructuralFrameMotionSettings s=settings(n,dt,alpha,ticks,extra,rho);double load[27]={0};if(strcmp(mode,"operators"))for(size_t i=0;i<3*m.nodes;i++)if(scanf("%lf",&load[i])!=1)return 2;
 if(!strcmp(mode,"rollback")){rollback(&m,&s,load);return 0;}CoreStructuralFrameVibration *o=create(&m,&s,load);if(!strcmp(mode,"operators")){operators(o);core_structural_frame_vibration_destroy(o);return 0;}if(strcmp(mode,"history"))return 2;
 CoreStructuralFrameMotionState r;require(core_structural_frame_vibration_read(o,&r,&d)==CORE_STRUCTURAL_OK);printf("{\"frames\":[");row(&r,3*m.nodes);for(unsigned k=0;k<ticks;k++){require(core_structural_frame_vibration_step(o,k,NULL,NULL,&r,&d)==CORE_STRUCTURAL_OK);putchar(',');row(&r,3*m.nodes);}printf("]}\n");core_structural_frame_vibration_destroy(o);return 0;
}
