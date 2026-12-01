#define main existing_portal_main
#include "portal_convergence_probe.c"
#undef main
static void forcing(double *out,const double *amplitude,double omega,double time,double cutoff){double factor=time<=cutoff?sin(omega*time):0;for(size_t i=0;i<27;i++)out[i]=amplitude[i]*factor;}
static void account_row(const CoreStructuralFrameMotionState *r,size_t n){printf("{\"mechanical\":");row(r,n);printf(",\"internal_work_j\":%.17g,\"initial_internal_work_j\":%.17g}",r->frame.state.internal_work_j,r->initial_internal_work_j);}
int main(int argc,char **argv){
 if(argc!=7)return 2;double dt=strtod(argv[1],NULL),alpha=strtod(argv[2],NULL),omega=strtod(argv[4],NULL),cutoff=strtod(argv[5],NULL);unsigned ticks=(unsigned)strtoul(argv[3],NULL,10);double release=strtod(argv[6],NULL);
 CoreStructuralPlasticFrameModel m=model(2,"portal",0,0);CoreStructuralFrameMotionSettings s={.dt_s=dt,.alpha_m_per_s=alpha,.maximum_ticks=ticks};for(unsigned e=0;e<8;e++)s.density_kg_m3[e]=7850;
 double amplitude[27],held[27]={0},seed[27]={0},f[27];held[10]=held[16]=-300;for(size_t i=0;i<27;i++){if(scanf("%lf",&amplitude[i])!=1)return 2;seed[i]=amplitude[i]*release;}
 CoreStructuralFrameVibration *o=create(&m,&s,held,seed);CoreStructuralFrameMotionState state;require(core_structural_frame_vibration_read(o,&state,&d)==CORE_STRUCTURAL_OK);printf("{\"held_load\":");array(held,27);printf(",\"frames\":[");account_row(&state,27);
 for(unsigned k=0;k<ticks;k++){forcing(f,amplitude,omega,(k+1)*dt,cutoff);require(core_structural_frame_vibration_step_forced(o,k,f,NULL,NULL,&state,&d)==CORE_STRUCTURAL_OK);putchar(',');account_row(&state,27);}printf("]}\n");core_structural_frame_vibration_destroy(o);return 0;
}
