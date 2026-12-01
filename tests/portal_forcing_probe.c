/* Reuse the frozen mesh/material fixture and read-only snapshot/row helpers. */
#define main portal_convergence_fixture_main
#include "portal_convergence_probe.c"
#undef main
static void forcing(double *out,const double *amplitude,double omega,double time,double cutoff){
 double factor=time<=cutoff?sin(omega*time):0;for(size_t i=0;i<27;i++)out[i]=amplitude[i]*factor;
}
static CoreStructuralFrameVibration *forced_owner(CoreStructuralPlasticFrameModel *m,CoreStructuralFrameMotionSettings *s,double held[27]){
 memset(held,0,27*sizeof(double));held[10]=held[16]=-300;return create(m,s,held,(double[27]){0});
}
static void force_controls(CoreStructuralPlasticFrameModel *m,CoreStructuralFrameMotionSettings *s,const double *amplitude,double omega){
 double held[27],f[27];forcing(f,amplitude,omega,s->dt_s,10);CoreStructuralFrameVibration *o=forced_owner(m,s,held);CoreStructuralFrameMotionState expected,before,after,out,sentinel;calls=stop=0;
 require(core_structural_frame_vibration_step_forced(o,0,f,cancel,NULL,&expected,&d)==CORE_STRUCTURAL_OK);size_t total=calls;core_structural_frame_vibration_destroy(o);size_t positions[]={1,2*m->members*16+5,total-1,total};
 for(unsigned j=0;j<4;j++){
  o=forced_owner(m,s,held);require(core_structural_frame_vibration_read(o,&before,&d)==CORE_STRUCTURAL_OK);unsigned char old[256][112],now[256][112];checkpoint(o,old);memset(&out,0x5a,sizeof(out));sentinel=out;calls=0;stop=positions[j];
  require(core_structural_frame_vibration_step_forced(o,0,f,cancel,NULL,&out,&d)==CORE_STRUCTURAL_CANCELLED);require(core_structural_frame_vibration_read(o,&after,&d)==CORE_STRUCTURAL_OK);checkpoint(o,now);
  require(!memcmp(&before,&after,sizeof(before))&&!memcmp(old,now,sizeof(old))&&!memcmp(&out,&sentinel,sizeof(out)));
  require(core_structural_frame_vibration_step_forced(o,0,f,NULL,NULL,&after,&d)==CORE_STRUCTURAL_OK&&!memcmp(&after,&expected,sizeof(after)));
  out=sentinel;require(core_structural_frame_vibration_step_forced(o,0,f,NULL,NULL,&out,&d)==CORE_STRUCTURAL_INVALID_ARGUMENT&&!memcmp(&out,&sentinel,sizeof(out)));
  require(core_structural_frame_vibration_step(o,1,NULL,NULL,&out,&d)==CORE_STRUCTURAL_INVALID_ARGUMENT&&!memcmp(&out,&sentinel,sizeof(out)));require(!memcmp(o->motion.model.load,held,27*sizeof(double)));core_structural_frame_vibration_destroy(o);
 }
 o=forced_owner(m,s,held);require(core_structural_frame_vibration_read(o,&before,&d)==CORE_STRUCTURAL_OK);unsigned char old[256][112],now[256][112];checkpoint(o,old);memset(&out,0x5a,sizeof(out));sentinel=out;
 double bad[27]={0};bad[3]=NAN;require(core_structural_frame_vibration_step_forced(o,0,bad,NULL,NULL,&out,&d)==CORE_STRUCTURAL_INVALID_ARGUMENT);require(core_structural_frame_vibration_step_forced(o,0,NULL,NULL,NULL,&out,&d)==CORE_STRUCTURAL_INVALID_ARGUMENT);bad[3]=1e20;require(core_structural_frame_vibration_step_forced(o,0,bad,NULL,NULL,&out,&d)!=CORE_STRUCTURAL_OK);require(core_structural_frame_vibration_read(o,&after,&d)==CORE_STRUCTURAL_OK);checkpoint(o,now);require(!memcmp(&before,&after,sizeof(before))&&!memcmp(old,now,sizeof(old))&&!memcmp(&out,&sentinel,sizeof(out)));core_structural_frame_vibration_destroy(o);
 CoreStructuralPlasticFrameModel small=model(0,"portal",0,0);CoreStructuralFrameMotionSettings settings=*s;memset(settings.density_kg_m3,0,sizeof(settings.density_kg_m3));for(size_t e=0;e<3;e++)settings.density_kg_m3[e]=7850;double load[27]={0};o=create(&small,&settings,load,load);bad[3]=0;bad[26]=1;require(core_structural_frame_vibration_step_forced(o,0,bad,NULL,NULL,&out,&d)==CORE_STRUCTURAL_INVALID_ARGUMENT&&!memcmp(&out,&sentinel,sizeof(out)));core_structural_frame_vibration_destroy(o);
 printf("{\"status\":\"passed\",\"sampled_cancellations\":4,\"callback_count\":%zu,\"state_material_output_atomic\":true,\"retry_exact\":true,\"invalid_stale_overload_and_mixed_step_refused\":true}\n",total);
}
int main(int argc,char **argv){
 if(argc!=8)return 2;const char *mode=argv[1];double dt=strtod(argv[2],NULL),alpha=strtod(argv[3],NULL),omega=strtod(argv[5],NULL),cutoff=strtod(argv[6],NULL);unsigned ticks=(unsigned)strtoul(argv[4],NULL,10);if(strcmp(argv[7],"columns"))return 2;
 CoreStructuralPlasticFrameModel m=model(2,"portal",0,0);CoreStructuralFrameMotionSettings s={.dt_s=dt,.alpha_m_per_s=alpha,.maximum_ticks=ticks};for(unsigned e=0;e<8;e++)s.density_kg_m3[e]=7850;
 double amplitude[27];for(size_t i=0;i<27;i++)if(scanf("%lf",&amplitude[i])!=1)return 2;
 if(!strcmp(mode,"controls")){force_controls(&m,&s,amplitude,omega);return 0;}
 double held[27],f[27];CoreStructuralFrameVibration *o=forced_owner(&m,&s,held);CoreStructuralFrameMotionState state;require(core_structural_frame_vibration_read(o,&state,&d)==CORE_STRUCTURAL_OK);printf("{\"equilibrium\":");row(&state,27);printf(",\"held_load\":");array(held,27);printf(",\"frames\":[");row(&state,27);
 for(unsigned k=0;k<ticks;k++){forcing(f,amplitude,omega,(k+1)*dt,cutoff);require(core_structural_frame_vibration_step_forced(o,k,f,NULL,NULL,&state,&d)==CORE_STRUCTURAL_OK);putchar(',');row(&state,27);}printf("]}\n");core_structural_frame_vibration_destroy(o);return 0;
}
