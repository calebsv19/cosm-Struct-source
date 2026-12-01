#include "../src/beam_lab/lab.h"
#include "../src/plastic_frame/lab.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"geometry UI %d %s\n",__LINE__,#x);exit(1);}}while(0)
static bool settle(SSPlasticFrameLab *s){for(unsigned i=0;i<20000;i++){ss_pf_poll(s);if(s->settled_revision==s->requested_revision)return !s->error[0];SDL_Delay(1);}CHECK(false);return false;}
int main(void){SSLab *lab=calloc(1,sizeof(*lab));CHECK(lab&&ss_lab_init(lab));CHECK(ss_lab_select(lab,26));SSPlasticFrameLab *s=lab->plastic_frame;CHECK(settle(s));CHECK(s->doc.model.corotational&&s->magnification==1);for(unsigned i=1;i<=20;i++){CHECK(ss_pf_request(s,i/20.,false));CHECK(settle(s));}CHECK(s->accepted.state.displacement[25]<-.4);double q=s->accepted.stability.minimum_scaled_eigenvalue;CHECK(q>1e-10);for(unsigned i=0;i<=20;i++){CHECK(ss_pf_request(s,(20.-i)/20.,false));CHECK(settle(s));}CHECK(fabs(s->accepted.state.displacement[25])<1e-7);char dir[]="/tmp/ss-geometry-ui-XXXXXX";CHECK(mkdtemp(dir));char path[4096];snprintf(path,sizeof(path),"%s/copy.json",dir);CHECK(ss_pf_save(s,path));CHECK(ss_lab_scene_open(lab,path));s=lab->plastic_frame;CHECK(settle(s)&&s->doc.model.corotational);
 CHECK(ss_lab_select(lab,27));s=lab->plastic_frame;CHECK(settle(s));bool stopped=false;for(unsigned i=1;i<=40&&!stopped;i++){CHECK(ss_pf_request(s,i/40.,false));stopped=!settle(s);if(s->accepted.failure_reached)break;}for(unsigned i=0;i<2000&&!stopped&&s->accepted.failure_reached;i++){CHECK(ss_pf_motion_request(s,1));stopped=!settle(s);}CHECK(stopped&&s->refused>0&&s->accepted_factor>0);CHECK(s->accepted.stability.minimum_scaled_eigenvalue>1e-10);CHECK(s->accepted.joint_failed[0]+s->accepted.joint_failed[1]<2);CHECK(!s->motion_playing);CHECK(ss_pf_request(s,0,true));CHECK(settle(s));CHECK(!s->accepted.failure_reached&&s->motion.tick==0&&!s->error[0]);ss_lab_destroy(lab);free(lab);unlink(path);rmdir(dir);printf("PASS geometry UI %u checks; large loading/unloading, geometry save/open, stability stop, accepted-state preservation/reset\n",checks);return 0;}
