#include "../src/beam_lab/lab.h"
#include "../src/plastic_frame/lab.h"
#include "../src/plastic_frame/stress.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"strain UI %d %s\n",__LINE__,#x);exit(1);}}while(0)
static void settle(SSPlasticFrameLab *s){for(unsigned i=0;i<20000;i++){ss_pf_poll(s);if(s->settled_revision==s->requested_revision)return;SDL_Delay(1);}CHECK(false);}
int main(void){SSLab *lab=calloc(1,sizeof(*lab));CHECK(lab&&ss_lab_init(lab));CHECK(ss_lab_select(lab,20));SSPlasticFrameLab *s=lab->plastic_frame;settle(s);CHECK(s->doc.failure_plastic_strain==.001&&s->doc.failure_factor==0&&s->stress_colors);CHECK(ss_pf_request(s,.2,false));settle(s);CHECK(!s->error[0]&&!s->accepted.failure_reached);SSPFStress field=ss_pf_stress(&s->doc,&s->accepted,3);CHECK(field.active&&field.axial_pa[0]>1e7&&field.plastic_strain==0&&field.yield_ratio[0]>0);KitRenderColor zero=ss_pf_stress_color(0),loaded=ss_pf_stress_color(field.yield_ratio[0]),negative=ss_pf_stress_color(-field.yield_ratio[0]);CHECK(loaded.g>zero.g&&loaded.r<zero.r);CHECK(negative.r>zero.r&&negative.b>zero.b);CHECK(memcmp(&negative,&loaded,sizeof(loaded)));SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_s;CHECK(ss_pf_event(s,&e,1400,900)&&!s->stress_colors);CHECK(ss_pf_event(s,&e,1400,900)&&s->stress_colors);
 for(unsigned i=3;i<=10;i++){CHECK(ss_pf_request(s,i/10.,false));settle(s);CHECK(!s->error[0]);CHECK(s->accepted.failure_reached==(i>=7));}CHECK(s->accepted.failure_factor>.6&&s->accepted.failure_factor<.7);CHECK(s->accepted.failure_sampled_strain>=.001);field=ss_pf_stress(&s->doc,&s->accepted,3);CHECK(!field.active&&field.axial_pa[0]==0&&field.peak_fiber_pa==0&&field.plastic_strain>=.001);CHECK(ss_pf_request(s,0,false));settle(s);CHECK(s->accepted.failure_reached&&ss_pf_stress(&s->doc,&s->accepted,3).plastic_strain>=.001);cJSON *read=ss_pf_readback(s);CHECK(!strcmp(cJSON_GetObjectItemCaseSensitive(read,"color_field")->valuestring,"signed_axial_stress_relative_to_initial_yield"));cJSON_Delete(read);
 char dir[]="/tmp/ss-strain-ui-XXXXXX";CHECK(mkdtemp(dir));char path[4096];snprintf(path,sizeof(path),"%s/copy.json",dir);CHECK(ss_pf_save(s,path));CHECK(ss_lab_scene_open(lab,path));s=lab->plastic_frame;settle(s);CHECK(s->doc.failure_plastic_strain==.001&&!s->accepted.failure_reached&&s->stress_colors);CHECK(ss_pf_request(s,0,true));settle(s);CHECK(!s->accepted.failure_reached&&ss_pf_stress(&s->doc,&s->accepted,3).plastic_strain==0);ss_lab_destroy(lab);free(lab);unlink(path);rmdir(dir);printf("PASS strain-failure/stress UI %u checks\n",checks);return 0;}
