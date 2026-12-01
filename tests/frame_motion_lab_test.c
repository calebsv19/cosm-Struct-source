#include "../src/beam_lab/lab.h"
#include "../src/plastic_frame/lab.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"motion UI %d %s\n",__LINE__,#x);exit(1);}}while(0)
static void settle(SSPlasticFrameLab *s){for(unsigned i=0;i<20000;i++){ss_pf_poll(s);if(s->settled_revision==s->requested_revision)return;SDL_Delay(1);}CHECK(false);}
int main(void){SSLab *lab=calloc(1,sizeof(*lab));CHECK(lab&&ss_lab_init(lab));CHECK(ss_lab_select(lab,21));SSPlasticFrameLab *s=lab->plastic_frame;settle(s);CHECK(s->doc.motion&&!s->motion_playing);CHECK(ss_pf_request(s,.4,false));settle(s);CHECK(!s->accepted.failure_reached&&s->motion.tick==0);CHECK(ss_pf_request(s,1,false));settle(s);CHECK(s->accepted.failure_reached&&s->motion.tick==0&&s->motion_playing);CHECK(s->accepted_factor>.6&&s->accepted_factor<.7);CHECK(!ss_pf_request(s,1,false));double factor=s->accepted_factor;CHECK(ss_pf_motion_request(s,10));settle(s);CHECK(s->motion.tick==10&&!s->error[0]&&s->motion.kinetic_j>0);CHECK(s->accepted_factor==factor);
 SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_SPACE;CHECK(ss_pf_event(s,&e,1400,900)&&!s->motion_playing);uint64_t tick=s->motion.tick;for(unsigned i=0;i<10;i++)ss_pf_advance(s,.02);settle(s);CHECK(s->motion.tick==tick);CHECK(ss_pf_event(s,&e,1400,900)&&s->motion_playing);ss_pf_advance(s,.08);settle(s);CHECK(s->motion.tick>tick);s->motion_playing=false;
 while(s->motion.tick<s->doc.motion_settings.maximum_ticks){unsigned n=(unsigned)(s->doc.motion_settings.maximum_ticks-s->motion.tick);CHECK(ss_pf_motion_request(s,n>32?32:n));settle(s);CHECK(!s->error[0]);}CHECK(!s->motion_playing&&s->motion.tick==3000&&s->motion.kinetic_j<1e-5);CHECK(!ss_pf_request(s,0,false));cJSON *read=ss_pf_readback(s);CHECK(cJSON_GetObjectItemCaseSensitive(read,"motion"));cJSON_Delete(read);
 char dir[]="/tmp/ss-motion-ui-XXXXXX";CHECK(mkdtemp(dir));char path[4096];snprintf(path,sizeof(path),"%s/copy.json",dir);CHECK(ss_pf_save(s,path));CHECK(ss_lab_scene_open(lab,path));s=lab->plastic_frame;settle(s);CHECK(s->doc.motion&&s->motion.tick==0);CHECK(ss_pf_request(s,0,true));settle(s);CHECK(!s->accepted.failure_reached&&s->motion.tick==0&&!s->motion_playing);CHECK(ss_pf_request(s,1,false));settle(s);CHECK(ss_pf_motion_request(s,32));CHECK(ss_pf_request(s,0,true));settle(s);CHECK(!s->accepted.failure_reached&&s->motion.tick==0&&!s->motion_playing);ss_lab_destroy(lab);free(lab);unlink(path);rmdir(dir);printf("PASS frame motion UI %u checks\n",checks);return 0;}
