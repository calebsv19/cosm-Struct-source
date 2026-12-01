#include "../src/beam_lab/lab.h"
#include "../src/softening_beam/lab.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"separation UI %d %s\n",__LINE__,#x);exit(1);}}while(0)
int main(void){SSLab *lab=calloc(1,sizeof(*lab));CHECK(lab&&ss_lab_init(lab));lab->view.width=1280;lab->view.height=900;CHECK(ss_lab_select(lab,19));CHECK(lab->selected_preset==19);SSSofteningBeamLab *s=lab->softening_beam;SDL_Event e={0};e.type=SDL_MOUSEBUTTONDOWN;e.button.button=SDL_BUTTON_LEFT;e.button.x=935;e.button.y=225;CHECK(ss_lab_event(lab,&e));
 for(int i=1;i<=100;i++){e.type=SDL_MOUSEMOTION;e.motion.x=935+285*i/100;e.motion.y=225;CHECK(ss_lab_event(lab,&e));}
 CHECK(s->accepted.separated&&s->accepted.moment_nm==0&&s->accepted.separation_dissipation_j>0&&s->published>50);CoreStructuralSofteningBeamResult broken=s->accepted;CHECK(ss_sb_set(s,0)&&!memcmp(&broken,&s->accepted,sizeof(broken)));CHECK(ss_sb_release(s)&&!memcmp(&broken,&s->accepted,sizeof(broken)));cJSON *j=ss_sb_readback(s);CHECK(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(j,"accepted"),"separated")));cJSON_Delete(j);
 char dir[]="/tmp/ss-separation-ui-XXXXXX";CHECK(mkdtemp(dir));char path[4096];snprintf(path,sizeof(path),"%s/copy.json",dir);CHECK(ss_sb_save(s,path));CHECK(ss_lab_scene_open(lab,path));s=lab->softening_beam;CHECK(s->doc.model.separation_damage==.9&&!s->accepted.separated);CHECK(ss_sb_reset(s));CHECK(s->accepted.peak_damage==0&&!s->accepted.separated);CHECK(ss_sb_set(s,.001)&&s->accepted.separated);CHECK(ss_lab_select(lab,18));s=lab->softening_beam;CHECK(ss_sb_set(s,.001)&&!s->accepted.separated&&s->accepted.moment_nm>1000);unlink(path);rmdir(dir);ss_lab_destroy(lab);free(lab);printf("PASS separation UI %u checks\n",checks);return 0;}
