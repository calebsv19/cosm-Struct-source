#define _POSIX_C_SOURCE 200809L
#include "../src/scene_lab/lab.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"FAIL %d %s\n",__LINE__,#x);exit(1);}}while(0)
static void wait_result(SSSceneLab *s){for(unsigned i=0;i<6000;i++){ss_scene_lab_poll(s);if(s->has_result&&s->accepted_revision==s->requested_revision)return;struct timespec t={0,1000000};nanosleep(&t,NULL);}CHECK(false);}
int main(int argc,char **argv){CHECK(argc==4);SSSceneLab *s=ss_scene_lab_create();CHECK(s);for(unsigned mode=0;mode<2;mode++){
 CHECK(ss_scene_lab_open(s,argv[mode+1]));wait_result(s);CHECK(s->accepted.assessment.available);SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_SPACE;CHECK(ss_scene_lab_event(s,&e,1400));
 for(unsigned i=0;i<100&&s->collecting;i++){ss_scene_lab_advance(s,.1);wait_result(s);}CHECK(s->sweep_complete&&s->sweep_samples>=39&&s->has_peak_serviceability);double peak=s->peak_serviceability,force=s->peak_serviceability_force,position=s->peak_serviceability_position,y=s->peak_serviceability_y;
 e.key.keysym.sym=SDLK_g;CHECK(ss_scene_lab_event(s,&e,1400));wait_result(s);CHECK(s->accepted.position==position&&s->accepted.force==force&&s->accepted.position_y==y);CHECK(fabs(s->accepted.assessment.maximum-peak)<1e-12);
 char path[4096];snprintf(path,sizeof(path),"%s/saved-%u.json",argv[3],mode);CHECK(ss_scene_lab_save(s,path));CHECK(ss_scene_lab_open(s,path));wait_result(s);CHECK(s->accepted.assessment.available);CHECK(fabs(s->accepted.assessment.maximum-peak)<1e-12);CHECK(!s->has_peak_serviceability);
 uint64_t accepted=s->accepted_revision;cJSON *bad=cJSON_Duplicate(s->document,1),*assessment=cJSON_GetObjectItemCaseSensitive(bad,"assessment");cJSON_ReplaceItemInObjectCaseSensitive(assessment,"deflection_limit_m",cJSON_CreateNumber(-1));char *bytes=cJSON_PrintUnformatted(bad);cJSON_Delete(bad);snprintf(path,sizeof(path),"%s/invalid-%u.json",argv[3],mode);FILE *f=fopen(path,"wb");CHECK(f);CHECK(fputs(bytes,f)>0);fclose(f);free(bytes);CHECK(!ss_scene_lab_open(s,path));CHECK(s->accepted_revision==accepted&&s->accepted.assessment.available);
 }ss_scene_lab_destroy(s);printf("PASS serviceability controller sweep/recall/save/refusal checks=%u\n",checks);return 0;}
