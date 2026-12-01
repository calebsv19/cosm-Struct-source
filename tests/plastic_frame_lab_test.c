#define _POSIX_C_SOURCE 200809L
#include "../src/beam_lab/lab.h"
#include "../src/plastic_frame/lab.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"FAIL %d %s\n",__LINE__,#x);exit(1);}}while(0)
static void settle(SSPlasticFrameLab *s){for(unsigned i=0;i<10000;i++){ss_pf_poll(s);if(s->settled_revision==s->requested_revision&&s->accepted_revision)return;struct timespec t={0,1000000};nanosleep(&t,NULL);}CHECK(false);}
static double peak(SSPlasticFrameLab *s){double q=0;for(size_t i=0;i<2*s->doc.model.members*16;i++)q=fmax(q,s->accepted.state.material[i].accumulated_plastic_strain);return q;}
int main(int argc,char **argv){CHECK(argc==3);SSLab lab;CHECK(ss_lab_init(&lab));CHECK(ss_lab_scene_open(&lab,argv[1]));CHECK(lab.plastic_frame_mode);SSPlasticFrameLab *s=lab.plastic_frame;settle(s);CHECK(peak(s)==0);for(unsigned i=1;i<=20;i++)CHECK(ss_pf_request(s,i/20.,false));CHECK(ss_pf_request(s,0,false));settle(s);CHECK(s->accepted_factor==0&&s->accepted.state.step==22);CHECK(peak(s)>1e-5&&s->accepted.state.displacement[15]>.0005);CHECK(s->peak_factor==1);double residual=s->accepted.state.displacement[15];
 char path[4096];snprintf(path,sizeof(path),"%s/setup.json",argv[2]);CHECK(ss_pf_save(s,path));CHECK(!ss_pf_save(s,path));CHECK(ss_pf_open(&lab,path));s=lab.plastic_frame;settle(s);CHECK(peak(s)==0&&s->accepted.state.displacement[15]==0);CHECK(ss_pf_open(&lab,s->path));s=lab.plastic_frame;settle(s);CHECK(peak(s)==0);
 // Held movement publishes before mouse-up and keeps reversal history.
 SDL_Event e={0};e.type=SDL_MOUSEBUTTONDOWN;e.button.button=SDL_BUTTON_LEFT;e.button.x=1055;e.button.y=225;CHECK(ss_pf_event(s,&e,1400,900));for(unsigned i=1;i<=20;i++){e.type=SDL_MOUSEMOTION;e.motion.x=1055+(int)(285*i/20);e.motion.y=225;CHECK(ss_pf_event(s,&e,1400,900));settle(s);CHECK(s->slider);CHECK(fabs(s->accepted_factor-i/20.)<.004);}CHECK(peak(s)>1e-5);ss_pf_cancel(s);CHECK(!s->slider);CHECK(ss_pf_request(s,0,false));settle(s);CHECK(fabs(s->accepted.state.displacement[15]-residual)<2e-6);
 // Invalid open and out-of-bounds request preserve accepted owner/history.
 uint64_t rev=s->accepted_revision;CHECK(!ss_pf_request(s,2,false));CHECK(s->accepted_revision==rev);cJSON *bad=cJSON_Duplicate(s->document,1);cJSON_AddBoolToObject(bad,"fracture",1);char *raw=cJSON_PrintUnformatted(bad);cJSON_Delete(bad);snprintf(path,sizeof(path),"%s/bad.json",argv[2]);FILE *f=fopen(path,"wx");CHECK(f);CHECK(fputs(raw,f)>0);CHECK(!fclose(f));free(raw);CHECK(!ss_pf_open(&lab,path));CHECK(lab.plastic_frame==s&&s->accepted_revision==rev&&peak(s)>0);
 // A failed later increment cannot erase an unpolled accepted peak.
 cJSON *bounded=cJSON_Duplicate(s->document,1);cJSON_SetNumberValue(cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(bounded,"controls"),"maximum_load_factor"),10);raw=cJSON_PrintUnformatted(bounded);cJSON_Delete(bounded);snprintf(path,sizeof(path),"%s/wide-bound.json",argv[2]);f=fopen(path,"wx");CHECK(f);CHECK(fputs(raw,f)>0);CHECK(!fclose(f));free(raw);CHECK(ss_pf_open(&lab,path));s=lab.plastic_frame;settle(s);CHECK(ss_pf_request(s,1,false));CHECK(ss_pf_request(s,10,false));settle(s);CHECK(s->refused==1&&s->accepted_factor==1&&peak(s)>0);CHECK(s->accepted_revision<s->settled_revision);CHECK(ss_pf_request(s,0,false));settle(s);CHECK(!s->error[0]&&s->accepted_factor==0&&peak(s)>0);CHECK(ss_pf_open(&lab,argv[1]));s=lab.plastic_frame;settle(s);
 // Explicit virgin epoch rejects pending old results; cycle retains updates.
 for(unsigned i=0;i<30;i++)CHECK(ss_pf_request(s,1,false));CHECK(ss_pf_request(s,0,true));settle(s);CHECK(peak(s)==0&&s->accepted_factor==0);e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_SPACE;CHECK(ss_pf_event(s,&e,1400,900));for(unsigned i=0;i<85&&s->cycling;i++){ss_pf_advance(s,.1);settle(s);}CHECK(!s->cycling&&s->accepted_factor==0&&peak(s)>0);cJSON *read=ss_lab_readback(&lab);CHECK(cJSON_HasObjectItem(read,"accepted"));cJSON_Delete(read);CHECK(ss_lab_select(&lab,0)&&!lab.plastic_frame_mode);CHECK(ss_lab_select(&lab,11)&&lab.plastic_frame_mode);settle(lab.plastic_frame);ss_lab_destroy(&lab);printf("PASS connected plastic frame controller checks=%u\n",checks);return 0;}
