#include "../src/ui/controls.h"
#include "../src/desktop/study_controller.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static char *load(const char *path){FILE *f=fopen(path,"rb");CHECK(f);CHECK(!fseek(f,0,SEEK_END));long n=ftell(f);CHECK(n>0);rewind(f);char *bytes=calloc((size_t)n+1,1);CHECK(bytes);CHECK(fread(bytes,1,(size_t)n,f)==(size_t)n);fclose(f);return bytes;}
static KitRenderRect bounds(const SSWorkbenchView *v,unsigned id){for(unsigned i=0;i<v->ordinary.count;i++)if(v->ordinary.controls[i].id==id)return v->ordinary.controls[i].bounds;CHECK(false);return (KitRenderRect){0};}
static void mouse(SSWorkbenchView *v,SSInspection *s,unsigned type,int x,int y){SDL_Event e={0};e.type=type;e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=y;(void)ss_workbench_event(v,s,&e);}
static void button(SSWorkbenchView *v,SSInspection *s,unsigned id,bool release){KitRenderRect b=bounds(v,id);mouse(v,s,release?SDL_MOUSEBUTTONUP:SDL_MOUSEBUTTONDOWN,(int)(b.x+b.width/2),(int)(b.y+b.height/2));}
static void history_shortcut_scope(SSWorkbenchView *v, SSInspection *s) {
    SDL_Event key = {.type = SDL_KEYDOWN};
    key.key.keysym.sym = SDLK_g;
    key.key.keysym.mod = KMOD_GUI | KMOD_SHIFT;
    unsigned index = v->history.selected;
    v->notice[0] = 0;
    (void)ss_workbench_event(v, s, &key);
    CHECK(v->history.selected == index && !v->notice[0]);
    key.key.keysym.mod = KMOD_NONE;
    CHECK(ss_workbench_event(v, s, &key));
    CHECK(strstr(v->notice, "Governing tick"));
}

static void history_takeover(SSWorkbenchView *v, SSInspection *s) {
    SDL_Event right = {.type = SDL_MOUSEBUTTONDOWN};
    right.button.button = SDL_BUTTON_RIGHT;
    right.button.x = (int)v->view.x + 30;
    right.button.y = (int)v->view.y + 30;
    (void)ss_workbench_event(v, s, &right);
    CHECK(v->dragging);

    KitRenderRect rail = ss_workbench_timeline(v);
    mouse(v, s, SDL_MOUSEBUTTONDOWN, (int)rail.x + 1, (int)rail.y + 5);
    CHECK(v->ui_scrubbing);
    CHECK(!v->dragging);
    mouse(v, s, SDL_MOUSEBUTTONUP, 2000, 10);
    CHECK(!v->ui_scrubbing);
    CHECK(v->history.selected+1==(unsigned)cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v->history.root,"frames")));
    unsigned pans = v->pan_events;
    SDL_Event motion = {.type = SDL_MOUSEMOTION};
    motion.motion.x = 2000;
    motion.motion.y = 10;
    motion.motion.xrel = 12;
    (void)ss_workbench_event(v, s, &motion);
    ss_workbench_ui_cancel(v);
    CHECK(v->pan_events == pans);
}

static void history_publication(SSStudyController *c, SSWorkbenchView *v,
                                    SSInspection *s, const char *study) {
    strcpy(c->operation, "read");
    strcpy(c->request, "frames");
    strcpy(c->subject, "frames");
    strcpy(c->workspace, "old-workspace");
    strcpy(c->accepted_workspace, c->workspace);
    c->reader_epoch = c->epoch;
    c->reader = (SSAsyncProcess){.active = true, .done = true, .out_fd = -1, .err_fd = -1};
    c->reader.out = strdup(study);
    CHECK(c->reader.out);
    c->reader.out_size = strlen(study);
    c->pending = true;
    v->show_comparison = true;
    v->case_scroll = v->inspector_scroll = v->study_action = 1;
    strcpy(v->job_status, "Old request");
    strcpy(v->notice, "Old notice");
    unsigned generation = s->generation;
    const cJSON *history = v->history.root;

    /* The successful native picker branch has already admitted history. */
    ss_study_controller_history_opened(c, v);

    ss_study_controller_poll(c, v, s);
    CHECK(v->history.root == history && s->generation == generation && !v->study.root);
    CHECK(v->physical.results && !v->show_cases && !v->show_comparison && !v->diagnostics);
    CHECK(!c->pending && !c->validated_sha[0] && !c->study_path[0] && !c->request[0]);
    CHECK(c->discarded_completions == 1 && !c->accepted_completions);
    CHECK(!v->job_status[0] && !v->notice[0] && !v->study_action);
    CHECK(!v->case_scroll && !v->inspector_scroll);

    /* A newly requested study may take ownership again. */
    ss_study_controller_open(c, v, "new-workspace", "frames", "read");
    c->pending = false;
    c->reader_epoch = c->epoch;
    c->reader = (SSAsyncProcess){.active = true, .done = true, .out_fd = -1, .err_fd = -1};
    c->reader.out = strdup(study);
    CHECK(c->reader.out);
    c->reader.out_size = strlen(study);
    ss_study_controller_poll(c, v, s);
    CHECK(v->study.root && v->show_cases && !v->history.root);
    CHECK(c->discarded_completions == 1 && c->accepted_completions == 1);
    CHECK(!strcmp(ss_string(s->root, "request_id"), "frames"));
}

int main(int argc,char **argv){CHECK(argc==3);char *study=load(argv[1]),*history=load(argv[2]);SSWorkbenchView v;SSInspection s={0};ss_workbench_view_init(&v);CHECK(ss_study_replace(&v.study,study,strlen(study)));CHECK(ss_study_show(&v.study,&s,0));v.show_cases=true;SSStudyController c;ss_study_controller_init(&c,"unused","unused");strcpy(c.study_path,"studies/frames.json");memset(c.validated_sha,'a',64);c.validated_sha[64]=0;ss_workbench_ui_controller(&v,&c);ss_workbench_sync(&v,&s,900,560);char *before=cJSON_PrintUnformatted(v.study.root);CHECK(before);
 button(&v,&s,SS_WB_NEXT,false);CHECK(v.study_action==0);button(&v,&s,SS_WB_NEXT,true);CHECK(v.study_action==1);ss_study_controller_action(&c,&v,&s);CHECK(v.study.selected==1);ss_workbench_sync(&v,&s,900,560);
 button(&v,&s,SS_WB_CASE,false);CHECK(v.study_action==0);button(&v,&s,SS_WB_CASE,true);CHECK(v.study_action==100);ss_study_controller_action(&c,&v,&s);CHECK(v.study.selected==0);
 ss_workbench_sync(&v,&s,900,560);button(&v,&s,SS_WB_RUN,false);CHECK(v.study_action==0);c.epoch++;c.validated_sha[0]=0;ss_workbench_ui_controller(&v,&c);button(&v,&s,SS_WB_RUN,true);CHECK(v.study_action==0);
 memset(c.validated_sha,'a',64);c.validated_sha[64]=0;ss_workbench_ui_controller(&v,&c);ss_workbench_sync(&v,&s,900,560);button(&v,&s,SS_WB_RUN,false);button(&v,&s,SS_WB_RUN,true);CHECK(v.study_action==7);v.study_action=0;
 c.worker.pid=123;ss_workbench_ui_controller(&v,&c);ss_workbench_sync(&v,&s,900,560);button(&v,&s,SS_WB_RUN,false);button(&v,&s,SS_WB_RUN,true);CHECK(v.study_action==0);button(&v,&s,SS_WB_CANCEL,false);CHECK(v.study_action==0);button(&v,&s,SS_WB_CANCEL,true);CHECK(v.study_action==8);v.study_action=0;c.worker.pid=0;
 char *after=cJSON_PrintUnformatted(v.study.root);CHECK(after&&!strcmp(before,after));free(before);free(after);
 CHECK(ss_history_replace(&v.history,&s,history,strlen(history)));ss_workbench_ui_controller(&v,&c);ss_workbench_sync(&v,&s,900,560);before=cJSON_PrintUnformatted(v.history.root);CHECK(before);
 button(&v,&s,SS_WB_PLAY,false);CHECK(!v.history.playing);button(&v,&s,SS_WB_PLAY,true);CHECK(v.history.playing);unsigned index=v.history.selected;mouse(&v,&s,SDL_MOUSEBUTTONDOWN,700,400);CHECK(v.history.selected==index);
 KitRenderRect rail=ss_workbench_timeline(&v);mouse(&v,&s,SDL_MOUSEBUTTONDOWN,25,(int)rail.y+5);CHECK(v.ui_scrubbing&&!v.history.playing&&v.history.selected==0);SDL_Event e={0};e.type=SDL_MOUSEMOTION;e.motion.x=2000;e.motion.y=10;(void)ss_workbench_event(&v,&s,&e);CHECK(v.history.selected+1==(unsigned)cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v.history.root,"frames")));mouse(&v,&s,SDL_MOUSEBUTTONUP,2000,10);CHECK(!v.ui_scrubbing);
 mouse(&v,&s,SDL_MOUSEBUTTONDOWN,25,(int)rail.y+5);CHECK(v.ui_scrubbing);e=(SDL_Event){0};e.type=SDL_WINDOWEVENT;e.window.event=SDL_WINDOWEVENT_FOCUS_LOST;(void)ss_workbench_event(&v,&s,&e);CHECK(!v.ui_scrubbing&&!v.dragging);
 unsigned q=v.physical.quantity;button(&v,&s,SS_WB_FIELD,false);ss_workbench_sync(&v,&s,1120,680);button(&v,&s,SS_WB_FIELD,true);CHECK(v.physical.quantity==q);
 after=cJSON_PrintUnformatted(v.history.root);CHECK(after&&!strcmp(before,after));free(before);free(after);
 const int sizes[][2]={{900,560},{1120,680},{1920,1080}};for(unsigned i=0;i<3;i++){ss_workbench_sync(&v,&s,sizes[i][0],sizes[i][1]);for(unsigned j=0;j<v.ordinary.count;j++){KitRenderRect b=v.ordinary.controls[j].bounds;CHECK(b.x>=0&&b.y>=0&&b.x+b.width<=sizes[i][0]&&b.y+b.height<=sizes[i][1]);}}

 history_shortcut_scope(&v, &s);
 history_takeover(&v, &s);
 history_publication(&c, &v, &s, study);
 ss_study_controller_destroy(&c);
 ss_history_destroy(&v.history);ss_study_destroy(&v.study);ss_inspection_destroy(&s);free(study);free(history);printf("PASS 2D workbench UI checks=%u\n",checks);return 0;}
