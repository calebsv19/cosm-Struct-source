#define _POSIX_C_SOURCE 200809L
#include "../src/desktop/study_controller.h"
#include "../src/input/navigation.h"
#include "../src/ui/controls.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
static unsigned checks;
#define CHECK(v) do{if(!(v)){fprintf(stderr,"failed %d: %s\n",__LINE__,#v);abort();}checks++;}while(0)
#include "study_l3_checks.h"
static void nap(void){struct timespec t={0,5000000};nanosleep(&t,NULL);}
static char *read_file(const char *path){FILE *f=fopen(path,"rb");CHECK(f);fseek(f,0,SEEK_END);long n=ftell(f);rewind(f);char *v=calloc((size_t)n+1,1);CHECK(fread(v,1,(size_t)n,f)==(size_t)n);fclose(f);return v;}
static void key(SSWorkbenchView *v,const SSInspection *s,int code){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=code;ss_navigation_event(v,s,&e);}
static double field(const cJSON *v,const char *key){const cJSON *n=cJSON_GetObjectItemCaseSensitive(v,key);CHECK(cJSON_IsNumber(n));return n->valuedouble;}
static void near(double a,double b){CHECK(fabs(a-b)<1e-8*fmax(1,fabs(b)));}
static void wait_reader(SSStudyController *c,SSWorkbenchView *v,SSInspection *s){unsigned i;for(i=0;i<4000&&(c->pending||c->reader.pid>0||c->reader.out_fd>2);i++){ss_study_controller_poll(c,v,s);nap();}CHECK(i<4000);}
static void refresh_accepted_study(SSStudyController *c, SSWorkbenchView *v,
                                   SSInspection *s, const char *workspace) {
    ss_study_controller_open(c, v, workspace, "frames", "read");
    wait_reader(c, v, s);
    CHECK(!strcmp(ss_string(s->root, "case_id"), "base"));
    key(v, s, SDLK_PAGEDOWN);
    ss_study_controller_action(c, v, s);
    CHECK(!strcmp(ss_string(s->root, "case_id"), "double"));
    key(v, s, SDLK_b);
    ss_study_controller_action(c, v, s);
    CHECK(v->study.baseline_mode && v->study.selected == 1);
    CHECK(!strcmp(ss_string(s->root, "case_id"), "base"));

    v->physical.results = false;
    v->show_cases = false;
    v->show_comparison = true;
    v->study.shared = false;
    v->inspector_scroll = 7;
    CHECK(ss_view_pan(&v->view, 17, 23));
    float pan = v->view.camera.pan_x;
    float zoom = v->view.camera.zoom;
    unsigned accepted = c->accepted_completions;

    ss_study_controller_open(c, v, workspace, "frames", "read");
    wait_reader(c, v, s);
    CHECK(c->accepted_completions == accepted + 1);
    CHECK(v->study.baseline_mode && v->study.selected == 1 && !v->study.shared);
    CHECK(!strcmp(ss_string(s->root, "case_id"), "base"));
    CHECK(!v->physical.results && !v->show_cases && v->show_comparison);
    CHECK(v->inspector_scroll == 7 && v->view.camera.pan_x == pan && v->view.camera.zoom == zoom);
    CHECK(!strcmp(v->job_status, "Study frames: completed"));

    key(v, s, SDLK_b);
    ss_study_controller_action(c, v, s);
    CHECK(!strcmp(ss_string(s->root, "case_id"), "double"));
    printf("Accepted study refresh preserved display and completion state\n");
}

static void drawer_handoff(SSStudyController *c, SSWorkbenchView *v,
                           SSInspection *s, const char *workspace) {
    ss_study_controller_open(c, v, workspace, "frames", "read");
    wait_reader(c, v, s);
    CHECK(!strcmp(ss_string(s->root, "case_id"), "base"));
    key(v, s, SDLK_PAGEDOWN);
    ss_study_controller_action(c, v, s);
    CHECK(!strcmp(ss_string(s->root, "case_id"), "double"));
    ss_workbench_ui_controller(v, c);
    ss_workbench_sync(v, s, 1180, 740);
    const cJSON *drawer = v->study.root;
    const cJSON *snapshot = s->root;
    unsigned generation = s->generation;
    unsigned accepted = c->accepted_completions;
    SDL_Event press = {.type = SDL_MOUSEBUTTONDOWN};
    press.button.button = SDL_BUTTON_LEFT;
    press.button.x = 905;
    press.button.y = 305;
    CHECK(ss_workbench_event(v, s, &press));
    CHECK(v->ordinary.interaction.captured_id == SS_WB_CASE);

    ss_study_controller_open(c, v, workspace, "l5_empty", "read");
    CHECK(v->study.root == drawer && s->root == snapshot && strstr(v->job_status, "Loading"));
    wait_reader(c, v, s);
    ss_workbench_ui_controller(v, c);
    press.type = SDL_MOUSEBUTTONUP;
    (void)ss_workbench_event(v, s, &press);
    ss_study_controller_action(c, v, s);
    bool retained = v->study.root == drawer && s->root == snapshot &&
        s->generation == generation && c->accepted_completions == accepted;
    bool terminal = strstr(v->job_status, "l5_empty") && strstr(v->job_status, "no completed case");
    printf("Structural L5 empty_keeps_accepted=%d empty_terminal_status=%d stale_release_ignored=%d\n",
           retained, terminal, !strcmp(ss_string(s->root, "case_id"), "double"));
    fflush(stdout);
    CHECK(retained && terminal);
    CHECK(!strcmp(ss_string(s->root, "case_id"), "double"));
    key(v, s, SDLK_PAGEUP);
    ss_study_controller_action(c, v, s);
    CHECK(!strcmp(ss_string(s->root, "case_id"), "base"));

    ss_study_controller_open(c, v, workspace, "l5_missing", "read");
    wait_reader(c, v, s);
    CHECK(!strcmp(ss_string(s->root, "request_id"), "frames"));
    CHECK(strstr(v->job_status, "refused") && strstr(v->job_status, "retained"));

    ss_study_controller_open(c, v, workspace, "panels", "read");
    wait_reader(c, v, s);
    CHECK(!strcmp(ss_string(s->root, "request_id"), "panels"));
    CHECK(!strcmp(ss_string(cJSON_GetObjectItemCaseSensitive(v->study.root, "request"),
                            "request_id"), "panels"));
    CHECK(strstr(v->job_status, "panels"));
}
int main(int argc,char **argv){CHECK(argc==5);char path[4096],workspace[4096];snprintf(workspace,sizeof(workspace),"%s/workspace",argv[1]);SSWorkbenchView view;ss_workbench_view_init(&view);SSInspection s={0};snprintf(path,sizeof(path),"%s/frames.json",argv[1]);char *raw=read_file(path);CHECK(ss_study_replace(&view.study,raw,strlen(raw)));CHECK(ss_study_show(&view.study,&s,0));free(raw);ss_workbench_sync(&view,&s,1180,740);SSRange shared=ss_study_range(&view.study,&s,2);near(shared.high,1000);float zoom=view.view.camera.zoom,pan=view.view.camera.pan_x;strcpy(view.selection.kind,"members");strcpy(view.selection.id,"beam");SSStudyController c;ss_study_controller_init(&c,argv[3],argv[2]);key(&view,&s,SDLK_PAGEDOWN);CHECK(view.study_action==1);ss_study_controller_action(&c,&view,&s);CHECK(!strcmp(ss_string(s.root,"case_id"),"double"));ss_workbench_sync(&view,&s,1180,740);CHECK(!strcmp(view.selection.id,"beam"));near(view.view.camera.zoom,zoom);near(view.view.camera.pan_x,pan);cJSON *comparison=ss_study_comparison(&view.study,&s,&view.selection,2);near(field(comparison,"matched_location_delta"),500);near(field(cJSON_GetObjectItemCaseSensitive(comparison,"strain_energy_j"),"ratio"),4);cJSON_Delete(comparison);key(&view,&s,SDLK_b);ss_study_controller_action(&c,&view,&s);CHECK(!strcmp(ss_string(s.root,"case_id"),"base"));key(&view,&s,SDLK_b);ss_study_controller_action(&c,&view,&s);CHECK(!strcmp(ss_string(s.root,"case_id"),"double"));key(&view,&s,SDLK_s);ss_study_controller_action(&c,&view,&s);CHECK(!view.study.shared);near(ss_study_range(&view.study,&s,2).high,1000);key(&view,&s,SDLK_g);ss_study_controller_action(&c,&view,&s);CHECK(!strcmp(view.selection.id,"beam"));
 snprintf(path,sizeof(path),"%s/zero.json",argv[1]);raw=read_file(path);CHECK(ss_study_replace(&view.study,raw,strlen(raw)));CHECK(ss_study_show(&view.study,&s,1));free(raw);comparison=ss_study_comparison(&view.study,&s,&view.selection,2);CHECK(cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(comparison,"strain_energy_j"),"ratio")));cJSON_Delete(comparison);
 snprintf(path,sizeof(path),"%s/panels.json",argv[1]);raw=read_file(path);CHECK(ss_study_replace(&view.study,raw,strlen(raw)));free(raw);strcpy(view.selection.kind,"integration_points");strcpy(view.selection.id,"panel:q:0:0");view.selection.point=0;CHECK(ss_study_show(&view.study,&s,1));comparison=ss_study_comparison(&view.study,&s,&view.selection,3);CHECK(cJSON_IsNumber(cJSON_GetObjectItemCaseSensitive(comparison,"matched_location_delta")));cJSON_Delete(comparison);CHECK(ss_study_show(&view.study,&s,2));comparison=ss_study_comparison(&view.study,&s,&view.selection,3);CHECK(cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(comparison,"matched_location_delta")));CHECK(cJSON_IsObject(cJSON_GetObjectItemCaseSensitive(comparison,"strain_energy_j")));cJSON_Delete(comparison);CHECK(ss_study_show(&view.study,&s,3));comparison=ss_study_comparison(&view.study,&s,&view.selection,6);CHECK(cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(comparison,"matched_location_delta")));cJSON_Delete(comparison);
 snprintf(path,sizeof(path),"%s/mixed.json",argv[1]);raw=read_file(path);CHECK(ss_study_replace(&view.study,raw,strlen(raw)));free(raw);CHECK(ss_study_show(&view.study,&s,1));comparison=ss_study_comparison(&view.study,&s,&view.selection,0);CHECK(cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(comparison,"strain_energy_j")));cJSON_Delete(comparison);unsigned generation=s.generation;CHECK(!ss_study_replace(&view.study,"{}",2));CHECK(s.generation==generation);
 // Pending prefix cannot silently replace a visible prior result.
 CHECK(!ss_study_show(&view.study,&s,64));CHECK(s.generation==generation);
 // Stage a real completed reply without publishing it. A fixed sleep/poll
 // count can publish the old selection before this transition on a busy host.
 char delayed[4096];snprintf(delayed,sizeof(delayed),"%s/delayed.py",argv[1]);
 ss_study_controller_destroy(&c);ss_study_controller_init(&c,delayed,argv[2]);
 unsigned delayed_generation=s.generation;
 ss_study_controller_open(&c,&view,workspace,"frames","read");
 ss_study_controller_poll(&c,&view,&s);
 for(unsigned i=0;i<4000&&!c.reader.done;i++){ss_async_poll(&c.reader);nap();}
 CHECK(c.reader.done);CHECK(c.reader.exit_code==0);CHECK(c.reader.out_size>0);
 CHECK(s.generation==delayed_generation);CHECK(c.discarded_completions==0);
 ss_study_controller_open(&c,&view,workspace,"panels","read");
 wait_reader(&c,&view,&s);CHECK(c.discarded_completions>=1);
 CHECK(!strcmp(ss_string(s.root,"request_id"),"panels"));ss_study_controller_destroy(&c);
 // Actual worker, native solve, asynchronous UI events and cooperative cancel.
 ss_study_controller_init(&c,argv[3],argv[2]);KitRenderContext render;CHECK(kit_render_context_init(&render,KIT_RENDER_BACKEND_NULL,CORE_THEME_PRESET_DARK_DEFAULT,CORE_FONT_PRESET_DAW_DEFAULT).code==CORE_OK);
 for(int mode=0;mode<2;mode++){char id[96],study[128];snprintf(id,sizeof(id),"ui_%s_%s",mode?"cancel":"run",argv[4]);snprintf(study,sizeof(study),"studies/%s.json",id);ss_study_controller_open(&c,&view,workspace,study,"validate");wait_reader(&c,&view,&s);CHECK(strlen(c.validated_sha)==64);key(&view,&s,SDLK_RETURN);ss_study_controller_action(&c,&view,&s);CHECK(c.worker.pid>0);pid_t pid=c.worker.pid;key(&view,&s,SDLK_RETURN);ss_study_controller_action(&c,&view,&s);CHECK(c.worker.pid==pid);unsigned active_frames=0;bool cancelled=false;unsigned i;
  for(i=0;i<10000&&(c.worker.pid>0||c.worker.out_fd>2||c.pending||c.reader.pid>0||c.reader.out_fd>2);i++){ss_study_controller_poll(&c,&view,&s);ss_workbench_sync(&view,&s,1180+(int)(i%2)*20,740);if(c.worker.pid>0){SDL_Event event={0};event.type=SDL_MOUSEBUTTONDOWN;event.button.button=SDL_BUTTON_RIGHT;event.button.x=(int)view.view.x+100;event.button.y=(int)view.view.y+100;ss_navigation_event(&view,&s,&event);event.type=SDL_MOUSEMOTION;event.motion.x=(int)view.view.x+101;event.motion.y=(int)view.view.y+100;event.motion.xrel=1;ss_navigation_event(&view,&s,&event);CHECK(ss_shell_draw_view(&render,&s,&view,1180,740));active_frames++;}
   snprintf(path,sizeof(path),"%s/runs/%s/cases/case0.json",workspace,id);if(mode&&!cancelled&&access(path,F_OK)==0&&c.worker.pid>0){key(&view,&s,SDLK_x);ss_study_controller_action(&c,&view,&s);cancelled=true;}nap();}
  CHECK(i<10000);CHECK(active_frames>2);CHECK(view.pan_events>2);CHECK(!strcmp(ss_string(s.root,"request_id"),id));const cJSON *run=cJSON_GetObjectItemCaseSensitive(view.study.root,"run");CHECK(!strcmp(ss_string(run,"status"),mode?"cancelled":"completed"));if(mode)CHECK(cancelled&&cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(run,"completed_cases"))<32);CHECK(c.worker.pid==0);key(&view,&s,SDLK_x);ss_study_controller_action(&c,&view,&s);snprintf(path,sizeof(path),"%s/runs/%s/CANCEL",workspace,id);CHECK(access(path,F_OK)!=0);key(&view,&s,SDLK_v);ss_study_controller_action(&c,&view,&s);CHECK(c.pending&&!c.validated_sha[0]);wait_reader(&c,&view,&s);CHECK(strlen(c.validated_sha)==64);
 }
 study_l3_checks(&c,&view,&s);
 drawer_handoff(&c, &view, &s, workspace);
 refresh_accepted_study(&c, &view, &s, workspace);
 CHECK(ss_study_controller_close(&c,&view,&s));ss_study_controller_destroy(&c);kit_render_context_shutdown(&render);ss_study_destroy(&view.study);ss_inspection_destroy(&s);
 // Bounded draining must avoid deadlock when stdout/stderr exceed presentation capacity.
 SSAsyncProcess process={0};char *args[]={"python3","-c","import sys;sys.stdout.write('x'*33554433);sys.stderr.write('y'*70000)",NULL};CHECK(ss_async_start(&process,args));for(unsigned i=0;i<4000&&!process.done;i++){ss_async_poll(&process);nap();}CHECK(process.done&&process.overflow);CHECK(process.out_size<=32u*1024u*1024u);CHECK(process.err_size<=64u*1024u);ss_async_dispose(&process);printf("study controls: %u checks passed\n",checks);return 0;}
