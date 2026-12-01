#include "../src/beam_lab/lab.h"
#include "../src/beam_view/layout.h"
#include <string.h>
#include "../src/scene_lab/lab.h"
#include <stdio.h>
#include <stdlib.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static bool mouse(SSLab *s,unsigned type,int x,int y,unsigned button){SDL_Event e={0};e.type=type;e.button.button=button;e.button.x=x;e.button.y=y;return ss_lab_event(s,&e);}
static bool key(SSLab *s,unsigned type,SDL_Keycode k){SDL_Event e={0};e.type=type;e.key.keysym.sym=k;return ss_lab_event(s,&e);}
static void cancel(SSLab *s){SDL_Event e={0};e.type=SDL_WINDOWEVENT;e.window.event=SDL_WINDOWEVENT_FOCUS_LOST;(void)ss_lab_event(s,&e);}
int main(void){
 SSLab *s=calloc(1,sizeof(*s));CHECK(s&&ss_lab_init(s));s->view.width=1400;s->view.height=900;
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,70,166,SDL_BUTTON_LEFT));CHECK(s->browser);
 CHECK(mouse(s,SDL_MOUSEBUTTONUP,70,100,SDL_BUTTON_LEFT));CHECK(s->browser);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,70,166,SDL_BUTTON_LEFT));cancel(s);(void)mouse(s,SDL_MOUSEBUTTONUP,70,166,SDL_BUTTON_LEFT);CHECK(s->browser);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,70,166,SDL_BUTTON_LEFT));SDL_Event wheel={0};wheel.type=SDL_MOUSEWHEEL;wheel.wheel.y=-1;CHECK(ss_lab_event(s,&wheel));CHECK(s->preset_scroll>0);(void)mouse(s,SDL_MOUSEBUTTONUP,70,166,SDL_BUTTON_LEFT);CHECK(s->browser);
 s->preset_scroll=0;ss_lab_ui_sync(s,1400,900);CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,70,166,SDL_BUTTON_LEFT));s->view.width=1280;(void)mouse(s,SDL_MOUSEBUTTONUP,70,166,SDL_BUTTON_LEFT);CHECK(s->browser);s->view.width=1400;cancel(s);
 CHECK(key(s,SDL_KEYDOWN,SDLK_TAB));CHECK(s->ordinary.interaction.focused_id==1);CHECK(key(s,SDL_KEYDOWN,SDLK_RETURN));CHECK(s->browser);CHECK(key(s,SDL_KEYUP,SDLK_RETURN));CHECK(!s->browser&&s->selected_preset==0);
 CHECK(key(s,SDL_KEYDOWN,SDLK_p));CHECK(s->browser);CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,70,166,SDL_BUTTON_LEFT));CHECK(mouse(s,SDL_MOUSEBUTTONUP,70,166,SDL_BUTTON_LEFT));CHECK(!s->browser&&s->selected_preset==0);
 bool ramp=s->ramping;CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,1200,620,SDL_BUTTON_LEFT));CHECK(s->ramping==ramp);CHECK(mouse(s,SDL_MOUSEBUTTONUP,1200,620,SDL_BUTTON_LEFT));CHECK(s->ramping!=ramp);
 CHECK(ss_lab_select(s,6));uint64_t epoch=s->requested.epoch;CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,1200,675,SDL_BUTTON_LEFT));CHECK(s->requested.epoch==epoch);CHECK(mouse(s,SDL_MOUSEBUTTONUP,1200,675,SDL_BUTTON_LEFT));CHECK(s->requested.epoch==epoch+1);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,1200,520,SDL_BUTTON_LEFT));CHECK(!s->ramping);CHECK(mouse(s,SDL_MOUSEBUTTONUP,1200,520,SDL_BUTTON_LEFT));CHECK(s->ramping&&s->plastic_ramp==2);
 CHECK(ss_lab_select(s,8));CHECK(!s->scene->sweeping);CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,1200,450,SDL_BUTTON_LEFT));CHECK(!s->scene->sweeping);CHECK(mouse(s,SDL_MOUSEBUTTONUP,1200,450,SDL_BUTTON_LEFT));CHECK(s->scene->sweeping);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,1200,450,SDL_BUTTON_LEFT));(void)mouse(s,SDL_MOUSEBUTTONDOWN,1200,450,SDL_BUTTON_RIGHT);(void)mouse(s,SDL_MOUSEBUTTONUP,1200,450,SDL_BUTTON_LEFT);CHECK(s->scene->sweeping);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,1200,450,SDL_BUTTON_LEFT));cancel(s);(void)mouse(s,SDL_MOUSEBUTTONUP,1200,450,SDL_BUTTON_LEFT);CHECK(s->scene->sweeping);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,1200,450,SDL_BUTTON_LEFT));CHECK(key(s,SDL_KEYDOWN,SDLK_r));CHECK(!s->scene->sweeping);(void)mouse(s,SDL_MOUSEBUTTONUP,1200,450,SDL_BUTTON_LEFT);CHECK(!s->scene->sweeping);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,1300,30,SDL_BUTTON_LEFT));CHECK(!s->browser);CHECK(mouse(s,SDL_MOUSEBUTTONUP,1300,30,SDL_BUTTON_LEFT));CHECK(s->browser);
 CHECK(ss_lab_select(s,9));CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,1200,520,SDL_BUTTON_LEFT));CHECK(!s->scene->sweeping);CHECK(mouse(s,SDL_MOUSEBUTTONUP,1200,520,SDL_BUTTON_LEFT));CHECK(s->scene->sweeping);
 /* Continuous force controls retain immediate, held-drag ownership. */
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,1200,225,SDL_BUTTON_LEFT));CHECK(s->scene->slider==1&&!s->scene->sweeping);CHECK(s->scene->force>0);(void)mouse(s,SDL_MOUSEBUTTONUP,1200,225,SDL_BUTTON_LEFT);CHECK(!s->scene->slider);
 SSSceneLab *scene=s->scene;bool surface=scene->requested_scene.surface;scene->requested_scene.surface=false;scene->requested_scene.vibration=true;scene->accepted_revision=scene->requested_revision-1;ss_scene_ui_sync(scene,1400,900);
 unsigned action=0;SDL_Event e={0};e.type=SDL_MOUSEBUTTONDOWN;e.button.button=SDL_BUTTON_LEFT;e.button.x=1200;e.button.y=520;(void)ss_ui_event(&scene->ordinary,&e,&action);CHECK(!action);e.type=SDL_MOUSEBUTTONUP;(void)ss_ui_event(&scene->ordinary,&e,&action);CHECK(!action);
 scene->requested_scene.vibration=false;scene->requested_scene.surface=surface;
 /* Regions remain disjoint across the supported logical window range. */
 const int sizes[][2]={{1280,860},{1400,900},{1920,1080},{2560,1440}};
 for(unsigned i=0;i<4;i++){int w=sizes[i][0],h=sizes[i][1];KitRenderRect v=ss_ui_viewport(w,h),hud=ss_ui_readouts(w,h);
  CHECK(v.width>0&&v.height>0);CHECK(v.y+v.height+16<=hud.y);CHECK(hud.y+hud.height<=h-68);CHECK(v.x+v.width+20<=w-390);CHECK(hud.x+hud.width==v.x+v.width);
  ss_scene_ui_sync(scene,w,h);for(unsigned j=0;j<scene->ordinary.count;j++){KitRenderRect b=scene->ordinary.controls[j].bounds;CHECK(b.x>=0&&b.y>=0&&b.x+b.width<=w&&b.y+b.height<=h);}
 }
 ss_scene_ui_sync(scene,1400,900);scene->slider=1;double force=scene->force;uint64_t revision=scene->requested_revision;
 ss_scene_ui_sync(scene,1280,860);CHECK(!scene->slider);CHECK(scene->force==force&&scene->requested_revision==revision);
 CHECK(ss_lab_select(s,0));ss_lab_ui_sync(s,1400,900);s->slider=1;s->view.dragging=true;s->preset_drag=true;revision=s->requested_revision;
 ss_lab_ui_sync(s,1280,860);CHECK(!s->slider&&!s->view.dragging&&!s->preset_drag);CHECK(s->requested_revision==revision);
 /* Recorded-history toolbar and held scrub share production geometry. */
 CHECK(ss_lab_select(s,3));s->view.width=1400;s->view.height=900;ss_beam_ui_sync(&s->view,1400,900);
 SSBeamHistory *before=malloc(sizeof(*before));CHECK(before);memcpy(before,s->view.history,sizeof(*before));
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,230,92,SDL_BUTTON_LEFT));CHECK(s->view.frame==0);CHECK(mouse(s,SDL_MOUSEBUTTONUP,230,92,SDL_BUTTON_LEFT));CHECK(s->view.frame==1);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,145,92,SDL_BUTTON_LEFT));CHECK(!s->view.playing);CHECK(mouse(s,SDL_MOUSEBUTTONUP,145,92,SDL_BUTTON_LEFT));CHECK(s->view.playing);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,380,92,SDL_BUTTON_LEFT));unsigned field=s->view.quantity;cancel(s);(void)mouse(s,SDL_MOUSEBUTTONUP,380,92,SDL_BUTTON_LEFT);CHECK(s->view.quantity==field);
 SSBeamLayout layout=ss_beam_layout(1400,900,s->view.history->model.fibers);
 CHECK(layout.beam.y+layout.beam.height<layout.map.y);CHECK(layout.map.y+layout.map.height<layout.chart.y);CHECK(layout.chart.height>0&&layout.chart.y+layout.chart.height<layout.timeline.y);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,31,(int)layout.timeline.y+10,SDL_BUTTON_LEFT));CHECK(s->view.scrubbing&&!s->view.playing&&s->view.frame==0);
 SDL_Event motion={0};motion.type=SDL_MOUSEMOTION;motion.motion.x=1600;motion.motion.y=10;CHECK(ss_lab_event(s,&motion));CHECK(s->view.frame+1==s->view.history->count);
 (void)mouse(s,SDL_MOUSEBUTTONUP,1600,10,SDL_BUTTON_LEFT);CHECK(!s->view.scrubbing);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,31,(int)layout.map.y+1,SDL_BUTTON_LEFT));CHECK(s->view.section==0&&s->view.fiber==0);
 size_t fiber=s->view.fiber;CHECK(!mouse(s,SDL_MOUSEBUTTONDOWN,40,(int)layout.chart.y+20,SDL_BUTTON_LEFT));CHECK(s->view.fiber==fiber);
 (void)mouse(s,SDL_MOUSEBUTTONDOWN,31,(int)layout.timeline.y+10,SDL_BUTTON_LEFT);ss_beam_ui_sync(&s->view,1280,860);CHECK(!s->view.scrubbing);
 ss_beam_ui_sync(&s->view,1400,900);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,31,(int)layout.timeline.y+10,SDL_BUTTON_LEFT));CHECK(s->view.scrubbing);CHECK(key(s,SDL_KEYDOWN,SDLK_RIGHT));CHECK(!s->view.scrubbing);
 /* Retire the old pan when the timeline takes over and consume the final release. */
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,80,180,SDL_BUTTON_RIGHT));
 CHECK(s->view.dragging);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,31,(int)layout.timeline.y+10,SDL_BUTTON_LEFT));
 bool exclusive=!s->view.dragging;
 (void)mouse(s,SDL_MOUSEBUTTONUP,80,180,SDL_BUTTON_RIGHT);
 bool stale_kept_capture=s->view.scrubbing;
 (void)mouse(s,SDL_MOUSEBUTTONUP,1600,10,SDL_BUTTON_LEFT);
 bool release_seeks=s->view.frame+1==s->view.history->count;
 const unsigned old_quantity=s->view.quantity;
 SDL_Event chord={.type=SDL_KEYDOWN};
 chord.key.keysym.sym=SDLK_RIGHTBRACKET;
 chord.key.keysym.mod=KMOD_GUI;
 (void)ss_lab_event(s,&chord);
 printf("beam exclusive=%d stale_kept_capture=%d release_seeks=%d command_ignored=%d\n",
        exclusive,stale_kept_capture,release_seeks,s->view.quantity==old_quantity);
 CHECK(exclusive&&stale_kept_capture&&release_seeks&&s->view.quantity==old_quantity);
 CHECK(!memcmp(before,s->view.history,sizeof(*before)));free(before);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,31,(int)layout.timeline.y+10,SDL_BUTTON_LEFT));CHECK(s->view.scrubbing);CHECK(key(s,SDL_KEYDOWN,SDLK_p));CHECK(s->browser&&!s->view.scrubbing);CHECK(ss_lab_select(s,3));
 s->view.width=1400;s->view.height=900;ss_beam_ui_sync(&s->view,1400,900);
 CHECK(mouse(s,SDL_MOUSEBUTTONDOWN,1300,30,SDL_BUTTON_LEFT));CHECK(!s->browser);CHECK(mouse(s,SDL_MOUSEBUTTONUP,1300,30,SDL_BUTTON_LEFT));CHECK(s->browser);
 ss_lab_destroy(s);free(s);printf("PASS ordinary experiment controls checks=%u\n",checks);return 0;
}
