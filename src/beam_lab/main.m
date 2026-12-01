#include "../app/profile.h"
#import <Cocoa/Cocoa.h>
#include <SDL2/SDL_vulkan.h>
#include "vk_renderer.h"
#include "lab.h"
#include "../desktop/reader_bridge.h"
#include "../desktop/native_proof.h"
#include "../softening_beam/lab.h"
#include "../plastic_frame/lab.h"
#include "../plastic_frame/proof.h"
#include "../material_experiments/proof.h"
#include "../scene_lab/lab.h"
#include "../scene_lab/proof.h"
#include "../scene_lab/surface_proof.h"
#include "../scene_lab/vibration_proof.h"
#include "live_proof.h"
#include "kit_ui_window_sdl.h"
#include "plastic_proof.h"
#include "thermoplastic_proof.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
static bool write_json(const char *path,const SSLab *lab){if(!path)return true;cJSON *o=ss_lab_readback(lab);char *bytes=cJSON_PrintUnformatted(o);FILE *file=bytes?fopen(path,"wb"):NULL;bool ok=false;if(file){ok=fputs(bytes,file)>=0;if(fclose(file))ok=false;}free(bytes);cJSON_Delete(o);return ok;}
static void cancel_input(SSLab *lab) {
 ss_ui_cancel(&lab->view.ordinary);
 ss_ui_cancel(&lab->ordinary);
 lab->view.scrubbing=lab->view.dragging=false;
 lab->slider=0;
 lab->preset_drag=false;
 if(lab->scene){ss_ui_cancel(&lab->scene->ordinary);lab->scene->slider=0;}
 ss_pf_cancel(lab->plastic_frame);
 if(lab->softening_beam){
  ss_ui_cancel(&lab->softening_beam->ordinary);
  lab->softening_beam->slider=false;
 }
}
static void open_history(SSLab *lab){
 const char *path=ss_pick_document("Open a recorded beam history JSON");
 if(!path)return;
 if(strlen(path)>=sizeof(lab->history_path)){snprintf(lab->view.notice,sizeof(lab->view.notice),"History path is too long; previous history retained");return;}
 if(ss_beam_view_open(&lab->view,path))snprintf(lab->history_path,sizeof(lab->history_path),"%s",path);
}
static void click(int x,int y,bool release){SDL_Event e={0};e.type=release?SDL_MOUSEBUTTONUP:SDL_MOUSEBUTTONDOWN;e.button.button=SDL_BUTTON_LEFT;e.button.x=x;e.button.y=y;SDL_PushEvent(&e);}
static void key(SDL_Keycode k){SDL_Event e={0};e.type=SDL_KEYDOWN;e.key.keysym.sym=k;SDL_PushEvent(&e);}
static void proof(unsigned frame,SSLab *lab){
 int start=lab->view.width-345;
 if(frame==1&&lab->browser){click(70,190,false);click(70,190,true);}
 if(frame==4)click(start+142,225,false);
 if(frame==5){SDL_Event e={0};e.type=SDL_MOUSEMOTION;e.motion.x=start+200;e.motion.y=225;SDL_PushEvent(&e);}
 if(frame==6)click(start+200,225,true);
 if(frame==8)click(start+70,345,false);
 if(frame==9){SDL_Event e={0};e.type=SDL_MOUSEMOTION;e.motion.x=start+190;e.motion.y=345;SDL_PushEvent(&e);}
 if(frame==10)click(start+190,345,true);
 if(frame==12)key(SDLK_SPACE);if(frame==16)key(SDLK_SPACE);
 if(frame==18)key(SDLK_r);
 if(frame==21){click(start+171,225,false);click(start+171,225,true);}
 if(frame==23){click(start+228,345,false);click(start+228,345,true);}
}
int ss_lab_main(int argc,char **argv){@autoreleasepool{
 int window_width=1400,window_height=900;
 unsigned frames=0,preset=SS_LAB_PRESETS;bool scripted=false,softening_proof=false,material_proof=false,plastic_frame_proof=false,plastic_proof=false,thermoplastic_proof=false,scene_proof=false,surface_proof=false,vibration_proof=false;const char *readback=NULL,*capture=NULL,*live_root=NULL,*scene_path=NULL;
 for(int i=1;i<argc;i++){const char *option=argv[i];if(!strcmp(option,"--lab")||!strncmp(option,"-psn_",5))continue;if(!strcmp(option,"--lab-proof")){scripted=true;continue;}if(i+1>=argc)return 2;const char *value=argv[++i];
  if(!strcmp(option,"--softening-beam-proof")){live_root=value;softening_proof=true;}else if(!strcmp(option,"--material-proof")){live_root=value;material_proof=true;}else if(!strcmp(option,"--plastic-frame-proof")){live_root=value;plastic_frame_proof=true;}else if(!strcmp(option,"--vibration-proof")){live_root=value;vibration_proof=true;}else if(!strcmp(option,"--surface-proof")){live_root=value;surface_proof=true;}else if(!strcmp(option,"--scene-proof")){live_root=value;scene_proof=true;}else if(!strcmp(option,"--scene"))scene_path=value;else if(!strcmp(option,"--lab-thermoplastic-proof")){live_root=value;thermoplastic_proof=true;}else if(!strcmp(option,"--lab-plastic-proof")){live_root=value;plastic_proof=true;}else if(!strcmp(option,"--lab-live-proof"))live_root=value;else if(!strcmp(option,"--readback"))readback=value;else if(!strcmp(option,"--capture"))capture=value;
  else if(!strcmp(option,"--window-width")||!strcmp(option,"--window-height")){char *end;long n=strtol(value,&end,10);bool width=!strcmp(option,"--window-width");if(!*value||*end||n<(width?1280:860)||n>4096)return 2;if(width)window_width=(int)n;else window_height=(int)n;}
  else if(!strcmp(option,"--frames")||!strcmp(option,"--lab-preset")){char *end;unsigned long n=strtoul(value,&end,10);if(!*value||*end||n>(!strcmp(option,"--frames")?1000000:SS_LAB_PRESETS-1))return 2;if(!strcmp(option,"--frames"))frames=(unsigned)n;else preset=(unsigned)n;}
  else return 2;
 }
 SSLab lab;if(!ss_lab_init(&lab))return 2;if(preset<SS_LAB_PRESETS&&!ss_lab_select(&lab,preset)){ss_lab_destroy(&lab);return 2;}
 if(scene_path&&!ss_lab_scene_open(&lab,scene_path)){ss_lab_destroy(&lab);return 2;}
 if(SDL_Init(SDL_INIT_VIDEO)){ss_lab_destroy(&lab);return 2;}
 SDL_Window *window=SDL_CreateWindow(SS_APP_DISPLAY_NAME " | Beam Experiments",SDL_WINDOWPOS_CENTERED,SDL_WINDOWPOS_CENTERED,window_width,window_height,SDL_WINDOW_VULKAN|SDL_WINDOW_RESIZABLE|SDL_WINDOW_ALLOW_HIGHDPI);
 VkRenderer renderer;KitRenderContext ui;bool backend=false,kit=false;int code=2;if(!window){fprintf(stderr,"Structural UI window: %s\n",SDL_GetError());goto done;}
 SDL_SetWindowMinimumSize(window,1280,860);[NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];[NSApp activateIgnoringOtherApps:YES];SDL_RaiseWindow(window);
 VkRendererConfig config;vk_renderer_config_set_defaults(&config);config.enable_validation=getenv("SS_UI_VALIDATION")?VK_TRUE:VK_FALSE;if(vk_renderer_init(&renderer,window,&config)!=VK_SUCCESS){fprintf(stderr,"Structural UI Vulkan initialization failed\n");goto done;}backend=true;
 if(kit_render_context_init(&ui,KIT_RENDER_BACKEND_VULKAN,CORE_THEME_PRESET_DARK_DEFAULT,CORE_FONT_PRESET_DAW_DEFAULT).code!=CORE_OK)goto done;kit=true;
 for(int i=0;i<CORE_FONT_ROLE_COUNT;i++){ui.font.roles[i].primary_path=SS_GUI_FONT;ui.font.roles[i].fallback_path=SS_GUI_FONT;}
 if(kit_render_attach_external_backend(&ui,&renderer).code!=CORE_OK)goto done;
 FILE *trace=NULL;char trace_path[4096];if(live_root){snprintf(trace_path,sizeof(trace_path),"%s/frames.jsonl",live_root);trace=fopen(trace_path,"wb");if(!trace)goto done;}
 bool running=true,mouse_captured=false;unsigned submitted=0;uint64_t previous=SDL_GetPerformanceCounter(),started=previous;code=0;
 while(running){SDL_Event e;while(SDL_PollEvent(&e)){
  /* Proof drivers enqueue gestures with windowID0. Ignore physical input in
   * proof mode so another desktop task cannot change the selected experiment. */
  if(live_root&&((e.type==SDL_KEYDOWN||e.type==SDL_KEYUP)?e.key.windowID!=0:(e.type==SDL_MOUSEMOTION)?e.motion.windowID!=0:(e.type==SDL_MOUSEBUTTONDOWN||e.type==SDL_MOUSEBUTTONUP)?e.button.windowID!=0:e.type==SDL_MOUSEWHEEL?e.wheel.windowID!=0:false))continue;
  if(e.type==SDL_QUIT||(e.type==SDL_KEYDOWN&&e.key.keysym.sym==SDLK_ESCAPE)){running=false;continue;}
  if(kit_ui_window_event_invalidates_sdl(&e))cancel_input(&lab);
  bool command=e.type==SDL_KEYDOWN&&!e.key.repeat&&(e.key.keysym.mod&KMOD_GUI);
  bool reload=e.type==SDL_KEYDOWN&&!e.key.repeat&&!(e.key.keysym.mod&KMOD_GUI)&&e.key.keysym.sym==SDLK_F5;
  if(command&&(e.key.keysym.sym==SDLK_s||e.key.keysym.sym==SDLK_o)&&!lab.history_mode){
   cancel_input(&lab);
   if(mouse_captured){SDL_CaptureMouse(SDL_FALSE);mouse_captured=false;}
   ss_scene_dialog(&lab,e.key.keysym.sym==SDLK_s);
   ss_discard_modal_input();
   continue;
  }
  if(reload)cancel_input(&lab);
  if(reload&&lab.plastic_frame_mode){ss_pf_open(&lab,lab.plastic_frame->path);continue;}
  if(reload&&!lab.scene_mode&&lab.material_document){ss_lab_material_open(&lab,lab.material_path);continue;}
  if(reload&&lab.scene_mode){ss_ui_cancel(&lab.ordinary);if(lab.scene)ss_ui_cancel(&lab.scene->ordinary);ss_scene_lab_open(lab.scene,lab.scene->path);continue;}
  if(command&&e.key.keysym.sym==SDLK_o&&lab.history_mode&&!lab.browser){
   cancel_input(&lab);
   if(mouse_captured){SDL_CaptureMouse(SDL_FALSE);mouse_captured=false;}
   open_history(&lab);
   continue;
  }
  if(reload&&lab.history_mode)ss_beam_view_open(&lab.view,lab.history_path);else ss_lab_event(&lab,&e);
 }
 if(mouse_captured!=(lab.slider!=0||lab.preset_drag||lab.view.scrubbing||lab.view.dragging||(lab.scene_mode&&lab.scene&&lab.scene->slider!=0)||(lab.plastic_frame_mode&&lab.plastic_frame&&lab.plastic_frame->slider))){mouse_captured=lab.slider!=0||lab.preset_drag||lab.view.scrubbing||lab.view.dragging||(lab.scene_mode&&lab.scene&&lab.scene->slider!=0)||(lab.plastic_frame_mode&&lab.plastic_frame&&lab.plastic_frame->slider);SDL_CaptureMouse(mouse_captured?SDL_TRUE:SDL_FALSE);}
 if(!running)break;uint64_t now=SDL_GetPerformanceCounter();ss_lab_poll(&lab);ss_lab_advance(&lab,(double)(now-previous)/SDL_GetPerformanceFrequency());previous=now;
 int w,h,dw,dh;SDL_GetWindowSize(window,&w,&h);SDL_Vulkan_GetDrawableSize(window,&dw,&dh);
 if(!ss_native_drawable(SDL_GetWindowFlags(window),w,h,dw,dh)){SDL_Delay(30);continue;}
 vk_renderer_set_logical_size(&renderer,(float)w,(float)h);if(!ss_lab_draw(&ui,&lab,w,h)){fprintf(stderr,"Structural UI frame derivation failed (%d x %d)\n",w,h);code=2;break;}submitted++;
 if(scripted)proof(submitted,&lab);
 if(capture&&submitted==30&&vk_renderer_request_capture(&renderer,capture)!=VK_SUCCESS){code=2;break;}
 if(live_root){char snapshot[4096]={0};running=softening_proof?ss_sb_proof(&lab,(double)(now-started)/SDL_GetPerformanceFrequency(),live_root,trace,snapshot):material_proof?ss_material_proof(&lab,(double)(now-started)/SDL_GetPerformanceFrequency(),live_root,trace,snapshot):plastic_frame_proof?ss_pf_proof(lab.plastic_frame,w,(double)(now-started)/SDL_GetPerformanceFrequency(),live_root,trace,snapshot):vibration_proof?ss_vibration_proof(lab.scene,w,(double)(now-started)/SDL_GetPerformanceFrequency(),live_root,trace,snapshot):surface_proof?ss_surface_proof(lab.scene,w,(double)(now-started)/SDL_GetPerformanceFrequency(),live_root,trace,snapshot):scene_proof?ss_scene_proof(lab.scene,w,(double)(now-started)/SDL_GetPerformanceFrequency(),live_root,trace,snapshot):(thermoplastic_proof?ss_lab_thermoplastic_proof:plastic_proof?ss_lab_plastic_proof:ss_lab_live_proof)(&lab,(double)(now-started)/SDL_GetPerformanceFrequency(),live_root,trace,snapshot);if(snapshot[0]&&vk_renderer_request_capture(&renderer,snapshot)!=VK_SUCCESS){code=2;break;}}
 if(frames&&submitted>=frames)running=false;SDL_Delay(16);
 }
 if(trace&&fclose(trace))code=2;
 if(!write_json(readback,&lab))code=2;
 done:if(backend)vk_renderer_wait_idle(&renderer);if(kit)kit_render_context_shutdown(&ui);if(backend)vk_renderer_shutdown(&renderer);if(window)SDL_DestroyWindow(window);SDL_Quit();ss_lab_destroy(&lab);return code;
}}
