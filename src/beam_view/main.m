#include "../app/profile.h"
#import <Cocoa/Cocoa.h>
#include <SDL2/SDL_vulkan.h>
#include "vk_renderer.h"
#include "view.h"
#include "layout.h"
#include "../desktop/reader_bridge.h"
#include "../desktop/native_proof.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
static bool write_readback(const char *path,const SSBeamView *v){
 if(!path)return true;cJSON *r=ss_beam_readback(v);char *bytes=ss_beam_print(r);FILE *f=bytes?fopen(path,"wb"):NULL;bool ok=false;
 if(f){ok=fputs(bytes,f)>=0;if(fclose(f))ok=false;}free(bytes);cJSON_Delete(r);return ok;
}
static void key(SDL_Keycode k){SDL_Event event={0};event.type=SDL_KEYDOWN;event.key.keysym.sym=k;SDL_PushEvent(&event);}
static void gestures(unsigned frame,SSBeamView *v,SDL_Window *window){
 if(frame==1){key(SDLK_RIGHT);key(SDLK_RIGHTBRACKET);key(SDLK_DOWN);key(SDLK_PAGEDOWN);}
 if(frame==3){key(SDLK_END);key(SDLK_RIGHTBRACKET);SDL_SetWindowSize(window,1380,940);}
 if(frame==5){SDL_Event event={0};event.type=SDL_MOUSEBUTTONDOWN;event.button.button=SDL_BUTTON_LEFT;event.button.x=50;event.button.y=(int)(ss_beam_layout(v->width,v->height,v->history->model.fibers).map.y+4);SDL_PushEvent(&event);key(SDLK_LEFT);}
 if(frame==7){key(SDLK_d);key(SDLK_EQUALS);key(SDLK_s);key(SDLK_SPACE);}
 if(frame==9){key(SDLK_SPACE);key(SDLK_END);key(SDLK_d);key(SDLK_f);}
}
int ss_beam_main(int argc,char **argv){@autoreleasepool{
 int window_width=1320,window_height=900;
 const char *path=NULL,*readback=NULL,*capture=NULL;unsigned frames=0,initial_frame=0,initial_field=0;double initial_magnification=10;bool scripted=false;SSBeamView view;ss_beam_view_init(&view);
 for(int i=1;i<argc;i++){
  const char *option=argv[i];if(!strcmp(option,"--beam-proof")){scripted=true;continue;}
  if(i+1>=argc)return 2;const char *value=argv[++i];
  if(!strcmp(option,"--beam-history"))path=value;
  else if(!strcmp(option,"--readback"))readback=value;
  else if(!strcmp(option,"--capture"))capture=value;
  else if(!strcmp(option,"--window-width")||!strcmp(option,"--window-height")){char *end;long n=strtol(value,&end,10);bool width=!strcmp(option,"--window-width");if(!*value||*end||n<(width?1120:860)||n>4096)return 2;if(width)window_width=(int)n;else window_height=(int)n;}
  else if(!strcmp(option,"--increment")||!strcmp(option,"--field")){char *end=NULL;unsigned long n=strtoul(value,&end,10);if(!*value||*end||n>=(!strcmp(option,"--field")?SS_BEAM_QUANTITIES:SS_BEAM_STEPS))return 2;if(!strcmp(option,"--field"))initial_field=(unsigned)n;else initial_frame=(unsigned)n;}
  else if(!strcmp(option,"--magnification")){char *end=NULL;initial_magnification=strtod(value,&end);if(!*value||*end||!isfinite(initial_magnification)||initial_magnification<.001||initial_magnification>10000)return 2;}
  else if(!strcmp(option,"--frames")){char *end=NULL;unsigned long n=strtoul(value,&end,10);if(!*value||*end||n>1000000)return 2;frames=(unsigned)n;}
  else return 2;
 }
 if(!path||!ss_beam_view_open(&view,path)){fprintf(stderr,"Beam history: %s\n",view.notice);ss_beam_view_destroy(&view);return 2;}
 if(initial_frame>=view.history->count){ss_beam_view_destroy(&view);return 2;}view.frame=initial_frame;view.cursor=initial_frame;view.quantity=initial_field;view.magnification=initial_magnification;
 char *current=strdup(path);if(!current){ss_beam_view_destroy(&view);return 2;}
 if(SDL_Init(SDL_INIT_VIDEO)!=0){free(current);ss_beam_view_destroy(&view);return 2;}
 SDL_Window *window=SDL_CreateWindow(SS_APP_DISPLAY_NAME " | Plasticity and Thermal Beam",SDL_WINDOWPOS_CENTERED,SDL_WINDOWPOS_CENTERED,window_width,window_height,SDL_WINDOW_VULKAN|SDL_WINDOW_RESIZABLE|SDL_WINDOW_ALLOW_HIGHDPI);
 VkRenderer renderer;KitRenderContext ui;bool backend=false,kit=false;int code=2;if(!window)goto done;
 SDL_SetWindowMinimumSize(window,1120,860);[NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];[NSApp activateIgnoringOtherApps:YES];SDL_RaiseWindow(window);
 VkRendererConfig config;vk_renderer_config_set_defaults(&config);config.enable_validation=getenv("SS_UI_VALIDATION")?VK_TRUE:VK_FALSE;
 if(vk_renderer_init(&renderer,window,&config)!=VK_SUCCESS)goto done;backend=true;
 if(kit_render_context_init(&ui,KIT_RENDER_BACKEND_VULKAN,CORE_THEME_PRESET_DARK_DEFAULT,CORE_FONT_PRESET_DAW_DEFAULT).code!=CORE_OK)goto done;kit=true;
 for(int i=0;i<CORE_FONT_ROLE_COUNT;i++){ui.font.roles[i].primary_path=SS_GUI_FONT;ui.font.roles[i].fallback_path=SS_GUI_FONT;}
 if(kit_render_attach_external_backend(&ui,&renderer).code!=CORE_OK)goto done;
 bool running=true,mouse_captured=false;unsigned submitted=0;uint64_t previous=SDL_GetPerformanceCounter();code=0;
 while(running){int ew,eh;SDL_GetWindowSize(window,&ew,&eh);ss_beam_ui_sync(&view,ew,eh);SDL_Event event;while(SDL_PollEvent(&event)){
  if(event.type==SDL_QUIT||(event.type==SDL_KEYDOWN&&event.key.keysym.sym==SDLK_ESCAPE)){running=false;continue;}
  if(event.type==SDL_KEYDOWN&&!event.key.repeat&&!(event.key.keysym.mod&KMOD_GUI)&&event.key.keysym.sym==SDLK_F5){ss_ui_cancel(&view.ordinary);view.dragging=view.scrubbing=false;ss_beam_view_open(&view,current);}
  else if(event.type==SDL_KEYDOWN&&!event.key.repeat&&event.key.keysym.sym==SDLK_o&&(event.key.keysym.mod&KMOD_GUI)){
   ss_ui_cancel(&view.ordinary);view.dragging=view.scrubbing=false;
   if(mouse_captured){SDL_CaptureMouse(SDL_FALSE);mouse_captured=false;}
   const char *picked=ss_pick_document("Open a recorded beam history JSON");
   char *candidate=picked?strdup(picked):NULL;
   if(candidate&&ss_beam_view_open(&view,candidate)){free(current);current=candidate;}else free(candidate);
  }else ss_beam_ui_event(&view,&event);
 }
 if(mouse_captured!=(view.scrubbing||view.dragging)){mouse_captured=view.scrubbing||view.dragging;SDL_CaptureMouse(mouse_captured?SDL_TRUE:SDL_FALSE);}
 if(!running)break;uint64_t now=SDL_GetPerformanceCounter();ss_beam_advance(&view,(double)(now-previous)/SDL_GetPerformanceFrequency());previous=now;
 int w,h,dw,dh;SDL_GetWindowSize(window,&w,&h);SDL_Vulkan_GetDrawableSize(window,&dw,&dh);
 if(!ss_native_drawable(SDL_GetWindowFlags(window),w,h,dw,dh)){SDL_Delay(30);continue;}
 vk_renderer_set_logical_size(&renderer,(float)w,(float)h);if(!ss_beam_draw(&ui,&view,w,h)){code=2;break;}submitted++;
 if(scripted)gestures(submitted,&view,window);
 if(capture&&submitted==12&&vk_renderer_request_capture(&renderer,capture)!=VK_SUCCESS){code=2;break;}
 if(frames&&submitted>=frames)running=false;SDL_Delay(16);
 }
 if(!write_readback(readback,&view))code=2;
 done:if(backend)vk_renderer_wait_idle(&renderer);if(kit)kit_render_context_shutdown(&ui);if(backend)vk_renderer_shutdown(&renderer);if(window)SDL_DestroyWindow(window);SDL_Quit();free(current);ss_beam_view_destroy(&view);return code;
}}
