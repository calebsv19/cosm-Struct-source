#include "native_proof.h"
#include <SDL2/SDL_vulkan.h>
#include "cJSON.h"
#include <stdio.h>
#include <stdlib.h>
bool ss_native_drawable(Uint32 flags,int w,int h,int dw,int dh){return w>0&&h>0&&dw>0&&dh>0&&!(flags&(SDL_WINDOW_HIDDEN|SDL_WINDOW_MINIMIZED));}
bool ss_native_proof_step(SSNativeProof *p,SDL_Window *window,VkRenderer *renderer,unsigned submitted){if(!p->path||!submitted)return false;Uint32 flags=SDL_GetWindowFlags(window);if(flags&(SDL_WINDOW_HIDDEN|SDL_WINDOW_MINIMIZED)){if(!p->pause_seen){p->submitted=submitted;p->pause_seen=true;}else if(submitted!=p->submitted){fprintf(stderr,"proof pause changed: stage=%u %u/%u flags=%u\n",p->stage,submitted,p->submitted,flags);p->failed=true;}}Uint32 now=SDL_GetTicks();if(now<p->next)return false;p->next=now+350;int w,h,dw,dh;SDL_GetWindowSize(window,&w,&h);SDL_Vulkan_GetDrawableSize(window,&dw,&dh);
 fprintf(stderr,"proof stage=%u submitted=%u baseline=%u size=%dx%d flags=%u failed=%d\n",p->stage,submitted,p->submitted,w,h,flags,p->failed);
 switch(p->stage++){
 case 0:p->logical=w;p->drawable=dw;SDL_SetWindowSize(window,1180,740);break;
 case 1:p->failed|=w!=1180||h!=740;SDL_SetWindowFullscreen(window,SDL_WINDOW_FULLSCREEN_DESKTOP);break;
 case 2:p->fullscreen=(flags&SDL_WINDOW_FULLSCREEN_DESKTOP)!=0;SDL_SetWindowFullscreen(window,0);break;
 case 3:p->recovered=vk_renderer_recreate_swapchain(renderer,window)==VK_SUCCESS;SDL_MinimizeWindow(window);p->submitted=submitted;break;
 case 4:p->minimized=(flags&SDL_WINDOW_MINIMIZED)!=0;p->failed|=submitted!=p->submitted;p->paused++;p->pause_seen=false;SDL_RestoreWindow(window);SDL_RaiseWindow(window);break;
 case 5:if(submitted<=p->submitted){p->stage--;break;}SDL_HideWindow(window);p->pause_seen=false;p->submitted=submitted;break;
 case 6:p->hidden=(flags&SDL_WINDOW_HIDDEN)!=0;p->failed|=submitted!=p->submitted;p->paused++;p->pause_seen=false;SDL_ShowWindow(window);SDL_RaiseWindow(window);break;
 case 7:p->focus=(flags&SDL_WINDOW_INPUT_FOCUS)!=0;p->failed|=submitted<=p->submitted;return true;
 default:return true;
 }return false;}
void ss_native_proof_write(const SSNativeProof *p){if(!p->path)return;cJSON *o=cJSON_CreateObject();cJSON_AddNumberToObject(o,"stages",p->stage);cJSON_AddNumberToObject(o,"logical_width",p->logical);cJSON_AddNumberToObject(o,"drawable_width",p->drawable);cJSON_AddNumberToObject(o,"paused_checks",p->paused);cJSON_AddBoolToObject(o,"minimized",p->minimized);cJSON_AddBoolToObject(o,"hidden",p->hidden);cJSON_AddBoolToObject(o,"fullscreen",p->fullscreen);cJSON_AddBoolToObject(o,"keyboard_focus",p->focus);cJSON_AddBoolToObject(o,"swapchain_recovered",p->recovered);bool suppressed=!ss_native_drawable(0,0,1,1,1)&&!ss_native_drawable(0,1,-1,1,1)&&!ss_native_drawable(0,1,1,0,1)&&!ss_native_drawable(0,1,1,1,-1)&&!ss_native_drawable(SDL_WINDOW_HIDDEN,1,1,1,1)&&!ss_native_drawable(SDL_WINDOW_MINIMIZED,1,1,1,1)&&ss_native_drawable(0,1,1,1,1);cJSON_AddBoolToObject(o,"nonpositive_drawable_suppressed",suppressed);cJSON_AddBoolToObject(o,"passed",suppressed&&!p->failed&&p->stage==8&&p->minimized&&p->hidden&&p->fullscreen&&p->focus&&p->recovered);char *raw=cJSON_PrintUnformatted(o);FILE *f=fopen(p->path,"wb");if(f){fputs(raw,f);fclose(f);}free(raw);cJSON_Delete(o);}
