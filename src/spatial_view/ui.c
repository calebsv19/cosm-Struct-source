#include "ui_layout.h"
#include "kit_ui_window_sdl.h"
#include <stdio.h>
void s3_ui_cancel(S3View *v){ss_ui_cancel(&v->ordinary);v->drag=v->scrubbing=false;}
void s3_ui_sync(S3View *v,int w,int h){
 SSOrdinaryUi *u=&v->ordinary;
 if(u->width&&(u->width!=w||u->height!=h))s3_ui_cancel(v);
 ss_ui_begin(u,(v->ui_generation<<1)|v->comparison,w,h,0);
 v->x=16;v->y=124;v->w=w-390;v->h=h-274;v->ready=v->w>0&&v->h>0;
 int n=cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v->root,"frames"));
 ss_ui_add(u,S3_UI_PREV,(KitRenderRect){16,48,44,36},v->frame>0);
 ss_ui_add(u,S3_UI_PLAY,(KitRenderRect){66,48,100,36},n>1&&cJSON_IsNumber(cJSON_GetObjectItemCaseSensitive(s3_frame(v),"time_s")));
 ss_ui_add(u,S3_UI_NEXT,(KitRenderRect){172,48,44,36},(int)v->frame+1<n);
 ss_ui_add(u,S3_UI_FIELD,(KitRenderRect){228,48,222,36},true);
 ss_ui_add(u,S3_UI_SCALE,(KitRenderRect){462,48,154,36},true);
 ss_ui_add(u,S3_UI_SHAPE,(KitRenderRect){628,48,132,36},true);
 ss_ui_add(u,S3_UI_FIT,(KitRenderRect){772,48,66,36},true);
 if(cJSON_HasObjectItem(v->root,"comparison"))ss_ui_add(u,S3_UI_COMPARE,(KitRenderRect){850,48,174,36},true);
 float side=w-350;
 ss_ui_add(u,S3_UI_AXES,(KitRenderRect){side,124,66,30},true);
 ss_ui_add(u,S3_UI_LABELS,(KitRenderRect){side+72,124,72,30},true);
 ss_ui_add(u,S3_UI_REGION,(KitRenderRect){side+150,124,72,30},true);
 ss_ui_add(u,S3_UI_GOVERNING,(KitRenderRect){side+228,124,98,30},true);ss_ui_finish(u);
}
bool s3_ui_event(S3View *v,const SDL_Event *e){
 s3_ui_sync(v,v->ordinary.width?v->ordinary.width:1220,v->ordinary.height?v->ordinary.height:760);
 if(kit_ui_window_event_invalidates_sdl(e)){s3_ui_cancel(v);return false;}
 if(e->type==SDL_KEYDOWN&&(e->key.keysym.mod&KMOD_GUI))return false;
 if(e->type==SDL_KEYDOWN||e->type==SDL_MOUSEWHEEL||(e->type==SDL_MOUSEBUTTONDOWN&&e->button.button!=SDL_BUTTON_LEFT))v->scrubbing=false;
 unsigned action=0;bool used=ss_ui_event(&v->ordinary,e,&action);
 if(action){SDL_Event key={0};key.type=SDL_KEYDOWN;
  key.key.keysym.sym=action==S3_UI_PREV?SDLK_LEFT:action==S3_UI_PLAY?SDLK_SPACE:action==S3_UI_NEXT?SDLK_RIGHT:action==S3_UI_FIELD?SDLK_RIGHTBRACKET:action==S3_UI_SCALE?SDLK_s:action==S3_UI_SHAPE?SDLK_d:action==S3_UI_FIT?SDLK_f:action==S3_UI_COMPARE?SDLK_c:action==S3_UI_AXES?SDLK_a:action==S3_UI_LABELS?SDLK_l:action==S3_UI_REGION?SDLK_b:SDLK_g;
  return s3_event(v,&key);
 }
 return used||s3_event(v,e);
}
bool s3_ui_text(KitRenderContext *ctx,KitRenderFrame *f,SSGeometryFrame *store,const S3View *v,int w,int h,float x,float y,const char *text){
 float width=w-x-24;bool secondary=false;
 if(x>=w-350){y+=74;width=w-x-24;secondary=false;}
 else if(y>=h-132)width=v->x+v->w-x-8;
 else if(y>=124)width=v->x+v->w-x-8;
 if(width<1||y+24>h-12)return true;
 return ss_ui_label(ctx,f,store,(KitRenderRect){x,y,width,24},text,secondary);
}
bool s3_ui_draw(KitRenderContext *ctx,KitRenderFrame *f,SSGeometryFrame *store,const S3View *v,int w,int h){
 (void)w;(void)h;bool ok=true;char field[160];const cJSON *q=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(v->root,"quantities"),(int)v->quantity);snprintf(field,sizeof(field),"Field: %s",ss_string(q,"label"));
 unsigned ids[]={S3_UI_PREV,S3_UI_PLAY,S3_UI_NEXT,S3_UI_FIELD,S3_UI_SCALE,S3_UI_SHAPE,S3_UI_FIT,S3_UI_COMPARE,S3_UI_AXES,S3_UI_LABELS,S3_UI_REGION,S3_UI_GOVERNING};
 const char *labels[]={"‹",v->playing?"Pause":"Play","›",field,v->shared?"Shared scale":"Frame scale",v->deformed?"Deformed":"Reference","Fit",v->comparison?"Study B · C":"Study A · C","Axes","Labels","Region","Governing"};
 bool selected[]={false,v->playing,false,false,v->shared,v->deformed,false,v->comparison,v->axes,v->labels,v->region,false};
 for(unsigned i=0;i<12;i++)ok=ss_ui_button(ctx,f,store,&v->ordinary,ids[i],labels[i],selected[i])&&ok;
 KitRenderRect rail=s3_ui_timeline(v);float y=rail.y+rail.height/2;KitRenderLineCommand line={{rail.x,y},{rail.x+rail.width,y},4,{105,123,145,255},kit_render_identity_transform()};ok=kit_render_push_line(f,&line).code==CORE_OK&&ok;
 int n=cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v->root,"frames")),ticks=n<64?n:64;
 for(int i=0;i<ticks;i++){float x=rail.x+(ticks>1?(float)i/(ticks-1):0)*rail.width;KitRenderRectCommand tick={{x-1,y-4,2,8},0,{220,228,240,255},kit_render_identity_transform()};ok=kit_render_push_rect(f,&tick).code==CORE_OK&&ok;}
 float x=rail.x+(n>1?(float)v->frame/(n-1):0)*rail.width;KitRenderRectCommand cursor={{x-4,y-8,8,16},0,{255,216,90,255},kit_render_identity_transform()};return kit_render_push_rect(f,&cursor).code==CORE_OK&&ok;
}
