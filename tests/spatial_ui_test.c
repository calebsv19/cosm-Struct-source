#include "../src/spatial_view/ui_layout.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static bool mouse(S3View *v,unsigned type,int x,int y,unsigned button){SDL_Event e={0};e.type=type;e.button.button=button;e.button.x=x;e.button.y=y;return s3_ui_event(v,&e);}
int main(int argc,char **argv){CHECK(argc==2);FILE *f=fopen(argv[1],"rb");CHECK(f);CHECK(!fseek(f,0,SEEK_END));long n=ftell(f);CHECK(n>0);rewind(f);char *bytes=calloc((size_t)n+1,1);CHECK(bytes);CHECK(fread(bytes,1,(size_t)n,f)==(size_t)n);fclose(f);S3View v;s3_init(&v);CHECK(s3_replace(&v,bytes,(size_t)n));s3_ui_sync(&v,1050,650);CHECK(s3_fit(&v));char *before=cJSON_PrintUnformatted(v.root);CHECK(before);
 CHECK(mouse(&v,SDL_MOUSEBUTTONDOWN,195,66,SDL_BUTTON_LEFT));CHECK(v.frame==0);CHECK(mouse(&v,SDL_MOUSEBUTTONUP,195,66,SDL_BUTTON_LEFT));CHECK(v.frame==1);
 unsigned q=v.quantity;CHECK(mouse(&v,SDL_MOUSEBUTTONDOWN,300,66,SDL_BUTTON_LEFT));CHECK(v.quantity==q);CHECK(mouse(&v,SDL_MOUSEBUTTONUP,300,66,SDL_BUTTON_LEFT));CHECK(v.quantity!=q);
 q=v.quantity;CHECK(mouse(&v,SDL_MOUSEBUTTONDOWN,300,66,SDL_BUTTON_LEFT));SDL_Event e={0};e.type=SDL_WINDOWEVENT;e.window.event=SDL_WINDOWEVENT_FOCUS_LOST;(void)s3_ui_event(&v,&e);(void)mouse(&v,SDL_MOUSEBUTTONUP,300,66,SDL_BUTTON_LEFT);CHECK(v.quantity==q);
 bool axes=v.axes;CHECK(mouse(&v,SDL_MOUSEBUTTONDOWN,730,139,SDL_BUTTON_LEFT));CHECK(v.axes==axes);CHECK(mouse(&v,SDL_MOUSEBUTTONUP,730,139,SDL_BUTTON_LEFT));CHECK(v.axes!=axes);
 unsigned frame=v.frame;(void)mouse(&v,SDL_MOUSEBUTTONDOWN,900,620,SDL_BUTTON_LEFT);CHECK(v.frame==frame);(void)mouse(&v,SDL_MOUSEBUTTONDOWN,30,620,SDL_BUTTON_LEFT);CHECK(v.frame==frame);
 KitRenderRect rail=s3_ui_timeline(&v);CHECK(rail.y>v.y+v.h);CHECK(rail.y+rail.height<650-66);CHECK(mouse(&v,SDL_MOUSEBUTTONDOWN,17,(int)rail.y+10,SDL_BUTTON_LEFT));CHECK(v.scrubbing&&!v.playing&&v.frame==0);
 e=(SDL_Event){0};e.type=SDL_MOUSEMOTION;e.motion.x=1600;e.motion.y=10;CHECK(s3_ui_event(&v,&e));CHECK(v.frame+1==(unsigned)cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v.root,"frames")));(void)mouse(&v,SDL_MOUSEBUTTONUP,1600,10,SDL_BUTTON_LEFT);CHECK(!v.scrubbing);
 CHECK(mouse(&v,SDL_MOUSEBUTTONDOWN,17,(int)rail.y+10,SDL_BUTTON_LEFT));CHECK(v.scrubbing);e=(SDL_Event){0};e.type=SDL_KEYDOWN;e.key.keysym.sym=SDLK_RIGHT;CHECK(s3_ui_event(&v,&e));CHECK(!v.scrubbing);
 (void)mouse(&v,SDL_MOUSEBUTTONDOWN,17,(int)rail.y+10,SDL_BUTTON_LEFT);s3_ui_sync(&v,1220,760);CHECK(!v.scrubbing&&!v.drag);
 q=v.quantity;CHECK(mouse(&v,SDL_MOUSEBUTTONDOWN,300,66,SDL_BUTTON_LEFT));CHECK(s3_replace(&v,bytes,(size_t)n));s3_ui_sync(&v,1220,760);(void)mouse(&v,SDL_MOUSEBUTTONUP,300,66,SDL_BUTTON_LEFT);CHECK(v.quantity==q);
 if(cJSON_HasObjectItem(v.root,"comparison")){CHECK(mouse(&v,SDL_MOUSEBUTTONDOWN,930,66,SDL_BUTTON_LEFT));CHECK(!v.comparison);CHECK(mouse(&v,SDL_MOUSEBUTTONUP,930,66,SDL_BUTTON_LEFT));CHECK(v.comparison);}
 (void)mouse(&v,SDL_MOUSEBUTTONDOWN,30,150,SDL_BUTTON_RIGHT);
 CHECK(v.drag);
 rail=s3_ui_timeline(&v);
 CHECK(mouse(&v,SDL_MOUSEBUTTONDOWN,(int)rail.x+1,(int)rail.y+3,SDL_BUTTON_LEFT));
 bool exclusive=!v.drag;
 (void)mouse(&v,SDL_MOUSEBUTTONUP,30,150,SDL_BUTTON_RIGHT);
 bool stale_kept_capture=v.scrubbing;
 (void)mouse(&v,SDL_MOUSEBUTTONUP,3000,10,SDL_BUTTON_LEFT);
 bool release_seeks=v.frame+1==(unsigned)cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v.root,"frames"));
 unsigned before_key=v.quantity;
 SDL_Event chord={.type=SDL_KEYDOWN};
 chord.key.keysym.sym=SDLK_RIGHTBRACKET;
 chord.key.keysym.mod=KMOD_GUI;
 (void)s3_ui_event(&v,&chord);
 bool command_ignored=v.quantity==before_key;
 bool comparison_retired_capture=true;
 if(cJSON_HasObjectItem(v.root,"comparison")){
    CHECK(mouse(&v,SDL_MOUSEBUTTONDOWN,(int)rail.x+1,(int)rail.y+3,SDL_BUTTON_LEFT));
    cJSON *command=cJSON_Parse("{\"operation\":\"comparison\",\"value\":false}");
    CHECK(command&&s3_control(&v,command));
    cJSON_Delete(command);
    comparison_retired_capture=!v.scrubbing;
    unsigned admitted=v.frame;
    (void)mouse(&v,SDL_MOUSEBUTTONUP,3000,10,SDL_BUTTON_LEFT);
    CHECK(v.frame==admitted);
    CHECK(mouse(&v,SDL_MOUSEBUTTONDOWN,(int)rail.x+1,(int)rail.y+3,SDL_BUTTON_LEFT));
    CHECK(mouse(&v,SDL_MOUSEBUTTONUP,3000,10,SDL_BUTTON_LEFT));
    CHECK(v.frame+1==(unsigned)cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(v.root,"frames")));
    chord.key.keysym.sym=SDLK_SPACE;
    chord.key.keysym.mod=KMOD_NONE;
    CHECK(s3_ui_event(&v,&chord)&&v.playing);
    chord.key.keysym.sym=SDLK_RIGHT;
    CHECK(s3_ui_event(&v,&chord)&&!v.playing&&v.frame==1);
 }
 printf("spatial exclusive=%d stale_kept_capture=%d release_seeks=%d command_ignored=%d comparison_retired_capture=%d\n",
        exclusive,stale_kept_capture,release_seeks,command_ignored,comparison_retired_capture);
 CHECK(exclusive&&stale_kept_capture&&release_seeks&&command_ignored&&comparison_retired_capture);
 char *after=cJSON_PrintUnformatted(v.root);CHECK(after&&!strcmp(before,after));free(after);free(before);
 const int sizes[][2]={{1050,650},{1220,760},{1920,1080}};for(unsigned i=0;i<3;i++){s3_ui_sync(&v,sizes[i][0],sizes[i][1]);for(unsigned j=0;j<v.ordinary.count;j++){KitRenderRect b=v.ordinary.controls[j].bounds;CHECK(b.x>=0&&b.y>=0&&b.x+b.width<=sizes[i][0]&&b.y+b.height<=sizes[i][1]);}}
 s3_destroy(&v);free(bytes);printf("PASS spatial UI checks=%u\n",checks);return 0;}
