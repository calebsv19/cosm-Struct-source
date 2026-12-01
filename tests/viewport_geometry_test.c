#include "../src/input/navigation.h"
#include "../src/render/geometry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{assert(x);checks++;}while(0)
static cJSON *load(const char *path){FILE *f=fopen(path,"rb");assert(f);fseek(f,0,SEEK_END);long n=ftell(f);rewind(f);char *s=malloc((size_t)n+1);assert(fread(s,1,(size_t)n,f)==(size_t)n);s[n]=0;fclose(f);cJSON *r=cJSON_Parse(s);free(s);assert(r);return r;}
static void close_to(double a,double b,double tolerance){CHECK(fabs(a-b)<tolerance);}
static void checked_edge_labels(KitRenderContext *render, const char *root) {
 char path[4096];
 snprintf(path,sizeof(path),"%s/examples/cantilever_nodal.json",root);
 cJSON *model=load(path);
 SSView test_view;
 ss_view_init(&test_view);
 CHECK(ss_view_layout(&test_view,900,560));
 CHECK(ss_view_fit(&test_view,model));
 KitRenderCommand commands[128];
 KitRenderCommandBuffer buffer={commands,128,0};
 KitRenderFrame frame;
 CHECK(kit_render_begin_frame(render,900,560,&buffer,&frame).code==CORE_OK);
 char labels[32][SS_TEXT_BYTES];
 SSGeometryFrame storage={labels,0,32,true};
 SSSelection selection={0};
 CHECK(ss_geometry_draw(render,&frame,&test_view,model,&selection,true,&storage));
 unsigned found=0;
 for(size_t i=0;i<buffer.count;i++){
    if(commands[i].kind!=KIT_RENDER_CMD_TEXT)continue;
    const KitRenderTextCommand *label=&commands[i].data.text;
    if(strncmp(label->text,"tip: ",5))continue;
    KitRenderTextMetrics metrics;
    CHECK(kit_render_measure_text(render,label->font_role,label->text_tier,label->text,&metrics).code==CORE_OK);
    const float edge=test_view.x+test_view.width;
    printf("load label right=%g viewport edge=%g text=%s\n",label->origin.x+metrics.width_px,edge,label->text);
    CHECK(label->origin.x+metrics.width_px<=edge);
    CHECK(strstr(label->text,") N"));
    found++;
 }
 CHECK(found==1);
 CHECK(kit_render_end_frame(render,&frame).code==CORE_OK);
 cJSON_Delete(model);
}

int main(int argc,char **argv){CHECK(argc==2);char path[4096];snprintf(path,sizeof(path),"%s/examples/elastic_gravity_frame.json",argv[1]);cJSON *m=load(path);SSView view;ss_view_init(&view);CHECK(ss_view_layout(&view,1120,680));CHECK(ss_view_fit(&view,m));SSPoint p={1,.2},back;float x,y;CHECK(ss_view_project(&view,p,&x,&y));CHECK(ss_view_unproject(&view,x,y,&back));close_to(p.x,back.x,1e-6);close_to(p.y,back.y,1e-6);CHECK(ss_view_zoom(&view,x,y,2));CHECK(ss_view_project(&view,p,&x,&y));CHECK(ss_view_unproject(&view,x,y,&back));close_to(p.x,back.x,1e-6);close_to(p.y,back.y,1e-6);float anchor_x=x,anchor_y=y;CHECK(ss_view_zoom(&view,x,y,.7f));CHECK(ss_view_project(&view,p,&x,&y));close_to(x,anchor_x,1e-3);close_to(y,anchor_y,1e-3);CHECK(ss_view_pan(&view,23,-19));CHECK(ss_view_layout(&view,1280,800));CHECK(ss_view_project(&view,p,&x,&y));CHECK(ss_view_unproject(&view,x,y,&back));close_to(back.x,p.x,1e-6);close_to(back.y,p.y,1e-6);CHECK(!ss_view_zoom(&view,-1,-1,2));CHECK(!ss_view_pan(&view,NAN,0));CHECK(!ss_view_layout(&view,0,0));
 SSSelection selected={0};SSPoint b;CHECK(ss_node(m,"b",&b));CHECK(ss_view_project(&view,b,&x,&y));CHECK(ss_pick(&view,m,x,y,0,&selected));CHECK(selected.overlap>=2);char before[48];snprintf(before,sizeof(before),"%s",selected.id);ss_selection_reconcile(&selected,m);CHECK(!strcmp(before,selected.id));cJSON *removed=cJSON_GetObjectItemCaseSensitive(m,selected.kind);cJSON *e=cJSON_GetArrayItem(removed,0);while(e&&strcmp(ss_string(e,"id"),selected.id))e=e->next;CHECK(e!=NULL);cJSON_DetachItemViaPointer(removed,e);ss_selection_reconcile(&selected,m);CHECK(!selected.id[0]);cJSON_AddItemToArray(removed,e);
 CHECK(ss_node(m,"b",&b));CHECK(ss_view_project(&view,b,&x,&y));CHECK(ss_view_pan(&view,view.x-4-x,0));CHECK(!ss_pick(&view,m,view.x+1,y,0,&selected));
 CHECK(ss_view_fit(&view,m));p=(SSPoint){.5,0};CHECK(ss_view_project(&view,p,&x,&y));CHECK(ss_pick(&view,m,x,y,0,&selected));CHECK(!strcmp(selected.kind,"members"));CHECK(!strcmp(selected.id,"beam"));
 SSInspection snapshot={.root=cJSON_CreateObject(),.generation=1};cJSON_AddItemToObject(snapshot.root,"model",m);SSWorkbenchView work;ss_workbench_view_init(&work);ss_workbench_sync(&work,&snapshot,1120,680);work.selection=selected;snapshot.generation++;ss_workbench_sync(&work,&snapshot,1120,680);CHECK(!strcmp(work.selection.id,"beam"));
 SDL_Event event={0};event.type=SDL_MOUSEMOTION;event.motion.x=300;event.motion.y=300;ss_navigation_event(&work,&snapshot,&event);float old_zoom=work.view.camera.zoom;event.type=SDL_MOUSEWHEEL;event.wheel.y=1;ss_navigation_event(&work,&snapshot,&event);CHECK(work.view.camera.zoom>old_zoom);event.type=SDL_MOUSEBUTTONDOWN;event.button.button=SDL_BUTTON_RIGHT;event.button.x=300;event.button.y=300;ss_navigation_event(&work,&snapshot,&event);CHECK(work.dragging);float old_pan=work.view.camera.pan_x;event.type=SDL_MOUSEMOTION;event.motion.x=310;event.motion.y=300;event.motion.xrel=10;ss_navigation_event(&work,&snapshot,&event);close_to(work.view.camera.pan_x,old_pan+10,1e-5);event.type=SDL_WINDOWEVENT;event.window.event=SDL_WINDOWEVENT_FOCUS_LOST;ss_navigation_event(&work,&snapshot,&event);CHECK(!work.dragging);
 // UI handlers never modify the authored model.
 char *unchanged=cJSON_PrintUnformatted(m);event.type=SDL_KEYDOWN;event.key.keysym.sym=SDLK_f;ss_navigation_event(&work,&snapshot,&event);char *after=cJSON_PrintUnformatted(m);CHECK(!strcmp(unchanged,after));free(unchanged);free(after);
 KitRenderContext render;CHECK(kit_render_context_init(&render,KIT_RENDER_BACKEND_NULL,CORE_THEME_PRESET_DARK_DEFAULT,CORE_FONT_PRESET_DAW_DEFAULT).code==CORE_OK);CHECK(ss_shell_draw_view(&render,&snapshot,&work,1120,680));
 // Stable keys survive entity array reorder; large absolute coordinates are centered in double.
 cJSON *nodes=cJSON_GetObjectItemCaseSensitive(m,"nodes"),*n=NULL;cJSON_ArrayForEach(n,nodes){cJSON *nx=cJSON_GetObjectItemCaseSensitive(n,"x_m"),*ny=cJSON_GetObjectItemCaseSensitive(n,"y_m");nx->valuedouble+=1e9;ny->valuedouble+=1e9;}
 CHECK(ss_view_fit(&view,m));CHECK(ss_node(m,"b",&b));CHECK(ss_view_project(&view,b,&x,&y));CHECK(ss_view_unproject(&view,x,y,&back));close_to(b.x,back.x,1e-3);close_to(b.y,back.y,1e-3);CHECK(ss_pick(&view,m,x,y,0,&selected));cJSON *first=cJSON_DetachItemFromArray(nodes,0);cJSON_AddItemToArray(nodes,first);SSSelection again={0};CHECK(ss_pick(&view,m,x,y,0,&again));CHECK(!strcmp(again.id,selected.id)&&!strcmp(again.kind,selected.kind));
 ss_inspection_destroy(&snapshot);
 snprintf(path,sizeof(path),"%s/examples/plate_shelf_patch.json",argv[1]);m=load(path);CHECK(ss_view_fit(&view,m));p=(SSPoint){.2,.2};CHECK(ss_view_project(&view,p,&x,&y));CHECK(ss_pick(&view,m,x,y,0,&selected));CHECK(!strcmp(selected.kind,"panels"));SSPoint a,c;CHECK(ss_region(m,"edge1",&a,&c));close_to(a.x,2,1e-9);close_to(c.x,2,1e-9);const cJSON *pressure=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(m,"loads"),0);double fx,fy,normal,moment;ss_load_vector(m,pressure,&fx,&fy,&normal,&moment);close_to(normal,-1000,1e-9);CHECK(ss_anchor(m,"loads",pressure,&p));close_to(p.x,1,1e-9);close_to(p.y,.5,1e-9);cJSON *patch=cJSON_GetObjectItemCaseSensitive(pressure,"patch");cJSON_SetNumberValue(cJSON_GetArrayItem(patch,0),0);cJSON_SetNumberValue(cJSON_GetArrayItem(patch,1),.2);cJSON_SetNumberValue(cJSON_GetArrayItem(patch,2),.2);cJSON_SetNumberValue(cJSON_GetArrayItem(patch,3),.6);CHECK(ss_anchor(m,"loads",pressure,&p));close_to(p.x,.2,1e-9);close_to(p.y,.4,1e-9);char dofs[48];const cJSON *sup=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(m,"region_supports"),0);ss_support_dofs(m,sup,dofs);CHECK(!strcmp(dofs,"w"));CHECK(ss_view_pan(&view,0,view.height*.5f+20));p=(SSPoint){2,.85};CHECK(ss_view_project(&view,p,&x,&y));CHECK(ss_pick(&view,m,x,y,0,&selected));CHECK(!strcmp(selected.kind,"region_supports"));CHECK(ss_view_fit(&view,m));

 snapshot.root=cJSON_CreateObject();cJSON_AddItemToObject(snapshot.root,"model",m);snapshot.generation=1;ss_workbench_view_init(&work);CHECK(ss_shell_draw_view(&render,&snapshot,&work,900,560));ss_inspection_destroy(&snapshot);
 snprintf(path,sizeof(path),"%s/examples/uniform_supported_span.json",argv[1]);m=load(path);const cJSON *uniform=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(m,"loads"),0);ss_load_vector(m,uniform,&fx,&fy,&normal,&moment);close_to(fx,0,1e-9);close_to(fy,-1000,1e-9);cJSON *node=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(m,"nodes"),1);cJSON_ReplaceItemInObjectCaseSensitive(node,"x_m",cJSON_CreateNumber(0));cJSON_ReplaceItemInObjectCaseSensitive(node,"y_m",cJSON_CreateNumber(2));ss_load_vector(m,uniform,&fx,&fy,&normal,&moment);close_to(fx,1000,1e-9);close_to(fy,0,1e-9);cJSON_Delete(m);
 snprintf(path,sizeof(path),"%s/examples/membrane_two_panel.json",argv[1]);m=load(path);cJSON *traction=cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(m,"loads"),0);cJSON_AddBoolToObject(traction,"edge_basis",1);ss_load_vector(m,traction,&fx,&fy,&normal,&moment);close_to(fx,1e6,1e-9);close_to(fy,0,1e-9);cJSON_ReplaceItemInObjectCaseSensitive(traction,"target",cJSON_CreateString("left"));ss_load_vector(m,traction,&fx,&fy,&normal,&moment);close_to(fx,-1e6,1e-9);close_to(fy,0,1e-9);CHECK(ss_view_fit(&view,m));
 cJSON_ReplaceItemInObjectCaseSensitive(m,"supports",cJSON_CreateArray());cJSON_ReplaceItemInObjectCaseSensitive(m,"region_supports",cJSON_CreateArray());KitRenderCommand commands[1024];KitRenderCommandBuffer buffer={commands,1024,0};KitRenderFrame frame;CHECK(kit_render_begin_frame(&render,1120,680,&buffer,&frame).code==CORE_OK);char (*texts)[SS_TEXT_BYTES]=calloc(128,SS_TEXT_BYTES);SSGeometryFrame storage={texts,0,128,true};SSSelection none={0};CHECK(ss_geometry_draw(&render,&frame,&view,m,&none,true,&storage));bool green=false;for(size_t i=0;i<buffer.count;i++){if(commands[i].kind==KIT_RENDER_CMD_LINE){KitRenderColor color=commands[i].data.line.color;if(color.r==120&&color.g==230&&color.b==165)green=true;}}CHECK(!green);CHECK(kit_render_end_frame(&render,&frame).code==CORE_OK);free(texts);cJSON_Delete(m);
 checked_edge_labels(&render,argv[1]);
 kit_render_context_shutdown(&render);printf("viewport/geometry: %u checks passed\n",checks);return 0;}
