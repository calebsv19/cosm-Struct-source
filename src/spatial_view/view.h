#ifndef SS_SPATIAL_VIEW_H
#define SS_SPATIAL_VIEW_H
#include "core_viewport3d.h"
#include "../beam_lab/ordinary_ui.h"
#include "core_screen_pick.h"
#include "../inspection/snapshot.h"
#include "../render/geometry.h"
#include <SDL2/SDL.h>
typedef CoreViewport3DVec3d S3Vec;
typedef struct S3View {
 SSOrdinaryUi ordinary;uint64_t ui_generation;bool scrubbing;
 cJSON *root;CoreViewport3DState camera;CoreScreenPickIndex picks;
 unsigned frame,quantity,selected_index,cycle;char selected_id[64],selected_kind[24];
 float x,y,w,h;bool close_requested,comparison;bool ready,deformed,shared,axes,playing,labels,region,drag;
 double magnification,cursor;unsigned orbit_events,pan_events,zoom_events,pick_events,frame_events;
 int drag_button,scroll;char notice[192];
} S3View;
bool s3_assembly(const cJSON *);
bool s3_assembly_frame_valid(const cJSON *);
void s3_assembly_linked(const S3View *,cJSON *);
bool s3_thermal(const cJSON *);
bool s3_thermal_frame_valid(const cJSON *);
bool s3_thermal_valid(const cJSON *);
void s3_thermal_label(const S3View *,char *,size_t);
char *s3_json_bytes(const char *,size_t,size_t *);
const cJSON *s3_active_provenance(const S3View *);
cJSON *s3_json_read(const char *,size_t);
bool s3_json_write(const char *,const cJSON *);
cJSON *s3_display(const S3View *);
bool s3_restore(S3View *,const cJSON *);
bool s3_thermal_key(S3View *,SDL_Keycode);
bool s3_control(S3View *,const cJSON *);
cJSON *s3_linked(const S3View *);
void s3_state_load(S3View *,const char *);
bool s3_state_save(const S3View *,const char *);
const cJSON *s3_frame(const S3View *);
const cJSON *s3_points(const S3View *);
const cJSON *s3_selected(const S3View *);
S3Vec s3_vec(const cJSON *);
S3Vec s3_add(S3Vec,S3Vec);
S3Vec s3_scale(S3Vec,double);
bool s3_replace(S3View *,const char *,size_t);
void s3_init(S3View *);
void s3_destroy(S3View *);
bool s3_project(const S3View *,S3Vec,float *,float *,double *);
bool s3_fit(S3View *);
bool s3_pick(S3View *,float,float,bool);
bool s3_step(S3View *,int);
void s3_ui_sync(S3View *,int,int);
void s3_ui_cancel(S3View *);
bool s3_ui_event(S3View *,const SDL_Event *);
bool s3_ui_text(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,const S3View *,int,int,float,float,const char *);
bool s3_ui_draw(KitRenderContext *,KitRenderFrame *,SSGeometryFrame *,const S3View *,int,int);
bool s3_event(S3View *,const SDL_Event *);
void s3_advance(S3View *,double);
bool s3_draw(KitRenderContext *,S3View *,int,int);
cJSON *s3_readback(const S3View *);
int ss_spatial_main(int,char **);
#endif
