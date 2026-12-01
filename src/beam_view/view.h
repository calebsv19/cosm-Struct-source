#ifndef SS_BEAM_VIEW_H
#define SS_BEAM_VIEW_H
#include "history.h"
#include "../beam_lab/ordinary_ui.h"
#include "../render/geometry.h"
#include <SDL2/SDL.h>
#define SS_BEAM_QUANTITIES 10u
typedef struct SSBeamView {
 SSBeamHistory *history;
 SSOrdinaryUi ordinary;
 bool scrubbing,open_presets;
 size_t frame,section,fiber;
 unsigned quantity,frame_events,pick_events,field_events,reload_events;
 bool playing,deformed,shared,dragging,show_presets;
 Uint8 drag_button;
 double cursor,magnification,zoom,pan_x,pan_y;
 char notice[192];
 int width,height;
} SSBeamView;
void ss_beam_view_init(SSBeamView *);
bool ss_beam_view_open(SSBeamView *,const char *);
void ss_beam_view_destroy(SSBeamView *);
void ss_beam_ui_sync(SSBeamView *,int,int);
bool ss_beam_ui_event(SSBeamView *,const SDL_Event *);
bool ss_beam_event(SSBeamView *,const SDL_Event *);
void ss_beam_advance(SSBeamView *,double seconds);
double ss_beam_value(const SSBeamView *,size_t frame,size_t section,size_t fiber,bool *available);
void ss_beam_range(const SSBeamView *,double *,double *);
const char *ss_beam_quantity(unsigned);
const char *ss_beam_units(unsigned);
cJSON *ss_beam_readback(const SSBeamView *);
void ss_beam_position(const CoreStructuralFiberBeamResult *,size_t,double,double,double *,double *);
bool ss_beam_draw(KitRenderContext *,SSBeamView *,int,int);
int ss_beam_main(int,char **);
#endif
