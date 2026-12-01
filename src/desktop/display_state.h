#ifndef SS_DISPLAY_STATE_H
#define SS_DISPLAY_STATE_H
#include "../ui/shell.h"
typedef struct SSDisplayState {cJSON *root;bool pending;char status[128];int width,height;} SSDisplayState;
void ss_display_load(SSDisplayState *state,const char *directory);
void ss_display_restore(SSDisplayState *state,SSWorkbenchView *view,SSInspection *snapshot,bool explicit_case);
bool ss_display_save(SSDisplayState *state,const char *directory,const SSWorkbenchView *view,const SSInspection *snapshot,int width,int height);
void ss_display_destroy(SSDisplayState *state);
#endif
