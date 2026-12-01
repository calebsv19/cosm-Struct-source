#ifndef SS_HISTORY_CONTROLS_H
#define SS_HISTORY_CONTROLS_H
#include "../ui/shell.h"
#include <SDL2/SDL.h>
bool ss_history_event(SSWorkbenchView *,SSInspection *,const SDL_Event *);
bool ss_reader_history(SSHistory *,SSInspection *,const char *,const char *,const char *,const char *);
void ss_history_proof(const char *,const SSWorkbenchView *,const SSInspection *);
#endif
