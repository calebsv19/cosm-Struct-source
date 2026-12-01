#ifndef SS_READER_BRIDGE_H
#define SS_READER_BRIDGE_H
#include "../inspection/snapshot.h"
bool ss_reader_load(SSInspection *s,const char *reader,const char *workspace,const char *request,const char *case_id);
bool ss_reader_model(SSInspection *s,const char *reader,const char *workspace,const char *path,const char *binary);
void ss_discard_modal_input(void);
const char *ss_pick_document(const char *title);
const char *ss_pick_workspace_manifest(void);
#endif
