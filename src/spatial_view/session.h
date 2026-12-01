#ifndef S3_SESSION_H
#define S3_SESSION_H
#include "view.h"
typedef struct S3Session {char root[8192],id[48];char *last;unsigned revision,commands;bool open;} S3Session;
bool s3_session_start(S3Session *,S3View *,const char *,const char *);
bool s3_session_poll(S3Session *,S3View *);
void s3_session_close(S3Session *,S3View *);
#endif
