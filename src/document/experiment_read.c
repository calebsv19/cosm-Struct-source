#include "../materials/beam_document.h"
#include "document_internal.h"
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <stdlib.h>
#include <stdio.h>
static void refuse(CoreStructuralDiagnostic *d,const char *s){d->status=CORE_STRUCTURAL_INVALID_MODEL;snprintf(d->message,sizeof(d->message),"%s",s);}
cJSON *ss_experiment_read_json(const char *path,CoreStructuralDiagnostic *d){
 int fd=open(path,O_RDONLY|O_NOFOLLOW|O_NONBLOCK);struct stat st;if(fd<0){refuse(d,"Cannot open scene");return NULL;}if(fstat(fd,&st)||!S_ISREG(st.st_mode)||st.st_size<1||st.st_size>1024*1024){close(fd);refuse(d,"Scene must be a regular file within1MiB");return NULL;}
 size_t n=(size_t)st.st_size,at=0;char *raw=calloc(n+1,1);if(!raw){close(fd);return NULL;}while(at<n){ssize_t k=read(fd,raw+at,n-at);if(k<=0)break;at+=(size_t)k;}char tail;struct stat after;bool ok=at==n&&read(fd,&tail,1)==0&&!fstat(fd,&after)&&after.st_size==st.st_size&&after.st_mtimespec.tv_sec==st.st_mtimespec.tv_sec&&after.st_mtimespec.tv_nsec==st.st_mtimespec.tv_nsec;close(fd);cJSON *root=ok&&ss_json_lexical((unsigned char *)raw,n)?cJSON_ParseWithLengthOpts(raw,n+1,NULL,1):NULL;free(raw);if(!root)refuse(d,"Experiment JSON read refused");return root;
}
