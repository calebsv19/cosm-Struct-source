#define _DARWIN_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#include "view.h"
#include "../results/history.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
char *s3_json_bytes(const char *path,size_t limit,size_t *size){*size=0;int fd=open(path,O_RDONLY|O_NOFOLLOW|O_NONBLOCK);if(fd<0)return NULL;struct stat st;if(fstat(fd,&st)||!S_ISREG(st.st_mode)||st.st_size<1||(size_t)st.st_size>limit){close(fd);return NULL;}size_t expected=(size_t)st.st_size;char *b=malloc(expected+1);if(!b){close(fd);return NULL;}size_t n=0;while(n<expected){ssize_t got=read(fd,b+n,expected-n);if(got<=0)break;n+=(size_t)got;}close(fd);if(n!=expected){free(b);return NULL;}b[n]=0;*size=n;return b;}
cJSON *s3_json_read(const char *path,size_t limit){size_t n;char *bytes=s3_json_bytes(path,limit,&n);if(!bytes)return NULL;cJSON *r=ss_inspection_parse(bytes,n);free(bytes);return r;}
bool s3_json_write(const char *path,const cJSON *r){char tmp[8192];if(snprintf(tmp,sizeof(tmp),"%s.tmp-%ld",path,(long)getpid())>=(int)sizeof(tmp))return false;char *b=ss_history_print(r);if(!b)return false;int fd=open(tmp,O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0600);bool ok=fd>=0;if(ok){size_t len=strlen(b),n=0;while(n<len){ssize_t wrote=write(fd,b+n,len-n);if(wrote<=0)break;n+=(size_t)wrote;}ok=n==len&&fsync(fd)==0;if(close(fd))ok=false;if(ok){ok=rename(tmp,path)==0;if(ok){char parent[8192];snprintf(parent,sizeof(parent),"%s",path);char *slash=strrchr(parent,'/');if(slash){*slash=0;int dir=open(parent,O_RDONLY|O_DIRECTORY);ok=dir>=0&&fsync(dir)==0;if(dir>=0)close(dir);}}}if(!ok)unlink(tmp);}free(b);return ok;}
void s3_state_load(S3View *v,const char *root){char path[8192];snprintf(path,sizeof(path),"%s/thermal-display.json",root);cJSON *r=s3_json_read(path,16384);if(r&&!s3_restore(v,r))snprintf(v->notice,sizeof(v->notice),"Saved display is stale/invalid; current view retained");cJSON_Delete(r);}
bool s3_state_save(const S3View *v,const char *root){char path[8192];snprintf(path,sizeof(path),"%s/thermal-display.json",root);cJSON *r=s3_display(v);cJSON_ReplaceItemInObjectCaseSensitive(r,"playing",cJSON_CreateBool(false));bool ok=s3_json_write(path,r);cJSON_Delete(r);return ok;}
