#ifndef SS_INSPECTION_SNAPSHOT_H
#define SS_INSPECTION_SNAPSHOT_H
#include "cJSON.h"
#include <stdbool.h>
#include <stddef.h>
typedef struct SSInspection {cJSON *root;unsigned generation;char error[256];} SSInspection;
cJSON *ss_inspection_parse(const char *bytes,size_t size);
bool ss_inspection_replace(SSInspection *s,const char *bytes,size_t size);
void ss_inspection_destroy(SSInspection *s);
const char *ss_string(const cJSON *v,const char *key);
#endif
