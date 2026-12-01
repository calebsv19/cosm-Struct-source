#include "../src/beam_view/history.h"
#include <stdio.h>
#include <stdlib.h>
int main(int argc,char **argv){if(argc!=2)return 2;SSBeamHistory *h=NULL;char error[192];if(!ss_beam_open(&h,argv[1],error)){fprintf(stderr,"%s\n",error);return 3;}cJSON *frames=cJSON_CreateArray();for(size_t i=0;i<h->count;i++)cJSON_AddItemToArray(frames,ss_beam_result_json(h,i));char *text=cJSON_PrintUnformatted(frames);if(!text){free(h);cJSON_Delete(frames);return 4;}puts(text);free(text);cJSON_Delete(frames);free(h);return 0;}
