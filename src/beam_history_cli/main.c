/* Bounded batch bridge to the existing history/core owner, never a second solver. */
#include "../beam_view/history.h"
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static volatile sig_atomic_t stopped;
static void stop(int sig){(void)sig;stopped=1;}
static bool cancelled(void *unused){(void)unused;return stopped!=0;}
int main(int argc,char **argv){
 if(argc!=3){fprintf(stderr,"Usage: structural_sim_beam_history INPUT OUTPUT\n");return 2;}
 signal(SIGINT,stop);signal(SIGTERM,stop);
 SSBeamHistory *h=NULL;char error[192];bool ok=ss_beam_open_cancel(&h,argv[1],cancelled,NULL,error);if(!ok){fprintf(stderr,"%s\n",error);return stopped?4:3;}
 FILE *f=NULL;
 cJSON *frames=cJSON_CreateArray();for(size_t i=0;i<h->count;i++)cJSON_AddItemToArray(frames,ss_beam_result_json(h,i));char *output=ss_beam_print(frames);free(h);cJSON_Delete(frames);if(!output||stopped){free(output);return 4;}
 f=fopen(argv[2],"wx");if(!f){free(output);return 2;}ok=fputs(output,f)>=0;free(output);if(fclose(f))ok=false;return ok?0:2;
}
