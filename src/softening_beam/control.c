#include "lab.h"
#include "../beam_lab/lab.h"
#include "../materials/beam_document.h"
#include <math.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdlib.h>
#include <string.h>
static bool publish(SSSofteningBeamLab *s,CoreStructuralStatus status,const CoreStructuralSofteningBeamResult *r,const CoreStructuralDiagnostic *d){
 if(status!=CORE_STRUCTURAL_OK){s->refused++;s->ramping=false;snprintf(s->error,sizeof(s->error),"%.180s",d->message);return false;}if(r->separated&&!s->accepted.separated&&s->history_count<511){unsigned e=s->history_count++;s->sag_history[e]=r->separation_sag_m;s->moment_history[e]=r->separation_moment_nm;}s->accepted=*r;s->published++;s->error[0]=0;
 if(s->history_count==512){memmove(s->sag_history,s->sag_history+1,511*sizeof(double));memmove(s->moment_history,s->moment_history+1,511*sizeof(double));s->history_count=511;}unsigned i=s->history_count++;s->sag_history[i]=r->separated?r->separation_sag_m:r->sag_m;s->moment_history[i]=r->moment_nm;return true;
}
bool ss_sb_set(SSSofteningBeamLab *s,double sag){
 if(!s||!isfinite(sag)||sag<0||sag>s->doc.maximum)return false;
 if(s->accepted.separated)return true;
 if(sag==s->accepted.sag_m&&s->published)return true;CoreStructuralDiagnostic d={0};CoreStructuralSofteningBeamResult r;CoreStructuralStatus status=core_structural_softening_beam_step(s->owner,s->accepted.step,sag,32,NULL,NULL,&r,&d);return publish(s,status,&r,&d);
}
bool ss_sb_release(SSSofteningBeamLab *s){if(!s)return false;s->ramping=false;if(s->accepted.separated)return true;CoreStructuralDiagnostic d={0};CoreStructuralSofteningBeamResult r;CoreStructuralStatus status=core_structural_softening_beam_unload(s->owner,s->accepted.step,NULL,NULL,&r,&d);return publish(s,status,&r,&d);}
bool ss_sb_reset(SSSofteningBeamLab *s){
 CoreStructuralSofteningBeam *owner=NULL;CoreStructuralDiagnostic d={0};if(core_structural_softening_beam_create(&s->doc.model,&owner,&d)!=CORE_STRUCTURAL_OK)return false;core_structural_softening_beam_destroy(s->owner);s->owner=owner;memset(&s->accepted,0,sizeof(s->accepted));s->history_count=0;s->published=0;s->refused=0;s->slider=s->ramping=false;return ss_sb_set(s,0);
}
void ss_sb_destroy(SSSofteningBeamLab *s){if(s){core_structural_softening_beam_destroy(s->owner);cJSON_Delete(s->document);free(s);}}
bool ss_sb_open(SSLab *lab,const char *path){
 CoreStructuralDiagnostic d={0};cJSON *root=ss_experiment_read_json(path,&d);SSSofteningBeamLab *s=calloc(1,sizeof(*s));if(!s){cJSON_Delete(root);return false;}
 if(!root||!ss_sb_decode(root,&s->doc,&d)){cJSON_Delete(root);free(s);snprintf(lab->error,sizeof(lab->error),"%.180s",d.message);return false;}s->document=root;snprintf(s->path,sizeof(s->path),"%s",path);
 if(!ss_sb_reset(s)||!ss_sb_set(s,s->doc.sag)){ss_sb_destroy(s);return false;}
 ss_sb_destroy(lab->softening_beam);lab->softening_beam=s;lab->softening_beam_mode=true;lab->plastic_frame_mode=lab->scene_mode=lab->history_mode=lab->browser=lab->ramping=false;lab->selected_preset=s->doc.model.separation_damage?19:18;return true;
}
bool ss_sb_save(SSSofteningBeamLab *s,const char *path){
 cJSON *copy=cJSON_Duplicate(s->document,true);if(!copy)return false;cJSON *controls=cJSON_GetObjectItemCaseSensitive(copy,"controls");cJSON_ReplaceItemInObjectCaseSensitive(controls,"sag_m",cJSON_CreateNumber(s->accepted.sag_m));char *raw=cJSON_PrintUnformatted(copy);cJSON_Delete(copy);int fd=raw?open(path,O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0600):-1;bool ok=false;
 if(fd>=0){size_t n=strlen(raw);ssize_t written=write(fd,raw,n);int closed=close(fd);ok=written==(ssize_t)n&&!closed;if(!ok)unlink(path);}free(raw);if(ok)s->error[0]=0;else snprintf(s->error,sizeof(s->error),"Save copy needs a new writable filename");return ok;
}
static void controls_sync(SSSofteningBeamLab *s,int w,int h){ss_ui_begin(&s->ordinary,1,w,h,0);ss_ui_add(&s->ordinary,SS_UI_PRESETS,(KitRenderRect){w-174,12,144,36},true);ss_ui_add(&s->ordinary,SS_UI_UNLOAD,(KitRenderRect){w-345,400,285,45},true);ss_ui_add(&s->ordinary,SS_UI_RUN,(KitRenderRect){w-345,460,285,45},true);ss_ui_add(&s->ordinary,SS_UI_RESET,(KitRenderRect){w-345,520,285,45},true);ss_ui_finish(&s->ordinary);}
void ss_sb_ui_sync(SSSofteningBeamLab *s,int w,int h){controls_sync(s,w,h);}
static bool slider(SSSofteningBeamLab *s,int x,int w){return ss_sb_set(s,s->doc.maximum*fmin(1,fmax(0,(x-(w-345))/285.)));}
bool ss_sb_event(SSSofteningBeamLab *s,const SDL_Event *e,int w,int h){
 controls_sync(s,w,h);unsigned action=0;bool used=ss_ui_event(&s->ordinary,e,&action);if(action==SS_UI_PRESETS){s->browser=true;s->ramping=s->slider=false;return true;}if(action==SS_UI_UNLOAD)return ss_sb_release(s);if(action==SS_UI_RESET)return ss_sb_reset(s);if(action==SS_UI_RUN){s->ramping=!s->ramping;s->start=s->accepted.sag_m;s->seconds=0;return true;}if(used)return true;
 if(e->type==SDL_KEYDOWN&&!e->key.repeat){SDL_Keycode k=e->key.keysym.sym;if(k==SDLK_p){s->browser=true;s->ramping=false;return true;}if(k==SDLK_r)return ss_sb_reset(s);if(k==SDLK_u)return ss_sb_release(s);if(k==SDLK_SPACE){s->ramping=!s->ramping;s->start=s->accepted.sag_m;s->seconds=0;return true;}}
 if(e->type==SDL_MOUSEBUTTONDOWN&&e->button.button==SDL_BUTTON_LEFT&&e->button.x>=w-365&&e->button.x<=w-40&&abs(e->button.y-225)<=20){s->slider=true;s->ramping=false;return slider(s,e->button.x,w);}if(e->type==SDL_MOUSEMOTION&&s->slider)return slider(s,e->motion.x,w);if(e->type==SDL_MOUSEBUTTONUP&&e->button.button==SDL_BUTTON_LEFT&&s->slider){bool ok=slider(s,e->button.x,w);s->slider=false;return ok;}if(e->type==SDL_WINDOWEVENT&&e->window.event==SDL_WINDOWEVENT_FOCUS_LOST){s->slider=false;s->ramping=false;}return false;
}
void ss_sb_advance(SSSofteningBeamLab *s,double dt){if(!s||!s->ramping||!isfinite(dt)||dt<0)return;s->seconds=fmin(4,s->seconds+fmin(dt,.1));ss_sb_set(s,s->start+(s->doc.maximum-s->start)*s->seconds/4);if(s->seconds>=4||s->accepted.separated)s->ramping=false;}
cJSON *ss_sb_readback(const SSSofteningBeamLab *s){cJSON *j=cJSON_CreateObject();cJSON_AddStringToObject(j,"schema","structural_sim_softening_beam_lab_v1");cJSON_AddNumberToObject(j,"published",s->published);cJSON_AddNumberToObject(j,"refused",s->refused);cJSON_AddBoolToObject(j,"held",s->slider);cJSON_AddStringToObject(j,"error",s->error);cJSON_AddItemToObject(j,"accepted",ss_sb_result(&s->doc,&s->accepted));return j;}
