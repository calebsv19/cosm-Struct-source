#ifndef SS_NATIVE_PROOF_H
#define SS_NATIVE_PROOF_H
#include <SDL2/SDL.h>
#include "vk_renderer.h"
typedef struct SSNativeProof {const char *path;unsigned stage,submitted,paused;Uint32 next;bool pause_seen,minimized,hidden,fullscreen,focus,recovered,failed;int logical,drawable;} SSNativeProof;
bool ss_native_drawable(Uint32 flags,int w,int h,int dw,int dh);
bool ss_native_proof_step(SSNativeProof *proof,SDL_Window *window,VkRenderer *renderer,unsigned submitted);
void ss_native_proof_write(const SSNativeProof *proof);
#endif
