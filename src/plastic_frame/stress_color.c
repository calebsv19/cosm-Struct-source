#include "lab.h"
#include <math.h>
KitRenderColor ss_pf_stress_color(double ratio){
 const double neutral[3]={90,100,112},tension[3]={60,235,180},compression[3]={210,125,245};double t=sqrt(fmin(1,fabs(isfinite(ratio)?ratio:0)));const double *end=ratio>=0?tension:compression;
 return (KitRenderColor){(unsigned char)lround(neutral[0]+t*(end[0]-neutral[0])),(unsigned char)lround(neutral[1]+t*(end[1]-neutral[1])),(unsigned char)lround(neutral[2]+t*(end[2]-neutral[2])),255};
}
