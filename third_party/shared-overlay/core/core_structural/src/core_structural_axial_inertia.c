#include "core_structural_dynamic_internal.h"
#include <string.h>

/* Integral rho A N^T N ds for N=[(1-s)I, s I] on translations.
 * The isotropic two-dimensional blocks are already in world coordinates.
 * Rotations are not interpolation coordinates of an axial line member. */
void cd_axial_mass(double mass,double out[36]) {
    memset(out,0,36*sizeof(double));
    for(size_t j=0;j<2;j++) {
        out[j*6+j]=out[(j+3)*6+j+3]=mass/3;
        out[j*6+j+3]=out[(j+3)*6+j]=mass/6;
    }
}
