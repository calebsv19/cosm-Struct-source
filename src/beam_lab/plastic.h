#ifndef SS_LAB_PLASTIC_H
#define SS_LAB_PLASTIC_H
#include "lab.h"
#define SS_LAB_PLASTIC_MAX_LOAD 32000.
typedef struct SSLabPlastic {
 CoreStructuralFiberBeam *owner;
 CoreStructuralFiberBeamModel model;
 CoreStructuralFiberThermalLaw law;
 CoreStructuralFiberBeamResult accepted;
 uint64_t epoch;
 SSMaterialProfile profile;
 double peak_load;
} SSLabPlastic;
void ss_lab_plastic_destroy(SSLabPlastic *);
bool ss_lab_plastic_step(SSLabPlastic *,SSLabParameters,size_t,SSLabSolution *);
#endif
