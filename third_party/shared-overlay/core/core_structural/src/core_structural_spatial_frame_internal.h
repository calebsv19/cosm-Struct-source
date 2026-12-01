#ifndef CS_SPATIAL_FRAME_INTERNAL_H
#define CS_SPATIAL_FRAME_INTERNAL_H
#include "core_structural_thermal_strain.h"
#include "core_structural_spatial_internal.h"
/* Compensated dot products, matching the transient owner's cancellation policy. */
#include <math.h>
typedef struct SfSum { double value,error; } SfSum;
static inline void sf_add(SfSum *s,double x){double t=s->value+x;s->error+=fabs(s->value)>=fabs(x)?(s->value-t)+x:(x-t)+s->value;s->value=t;}
static inline void sf_product(SfSum *s,double a,double b){double p=a*b;sf_add(s,p);sf_add(s,fma(a,b,-p));}
static inline double sf_total(SfSum s){return s.value+s.error;}
#define SF_N 512u
#define SF_C 1152u
typedef struct SfMap { unsigned count,index[3]; double value[3]; } SfMap;
typedef struct SfElement { CoreStructuralSpatialFrameElement element; SfMap map[12]; size_t member; } SfElement;
typedef struct SfShell { CoreStructuralSpatialShellElement element; SfMap map[24]; size_t panel,nodes[4]; double equivalent_load[24]; } SfShell;
typedef struct SfWork {
    const double *admission_mass;
    const CoreStructuralThermalStrainInput *thermal; double thermal_f[SF_N];
    bool prescribed;size_t prescribed_coordinate;double constraint_values[SF_C];
    size_t n,nc,nf,inactive; double *k,*f,*u,*c,*t,*reduced,*rhs,*scale;
    SfElement elements[128]; SfShell shells[64]; double joint_rows[64][6][12]; unsigned joint_nodes[64][2];
    size_t pivots[512],freecols[512];
} SfWork;
struct CoreStructuralSpatialAnalysis { CoreStructuralSpatialModel model; CoreStructuralSpatialLayout layout; bool accepted; CoreStructuralSpatialStaticResult result; };
CoreStructuralStatus sf_validate(const CoreStructuralSpatialModel *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_assemble(const CoreStructuralSpatialAnalysis *,double,SfWork *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_constraints(const CoreStructuralSpatialAnalysis *,SfWork *,size_t,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_linear(SfWork *,CoreStructuralSpatialStaticResult *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_recover(const CoreStructuralSpatialAnalysis *,SfWork *,CoreStructuralSpatialStaticResult *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_shell_assemble(const CoreStructuralSpatialAnalysis *,double,SfWork *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_shell_recover(const CoreStructuralSpatialAnalysis *,SfWork *,CoreStructuralSpatialStaticResult *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_shell_validate(const CoreStructuralSpatialModel *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_shell_material(const CoreStructuralSpatialMaterial *,CoreStructuralMaterial *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_shell_operators(double,double,double,double,double[4],double[3][24],double[3][24],double[2][24],double[24],double *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_thermal_validate(const CoreStructuralSpatialAnalysis *,const CoreStructuralThermalStrainInput *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_thermal_element(SfWork *,SfElement *,const CoreStructuralSpatialMember *,const CoreStructuralSpatialMaterial *,const CoreStructuralSpatialSection *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_thermal_recover(const CoreStructuralSpatialAnalysis *,SfWork *,CoreStructuralSpatialStaticResult *,CoreStructuralDiagnostic *);
CoreStructuralStatus sf_solve_prescribed(CoreStructuralSpatialAnalysis *,double,const CoreStructuralThermalStrainInput *,CoreStructuralSpatialStaticResult *,CoreStructuralDiagnostic *);
void sf_row(SfWork *,const double *);
#endif
