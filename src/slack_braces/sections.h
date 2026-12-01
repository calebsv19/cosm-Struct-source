#ifndef SS_SLACK_SECTIONS_H
#define SS_SLACK_SECTIONS_H
#include "../document/document_internal.h"
#include "core_structural_nonlinear_frame.h"
#include "core_structural_section_recovery.h"
typedef struct SsSectionMember {
 size_t dof[6];double length,angle,density,area,modulus;
 bool brace;CoreStructuralSectionResult latest;
 double stress_peak,stress_time,stress_station;int face;
 double raw_peak,normal_peak,shear_peak,moment_peak;
 double force_closure,moment_closure,relative_moment_closure,transverse_load;
 bool axial_warning;
} SsSectionMember;
typedef struct SsSections {
 bool enabled;const CoreStructuralModel *model;double gravity[2];
 SsSectionMember member[CORE_STRUCTURAL_LOADED_MEMBERS];size_t observations;
} SsSections;
CoreStructuralStatus ss_sections_init(SsSections *,const CoreStructuralModel *,const CoreStructuralDynamicView *,const CoreStructuralNonlinearFields *,const double [2],CoreStructuralDiagnostic *);
CoreStructuralStatus ss_sections_update(SsSections *,const CoreStructuralNonlinearFields *,double,CoreStructuralDiagnostic *);
cJSON *ss_sections_snapshot(const SsSections *);
cJSON *ss_sections_envelope(const SsSections *);
#endif
