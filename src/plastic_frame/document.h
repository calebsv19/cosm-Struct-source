#ifndef SS_PLASTIC_FRAME_DOCUMENT_H
#define SS_PLASTIC_FRAME_DOCUMENT_H
#include "../materials/beam_document.h"
#include "core_structural_plastic_frame.h"
#include "core_structural_redundant_frame.h"
#include "core_structural_frame_motion.h"
#include "core_structural_joint_failure.h"
#include "core_structural_progressive_frame.h"
#include "../material_experiments/assessment.h"
typedef struct SSPlasticFrameDocument {
 CoreStructuralPlasticFrameModel model;
 bool surface_integration[8];
 SSMaterialProfile profile[8];char node_id[9][48],member_id[8][48],title[80];
 bool progressive,secondary_enabled;size_t secondary_end;double secondary_rotation;
 bool joint_failure;size_t joint_failure_end,joint_failure_case;double joint_failure_rotation;char joint_failure_source[256],joint_failure_notes[256];
 bool joint_yielding;double joint_yield[2],joint_hardening[2];
 bool joint_compare;size_t joint_member;double joint_stiffness[2];char joint_source[256],joint_notes[256];
 bool comparison;double span,width,depth;SSMaterialLimits limits;
 double load[27],factor,minimum,maximum;
 bool motion;CoreStructuralFrameMotionSettings motion_settings;
 bool failure;size_t failure_member;double failure_factor,failure_plastic_strain;char failure_source[256],failure_notes[256];
} SSPlasticFrameDocument;
bool ss_pf_progressive_decode(const cJSON *,SSPlasticFrameDocument *,CoreStructuralDiagnostic *);
CoreStructuralStatus ss_pf_progressive_create(const SSPlasticFrameDocument *,CoreStructuralProgressiveFrame **,CoreStructuralDiagnostic *);
cJSON *ss_pf_progressive_json(const SSPlasticFrameDocument *,const CoreStructuralProgressiveFrameState *);
cJSON *ss_pf_progressive_frame_json(const SSPlasticFrameDocument *,const CoreStructuralPlasticFrameResult *,double);
cJSON *ss_pf_progressive_run(const SSPlasticFrameDocument *,const cJSON *,CoreStructuralDiagnostic *);
bool ss_pf_geometry_decode(const cJSON *,SSPlasticFrameDocument *,CoreStructuralDiagnostic *);
void ss_pf_geometry_point(const CoreStructuralPlasticFrameModel *,const CoreStructuralFiberBeamResult *,size_t,double,double *,double *);
cJSON *ss_pf_geometry_json(const SSPlasticFrameDocument *,const CoreStructuralPlasticFrameResult *);
bool ss_pf_load_bounds_decode(const cJSON *,SSPlasticFrameDocument *);
bool ss_pf_signed_bounds_compatible(const SSPlasticFrameDocument *);
bool ss_pf_section_decode(const cJSON *,SSPlasticFrameDocument *,size_t,double,double);
bool ss_pf_decode(const cJSON *,SSPlasticFrameDocument *,CoreStructuralDiagnostic *);
cJSON *ss_pf_result_json(const SSPlasticFrameDocument *,const CoreStructuralPlasticFrameResult *,double);
cJSON *ss_pf_run(const SSPlasticFrameDocument *,const cJSON *,CoreStructuralDiagnostic *);
bool ss_pf_failure_decode(const cJSON *,SSPlasticFrameDocument *,CoreStructuralDiagnostic *);
CoreStructuralStatus ss_pf_failure_create(const SSPlasticFrameDocument *,CoreStructuralRedundantFrame **,CoreStructuralDiagnostic *);
cJSON *ss_pf_failure_run(const SSPlasticFrameDocument *,const cJSON *,CoreStructuralDiagnostic *);
bool ss_pf_motion_decode(const cJSON *,SSPlasticFrameDocument *,CoreStructuralDiagnostic *);
CoreStructuralStatus ss_pf_motion_create(const SSPlasticFrameDocument *,CoreStructuralFrameMotion **,CoreStructuralDiagnostic *);
cJSON *ss_pf_motion_run(const SSPlasticFrameDocument *,const cJSON *,CoreStructuralDiagnostic *);
cJSON *ss_pf_motion_json(const SSPlasticFrameDocument *,const CoreStructuralFrameMotionState *);
bool ss_pf_jfailure_decode(const cJSON *,SSPlasticFrameDocument *,CoreStructuralDiagnostic *);
CoreStructuralStatus ss_pf_jfailure_create(const SSPlasticFrameDocument *,CoreStructuralJointFailure **,CoreStructuralDiagnostic *);
cJSON *ss_pf_jfailure_run(const SSPlasticFrameDocument *,const cJSON *,CoreStructuralDiagnostic *);
cJSON *ss_pf_jfailure_json(const SSPlasticFrameDocument *,const CoreStructuralPlasticFrameResult *,double);
bool ss_pf_joint_yield_decode(const cJSON *,SSPlasticFrameDocument *,CoreStructuralDiagnostic *);
bool ss_pf_joint_decode(const cJSON *,SSPlasticFrameDocument *,CoreStructuralDiagnostic *);
void ss_pf_joint_variant(const SSPlasticFrameDocument *,unsigned,SSPlasticFrameDocument *);
CoreStructuralStatus ss_pf_joint_create(const SSPlasticFrameDocument *,CoreStructuralPlasticFrame *[3],CoreStructuralDiagnostic *);
void ss_pf_joint_destroy(CoreStructuralPlasticFrame *[3]);
CoreStructuralStatus ss_pf_joint_step(CoreStructuralPlasticFrame *[3],const SSPlasticFrameDocument *,uint64_t,double,CoreStructuralFiberBeamCancel,void *,CoreStructuralPlasticFrameResult [3],CoreStructuralDiagnostic *);
cJSON *ss_pf_joint_run(const SSPlasticFrameDocument *,const cJSON *,CoreStructuralDiagnostic *);
cJSON *ss_pf_joint_frame_json(const SSPlasticFrameDocument *,const CoreStructuralPlasticFrameResult *,unsigned,double);
cJSON *ss_pf_joint_cases_json(const SSPlasticFrameDocument *,const CoreStructuralPlasticFrameResult [3],double);
const char *ss_pf_joint_name(unsigned);
bool ss_pf_static_stop(const SSPlasticFrameDocument *,CoreStructuralPlasticFrame *,cJSON *,double,double,int,CoreStructuralStatus,const CoreStructuralDiagnostic *);
#endif
