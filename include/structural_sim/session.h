#ifndef STRUCTURAL_SIM_SESSION_H
#define STRUCTURAL_SIM_SESSION_H
#include "core_structural.h"
#include "core_structural_membrane.h"
#include "core_structural_plate.h"

typedef struct StructuralSimSession {
    CoreStructuralAnalysis *analysis;
    uint64_t revision;
} StructuralSimSession;

void structural_sim_session_init(StructuralSimSession *session);
void structural_sim_session_destroy(StructuralSimSession *session);
CoreStructuralStatus structural_sim_session_apply(StructuralSimSession *session,
    const CoreStructuralModel *candidate, uint64_t expected_revision,
    CoreStructuralDiagnostic *diagnostic);
CoreStructuralStatus structural_sim_session_solve(StructuralSimSession *session,
    uint64_t expected_revision, CoreStructuralFrameResult *out,
    CoreStructuralDiagnostic *diagnostic);
CoreStructuralStatus structural_sim_session_read_result(const StructuralSimSession *session,
    uint64_t expected_revision, CoreStructuralFrameResult *out,
    CoreStructuralDiagnostic *diagnostic);
CoreStructuralStatus structural_sim_session_solve_membrane(StructuralSimSession *,uint64_t,CoreStructuralMembraneResult *,CoreStructuralDiagnostic *);
CoreStructuralStatus structural_sim_session_read_membrane(const StructuralSimSession *,uint64_t,CoreStructuralMembraneResult *,CoreStructuralDiagnostic *);
CoreStructuralStatus structural_sim_session_read_plate(const StructuralSimSession *,uint64_t,CoreStructuralPlateResult *,CoreStructuralDiagnostic *);
CoreStructuralStatus structural_sim_session_solve_plate(StructuralSimSession *,uint64_t,CoreStructuralPlateResult *,CoreStructuralDiagnostic *);
#endif
