#include "core_structural_frame_internal.h"
#include <math.h>

static size_t geometric_rank(CsFrameWorkspace *w) {
    size_t rank = 0, rows = w->geometry_rows, n = w->compiled.free_count;
    for (size_t col = 0; col < n && rank < rows; ++col) {
        size_t pivot = rank;
        for (size_t r = rank+1; r < rows; ++r)
            if (fabs(w->geometry[r*CS_FRAME_DOF+col]) > fabs(w->geometry[pivot*CS_FRAME_DOF+col])) pivot = r;
        if (fabs(w->geometry[pivot*CS_FRAME_DOF+col]) <= 1e-12) continue;
        for (size_t j = col; j < n; ++j) {
            double swap = w->geometry[rank*CS_FRAME_DOF+j];
            w->geometry[rank*CS_FRAME_DOF+j] = w->geometry[pivot*CS_FRAME_DOF+j];
            w->geometry[pivot*CS_FRAME_DOF+j] = swap;
        }
        for (size_t r = rank+1; r < rows; ++r) {
            double factor = w->geometry[r*CS_FRAME_DOF+col] / w->geometry[rank*CS_FRAME_DOF+col];
            for (size_t j = col; j < n; ++j) w->geometry[r*CS_FRAME_DOF+j] -= factor*w->geometry[rank*CS_FRAME_DOF+j];
        }
        ++rank;
    }
    return rank;
}
/* Raw scaled numerical kernel: rhs changes force -> normalized -> displacement;
 * full/reduced/geometry/scale are mixed, never one physical quantity. */
static CoreStructuralStatus cs_frame_dense_scaled_solve_assumed_si(CsFrameWorkspace *w, CoreStructuralFrameResult *r,
                                    CoreStructuralDiagnostic *d) {
    size_t n = w->compiled.free_count;
    r->free_coordinates = n; r->geometric_rank = geometric_rank(w);
    if (r->geometric_rank < n)
        return cs_diagnostic(d, CORE_STRUCTURAL_UNDERCONSTRAINED, NULL, "Frame has a geometric mechanism or unsupported free coordinate");
    r->minimum_scaled_pivot = 1;
    for (size_t i = 0; i < n; ++i) {
        double diag = w->reduced[i*CS_FRAME_DOF+i];
        if (!(diag > 0) || !isfinite(diag)) return cs_diagnostic(d, CORE_STRUCTURAL_ILL_CONDITIONED, NULL, "Invalid stiffness scale for geometrically restrained frame");
        w->scale[i] = sqrt(diag);
    }
    for (size_t i = 0; i < n; ++i) {
        w->rhs[i] /= w->scale[i];
        for (size_t j = 0; j < n; ++j) w->reduced[i*CS_FRAME_DOF+j] =
            (w->reduced[i*CS_FRAME_DOF+j] / w->scale[i]) / w->scale[j];
    }
    for (size_t i = 0; i < n; ++i) {
        double row = 0;
        for (size_t j = 0; j < n; ++j) row += fabs(w->reduced[i*CS_FRAME_DOF+j]);
        if (row > w->scaled_stiffness_norm) w->scaled_stiffness_norm = row;
    }
    for (size_t i = 0; i < n; ++i) for (size_t j = 0; j <= i; ++j) {
        double value = w->reduced[i*CS_FRAME_DOF+j];
        for (size_t k = 0; k < j; ++k) value -= w->reduced[i*CS_FRAME_DOF+k]*w->reduced[j*CS_FRAME_DOF+k];
        if (!isfinite(value)) return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, NULL, "Nonfinite scaled factorization");
        if (i == j) {
            if (value < r->minimum_scaled_pivot) r->minimum_scaled_pivot = value;
            if (value <= 1e-10) return cs_diagnostic(d, CORE_STRUCTURAL_ILL_CONDITIONED, NULL, "Geometrically restrained frame has insufficient scaled stiffness pivot");
            w->reduced[i*CS_FRAME_DOF+j] = sqrt(value);
        } else w->reduced[i*CS_FRAME_DOF+j] = value/w->reduced[j*CS_FRAME_DOF+j];
    }
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < i; ++j) w->rhs[i] -= w->reduced[i*CS_FRAME_DOF+j]*w->rhs[j];
        w->rhs[i] /= w->reduced[i*CS_FRAME_DOF+i];
    }
    for (size_t i = n; i-- > 0;) {
        for (size_t j = i+1; j < n; ++j) w->rhs[i] -= w->reduced[j*CS_FRAME_DOF+i]*w->rhs[j];
        w->rhs[i] /= w->reduced[i*CS_FRAME_DOF+i];
    }
    for (size_t i = 0; i < n; ++i) {
        w->rhs[i] /= w->scale[i];
        if (!isfinite(w->rhs[i])) return cs_diagnostic(d, CORE_STRUCTURAL_NUMERICAL_FAILURE, NULL, "Nonfinite displacement");
    }
    return CORE_STRUCTURAL_OK;
}

CoreStructuralStatus cs_frame_linear(CsFrameWorkspace *w, CoreStructuralFrameResult *r,
                                    CoreStructuralDiagnostic *d) {
    return cs_frame_dense_scaled_solve_assumed_si(w,r,d);
}
