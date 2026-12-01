#define _POSIX_C_SOURCE 200809L
#include "../app/app_internal.h"
#include <inttypes.h>
#include <stdlib.h>

static void print_coefficients(FILE *stream,const char *name, const double *values, size_t count) {
    (void)fprintf(stream,",\"%s\":[",name);
    for (size_t i = 0; i < count; ++i) (void)fprintf(stream,"%s%.17g",i ? "," : "",values[i]);
    (void)fputc(']',stream);
}
static void write_frame_result(FILE *stream,const CoreStructuralFrameResult *r, uint64_t revision, uint64_t fingerprint) {
    (void)fprintf(stream,"{\"schema\":\"structural_sim_frame_result_v1\",\"status\":\"ok\","
        "\"checkpoint\":\"SS1\",\"solver_profile\":\"frame_linear_uniform_v1\","
        "\"core_version\":\"%s\",\"model_revision\":%" PRIu64 ",\"solve_sequence\":%" PRIu64 ","
        "\"input_fingerprint_fnv1a64\":\"%016" PRIx64 "\",\"nodes\":[",
        core_structural_version(),revision,r->solve_sequence,fingerprint);
    for (size_t i = 0; i < r->node_count; ++i) {
        const CoreStructuralNodeResult *n = &r->nodes[i];
        (void)fprintf(stream,"%s{\"id\":\"%s\",\"ux_m\":%.17g,\"uy_m\":%.17g,\"rz_rad\":%.17g,\"active_dof_mask\":%u}",
                     i ? "," : "",n->id,n->ux_m,n->uy_m,n->rz_rad,n->active_dof_mask);
    }
    (void)fprintf(stream,"],\"supports\":[");
    for (size_t i = 0; i < r->support_count; ++i) {
        const CoreStructuralSupportResult *s = &r->supports[i];
        (void)fprintf(stream,"%s{\"id\":\"%s\",\"fx_n\":%.17g,\"fy_n\":%.17g,\"mz_nm\":%.17g}",
                     i ? "," : "",s->id,s->fx_n,s->fy_n,s->mz_nm);
    }
    (void)fprintf(stream,"],\"members\":[");
    for (size_t i = 0; i < r->member_count; ++i) {
        const CoreStructuralMemberResult *m = &r->members[i];
        (void)fprintf(stream,"%s{\"id\":\"%s\",\"end_forces\":[",i ? "," : "",m->id);
        for (size_t j = 0; j < 6; ++j) (void)fprintf(stream,"%s%.17g",j ? "," : "",m->end_forces[j]);
        (void)fprintf(stream,"],\"end_rotations_rad\":[%.17g,%.17g],\"max_tension_pa\":%.17g,\"max_compression_pa\":%.17g,"
            "\"max_shear_pa\":%.17g,\"tension_utilization\":%.17g,\"compression_utilization\":%.17g,\"shear_utilization\":%.17g,"
            "\"max_chord_deflection_m\":%.17g,\"deflection_location_m\":%.17g,\"deflection_utilization\":%.17g,"
            "\"deflection_limit_assessed\":%s,\"limits_exceeded\":%s",
            m->end_rotations_rad[0],m->end_rotations_rad[1],m->max_tension_pa,m->max_compression_pa,m->max_shear_pa,
            m->tension_utilization,m->compression_utilization,m->shear_utilization,m->max_chord_deflection_m,
            m->deflection_location_m,m->deflection_utilization,m->deflection_limit_assessed ? "true" : "false",m->limits_exceeded ? "true" : "false");
        print_coefficients(stream,"axial_force_coefficients_n",m->axial_force_coefficients_n,2);
        print_coefficients(stream,"shear_force_coefficients_n",m->shear_force_coefficients_n,2);
        print_coefficients(stream,"bending_moment_coefficients_nm",m->bending_moment_coefficients_nm,3);
        print_coefficients(stream,"axial_displacement_coefficients_m",m->axial_displacement_coefficients_m,3);
        print_coefficients(stream,"transverse_displacement_coefficients_m",m->transverse_displacement_coefficients_m,5);
        (void)fputc('}',stream);
    }
    (void)fprintf(stream,"],\"connections\":[");
    for (size_t i = 0; i < r->connection_count; ++i) {
        const CoreStructuralConnectionResult *c = &r->connections[i];
        (void)fprintf(stream,"%s{\"id\":\"%s\",\"relative_displacement\":[%.17g,%.17g,%.17g],\"force_on_a\":[%.17g,%.17g,%.17g],"
            "\"utilization\":[%.17g,%.17g,%.17g],\"force_limit_mask\":%u,\"force_assessed\":%s,\"limits_exceeded\":%s}",
            i ? "," : "",c->id,c->relative_displacement[0],c->relative_displacement[1],c->relative_displacement[2],
            c->force_on_a[0],c->force_on_a[1],c->force_on_a[2],c->utilization[0],c->utilization[1],c->utilization[2],
            c->force_limit_mask,c->force_assessed ? "true" : "false",c->limits_exceeded ? "true" : "false");
    }
    (void)fprintf(stream,"],\"diagnostics\":{\"free_coordinates\":%zu,\"geometric_rank\":%zu,"
        "\"redundant_ties\":%zu,\"inactive_rotations\":%zu,\"relative_residual\":%.17g,\"load_relative_residual\":%.17g,"
        "\"minimum_scaled_pivot\":%.17g,\"force_balance_n\":%.17g,\"moment_balance_nm\":%.17g,"
        "\"strain_energy_j\":%.17g,\"external_work_j\":%.17g,\"algebraic_strain_energy_j\":%.17g,\"algebraic_external_work_j\":%.17g,\"member_strain_energy_j\":%.17g,\"connection_strain_energy_j\":%.17g,\"max_nodal_translation_m\":%.17g,\"limits_exceeded\":%s}}\n",
        r->free_coordinates,r->geometric_rank,r->redundant_ties,r->inactive_rotations,
        r->relative_residual,r->load_relative_residual,r->minimum_scaled_pivot,r->force_balance_n,r->moment_balance_nm,
        r->strain_energy_j,r->external_work_j,r->algebraic_strain_energy_j,r->algebraic_external_work_j,
        r->member_strain_energy_j,r->connection_strain_energy_j,r->max_nodal_translation_m,r->limits_exceeded ? "true" : "false");
}

void ss_print_frame_result(const CoreStructuralFrameResult *r, uint64_t revision, uint64_t fingerprint) {
    write_frame_result(stdout,r,revision,fingerprint);
}
char *ss_frame_result_text(const CoreStructuralFrameResult *r, uint64_t revision, uint64_t fingerprint) {
    char *text = NULL;size_t length=0;
    FILE *stream=open_memstream(&text,&length);
    if (!stream) return NULL;
    write_frame_result(stream,r,revision,fingerprint);
    bool failed=ferror(stream)!=0;
    if (fclose(stream)!=0) failed=true;
    if (failed) { free(text);return NULL; }
    return text;
}
