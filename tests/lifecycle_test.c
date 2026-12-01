#include "../src/app/app_internal.h"
#include "core_base.h"
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "lifecycle line %d\n", __LINE__); return 1; } } while (0)
int main(void) {
    for (unsigned stop = 0; stop <= 6; ++stop) {
        StructuralSimApp a; memset(&a, 0, sizeof(a));
        for (unsigned stage = 0; stage < stop; ++stage) CHECK(ss_stage(&a, (SsStage)stage));
        a.candidate = core_calloc(1, sizeof(*a.candidate)); CHECK(a.candidate);
        structural_sim_app_shutdown(&a);
        CHECK(a.shutdown && !a.candidate && !a.session.analysis);
        structural_sim_app_shutdown(&a); CHECK(a.shutdown);
        CHECK(!ss_stage(&a, SS_BOOTSTRAP));
    }
    StructuralSimApp a; memset(&a, 0, sizeof(a));
    CHECK(!ss_stage(&a, SS_RUN_LOOP));
    structural_sim_app_shutdown(&a);
    puts("lifecycle: every partial-start boundary, order guard, idempotent teardown pass");
    return 0;
}
