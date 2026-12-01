#include "structural_sim/session.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "session line %d\n", __LINE__); return 1; } } while (0)
int main(void) {
    StructuralSimSession s; structural_sim_session_init(&s);
    CoreStructuralModel *m = calloc(1, sizeof(*m)); CHECK(m);
    m->node_count = 2; m->material_count = 1; m->section_count = 1; m->member_count = 1;
    m->nodes[0] = (CoreStructuralNode){"a",0,0}; m->nodes[1] = (CoreStructuralNode){"b",2,0};
    m->materials[0] = (CoreStructuralMaterial){"generic",1e10,.25,600,1e7,1e7,1e6,CORE_STRUCTURAL_ISOTROPIC,0,0,0,0,0,0,0,0};
    m->sections[0] = (CoreStructuralSection){"rect",.1,.2};
    m->members[0] = (CoreStructuralMember){"beam","a","b","generic","rect",false,false,0};
    CoreStructuralDiagnostic d;
    CHECK(structural_sim_session_apply(&s,m,0,&d) == CORE_STRUCTURAL_OK && s.revision == 1);
    CoreStructuralAnalysis *previous = s.analysis;
    CHECK(structural_sim_session_apply(&s,m,0,&d) == CORE_STRUCTURAL_INVALID_ARGUMENT);
    CHECK(s.analysis == previous && s.revision == 1);
    m->members[0].node_b[0] = '\0';
    CHECK(structural_sim_session_apply(&s,m,1,&d) == CORE_STRUCTURAL_INVALID_MODEL);
    CHECK(s.analysis == previous && s.revision == 1);
    strcpy(m->members[0].node_b,"b"); m->nodes[1].x_m = 3;
    CHECK(structural_sim_session_apply(&s,m,1,&d) == CORE_STRUCTURAL_OK && s.revision == 2);
    CoreStructuralSummary summary;
    CHECK(core_structural_analysis_inspect(s.analysis,&summary) == CORE_STRUCTURAL_OK && summary.max_x_m == 3);
    CoreStructuralFrameResult result;memset(&result,0x5a,sizeof(result));
    CoreStructuralFrameResult old=result;
    CHECK(structural_sim_session_read_result(&s,1,&result,&d)==CORE_STRUCTURAL_INVALID_ARGUMENT);
    CHECK(memcmp(&old,&result,sizeof(result))==0);
    CHECK(structural_sim_session_solve(&s,1,&result,&d)==CORE_STRUCTURAL_INVALID_ARGUMENT);
    CHECK(memcmp(&old,&result,sizeof(result))==0);
    CHECK(structural_sim_session_solve(&s,2,&result,&d)==CORE_STRUCTURAL_UNDERCONSTRAINED);
    CHECK(memcmp(&old,&result,sizeof(result))==0);
    m->support_count=1;m->supports[0]=(CoreStructuralSupport){"anchor","a",7};
    m->load_count=1;m->loads[0]=(CoreStructuralLoad){"load","b",CORE_STRUCTURAL_NODAL,{0,-1000,0,0,0,0},0,false,false,{0}};
    CHECK(structural_sim_session_apply(&s,m,2,&d)==CORE_STRUCTURAL_OK&&s.revision==3);
    CHECK(structural_sim_session_solve(&s,3,&result,&d)==CORE_STRUCTURAL_OK);
    old=result;
    CHECK(structural_sim_session_read_result(&s,3,&result,&d)==CORE_STRUCTURAL_OK);
    CHECK(memcmp(&old,&result,sizeof(result))==0);
    m->members[0].node_b[0]='\0';
    CHECK(structural_sim_session_apply(&s,m,3,&d)==CORE_STRUCTURAL_INVALID_MODEL);
    CHECK(core_structural_analysis_read_result(s.analysis,&result,&d)==CORE_STRUCTURAL_OK);
    CHECK(memcmp(&old,&result,sizeof(result))==0);
    strcpy(m->members[0].node_b,"b");m->nodes[1].x_m=4;
    CHECK(structural_sim_session_apply(&s,m,3,&d)==CORE_STRUCTURAL_OK&&s.revision==4);
    CHECK(core_structural_analysis_read_result(s.analysis,&result,&d)==CORE_STRUCTURAL_RESULT_UNAVAILABLE);
    CHECK(memcmp(&old,&result,sizeof(result))==0);
    CHECK(structural_sim_session_solve(&s,4,&result,&d)==CORE_STRUCTURAL_OK);
    CHECK(result.solve_sequence==1);
    s.revision = UINT64_MAX;
    CHECK(structural_sim_session_apply(&s,m,UINT64_MAX,&d) == CORE_STRUCTURAL_INVALID_ARGUMENT);
    structural_sim_session_destroy(&s); structural_sim_session_destroy(&s);
    CHECK(s.analysis == NULL); free(m); puts("session: stale/invalid candidates preserve accepted owner; replacement and teardown pass");
    return 0;
}
