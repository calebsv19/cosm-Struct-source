/* Validation-only donor probes. Link actual retained donor source; never product code. */
#include "physics/structural/structural_solver.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(void) {
    StructuralScene *scene=calloc(1,sizeof(*scene));if(!scene)return 1;
    scene->node_count=2;scene->edge_count=1;scene->material_count=1;scene->load_count=1;
    scene->nodes[0]=(StructNode){.id=1,.x=0,.y=0,.fixed_x=true,.fixed_y=true,.fixed_theta=true};
    scene->nodes[1]=(StructNode){.id=2,.x=2,.y=0};
    scene->edges[0]=(StructEdge){.id=1,.a_id=1,.b_id=2,.rest_length=2,.material_index=0,.release_b=true};
    scene->materials[0]=(StructMaterial){.youngs_modulus=200e9f,.area=.02f,.moment_inertia=.1f*.2f*.2f*.2f/12,.density=600};
    scene->loads[0]=(StructLoad){.node_id=2,.fy=-1000};
    StructuralSolveResult result={0};
    if(!structural_solve_frame(scene,&result))return 2;
    double released=scene->disp_y[1];
    scene->edges[0].release_b=false;scene->load_count=0;scene->gravity_enabled=true;scene->gravity_strength=-9.80665f;
    if(!structural_solve_frame(scene,&result))return 3;
    double gravity_shear=scene->edges[0].shear_force_a;
    ConnectedMechanicsModel *m=calloc(1,sizeof(*m));if(!m)return 4;
    m->material_count=m->section_count=m->experiment_count=m->member_count=m->support_count=m->load_count=1;m->node_count=2;
    m->materials[0]=(ConnectedMechanicsMaterial){.id="mat",.name="generic",.youngs_modulus_pa=200e9,.density_kg_per_m3=600,.allowable_stress_pa=20e6};
    m->sections[0]=(ConnectedMechanicsSection){.id="sec",.name="rect",.width_m=.1,.height_m=.2};
    m->experiments[0]=(ConnectedMechanicsExperiment){.id="case",.name="combined"};
    m->nodes[0]=(ConnectedMechanicsNode){.id="a",.experiment_id="case",.x_m=0,.y_m=0};
    m->nodes[1]=(ConnectedMechanicsNode){.id="b",.experiment_id="case",.x_m=2,.y_m=0};
    m->members[0]=(ConnectedMechanicsMember){.id="beam",.experiment_id="case",.node_a_id="a",.node_b_id="b",.material_id="mat",.section_id="sec"};
    m->supports[0]=(ConnectedMechanicsSupport){.id="fixed",.experiment_id="case",.node_id="a",.kind=CONNECTED_MECHANICS_SUPPORT_FIXED};
    m->loads[0]=(ConnectedMechanicsPointLoad){.id="tip",.experiment_id="case",.node_id="b",.force_x_n=-100000,.force_y_n=-1000};
    ConnectedMechanicsExperimentResult comparison;
    if(!connected_mechanics_sim_solve_experiment(m,"case",&comparison))return 5;
    double stress=comparison.members[0].maximum_stress_pa;
    m->load_count=0;
    if(!connected_mechanics_sim_solve_experiment(m,"case",&comparison))return 7;
    printf("{\"cms_unloaded_mass_kg\":%.17g,\"cms_unloaded_tip_m\":%.17g}\n",comparison.mass_kg,comparison.displacement_y_m[1]);
    printf("{\"physics_released_tip_m\":%.17g,\"correct_released_tip_m\":-0.0002,\"physics_gravity_recovered_shear_n\":%.17g,\"correct_gravity_shear_n\":235.3596,\"cms_combined_max_stress_pa\":%.17g,\"correct_combined_max_stress_pa\":8000000}\n",released,gravity_shear,stress);
    free(m);free(scene);
    return fabs(released+.00005)<1e-8 && fabs(gravity_shear-117.6798)<.02 && fabs(stress-5e6)<1 ? 0 : 6;
}
