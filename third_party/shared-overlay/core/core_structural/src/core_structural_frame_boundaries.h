#ifndef CORE_STRUCTURAL_FRAME_BOUNDARIES_H
#define CORE_STRUCTURAL_FRAME_BOUNDARIES_H
#include "core_structural_frame_internal.h"
#include "core_structural_frame_physical.h"
#include <math.h>
#include <string.h>

/* Directional C carriers, not registry frame identities. Each basis is supplied
 * at runtime for one member. Its identity, orthonormality and endpoint reference
 * remain admitted/audited assumptions. No fake global "member-local" frame. */
typedef struct { double cosine, sine; } CsFrameMemberBasis;
typedef struct { CsPhysicalCoordinates value; } CsFrameWorldCoordinates;
typedef struct { CsPhysicalCoordinates value; } CsFrameLocalCoordinates;
typedef struct { CsPhysicalLoads value; } CsFrameWorldLoads;
typedef struct { CsPhysicalLoads value; } CsFrameLocalLoads;
typedef struct { double x, y; } CsFrameWorldLineLoad;
typedef struct { double x, y; } CsFrameLocalLineLoad;
typedef struct { double value[6][6]; } CsFrameLocalMatrix;
typedef struct { double value[6][6]; } CsFrameWorldMatrix;
typedef struct { size_t index[6]; } CsFrameWorldDofs;

static inline CsFrameWorldDofs cs_frame_world_dofs_assumed_order(size_t a, size_t b) {
    CsFrameWorldDofs map = {{a,a+1,a+2,b,b+1,b+2}};
    return map;
}
static inline void cs_frame_world_coordinates_restore_assumed_si(
    const double *u, const CsFrameWorldDofs *map, CsFrameWorldCoordinates *out) {
    double ordered[6];
    for (size_t i=0;i<6;++i) ordered[i]=u[map->index[i]];
    cs_physical_coordinates_restore_assumed_si(ordered,&out->value);
}
static inline void cs_frame_world_to_local_coordinates(const CsFrameMemberBasis *basis,
    const CsFrameWorldCoordinates *world, CsFrameLocalCoordinates *local) {
    double c=basis->cosine, s=basis->sine;
    for (size_t end=0;end<2;++end) {
        size_t i=end*2;
        local->value.translation[i]=c*world->value.translation[i]+s*world->value.translation[i+1];
        local->value.translation[i+1]=-s*world->value.translation[i]+c*world->value.translation[i+1];
        local->value.rotation[end]=world->value.rotation[end];
    }
}
static inline void cs_frame_local_coordinates_pack_assumed_order(
    const CsFrameLocalCoordinates *local, double ordered[6]) {
    ordered[0]=local->value.translation[0];ordered[1]=local->value.translation[1];ordered[2]=local->value.rotation[0];
    ordered[3]=local->value.translation[2];ordered[4]=local->value.translation[3];ordered[5]=local->value.rotation[1];
}
static inline void cs_frame_world_to_local_line_load(const CsFrameMemberBasis *basis,
    const CsFrameWorldLineLoad *world, CsFrameLocalLineLoad *local) {
    local->x=basis->cosine*world->x+basis->sine*world->y;
    local->y=-basis->sine*world->x+basis->cosine*world->y;
}
/* Rotates nodal components at the same two endpoints. Moments are axial scalars
 * in this proper planar rotation; no point translation or moment rebasing. */
static inline void cs_frame_local_to_world_loads(const CsFrameMemberBasis *basis,
    const CsFrameLocalLoads *local, CsFrameWorldLoads *world) {
    double c=basis->cosine, s=basis->sine;
    for(size_t end=0;end<2;++end) {
        size_t i=end*2;
        world->value.force[i]=c*local->value.force[i]-s*local->value.force[i+1];
        world->value.force[i+1]=s*local->value.force[i]+c*local->value.force[i+1];
        world->value.moment[end]=local->value.moment[end];
    }
}
static inline void cs_frame_local_matrix_pack_assumed_si(const CsPhysicalStiffness *k,
    CsFrameLocalMatrix *local) { cs_physical_dense_pack(k,local->value); }
static inline void cs_frame_world_matrix_restore_assumed_si(const double raw[36],
    CsFrameWorldMatrix *world) { memcpy(world->value,raw,sizeof(world->value)); }
static inline void cs_frame_local_release_condense(CsFrameLocalMatrix *local,
    bool release_a, bool release_b) {
    double (*k)[6]=local->value;
    if(release_a && release_b) {
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)
            if(i%3!=0 || j%3!=0) k[i][j]=0;
    } else if(release_a || release_b) {
        size_t r=release_a ? 2u : 5u;
        double pivot=k[r][r];
        for(size_t i=0;i<6;++i)if(i!=r)
            for(size_t j=0;j<6;++j)if(j!=r) k[i][j]-=k[i][r]*(k[r][j]/pivot);
        for(size_t i=0;i<6;++i)k[i][r]=k[r][i]=0;
    }
}
static inline bool cs_frame_local_to_world_stiffness(const CsFrameMemberBasis *basis,
    const CsFrameLocalMatrix *local, CsFrameWorldMatrix *world) {
    double c=basis->cosine,s=basis->sine;
    double t[6][6]={{c,s,0,0,0,0},{-s,c,0,0,0,0},{0,0,1,0,0,0},
        {0,0,0,c,s,0},{0,0,0,-s,c,0},{0,0,0,0,0,1}};
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j) {
        double value=0;
        for(size_t k=0;k<6;++k)for(size_t l=0;l<6;++l)
            value+=t[k][i]*local->value[k][l]*t[l][j];
        if(!isfinite(value)) return false;
        world->value[i][j]=value;
    }
    return true;
}
static inline void cs_frame_released_rotations_assumed_si(const double k[36],
    bool release_a, bool release_b, const CsFrameLocalLoads *rhs, double rotations[2]) {
    rotations[0]=rotations[1]=0;
    if(release_a && release_b) {
        double ratio=k[5*6+2]/k[2*6+2];
        rotations[1]=(rhs->value.moment[1]-ratio*rhs->value.moment[0])/(k[5*6+5]-ratio*k[2*6+5]);
        rotations[0]=(rhs->value.moment[0]-k[2*6+5]*rotations[1])/k[2*6+2];
    } else if(release_a) rotations[0]=rhs->value.moment[0]/k[2*6+2];
    else if(release_b) rotations[1]=rhs->value.moment[1]/k[5*6+5];
}
static inline void cs_frame_local_release_load_assumed_si(const CsFrameElement *e,
    CsFrameLocalLoads *local) {
    double load[6], rotations[2];
    cs_physical_loads_pack(&local->value,load);
    cs_frame_released_rotations_assumed_si(e->local_stiffness,e->release_a,e->release_b,local,rotations);
    for(size_t j=0;j<6;++j) {
        if(e->release_a) load[j]-=e->local_stiffness[j*6+2]*rotations[0];
        if(e->release_b) load[j]-=e->local_stiffness[j*6+5]*rotations[1];
    }
    if(e->release_a)load[2]=0;
    if(e->release_b)load[5]=0;
    cs_physical_loads_restore_assumed_si(load,&local->value);
}
/* Raw heterogeneous numerical boundaries. Their arrays deliberately have no
 * homogeneous dimension/kind/frame annotation. Strict inference must refuse. */
static inline CoreStructuralStatus cs_frame_scatter_world_stiffness_assumed_si(
    const CsFrameWorldMatrix *matrix,const CsFrameWorldDofs *dofs,CsFrameWorkspace *w,
    const char *id,CoreStructuralDiagnostic *d) {
    for(size_t r=0;r<6;++r)for(size_t s=0;s<6;++s) {
        double value=matrix->value[r][s];
        double *full=&w->full[dofs->index[r]*CS_FRAME_DOF+dofs->index[s]];
        *full+=value;
        if(!isfinite(*full))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,id,"Stiffness assembly overflow");
        int rr=w->compiled.free_index[dofs->index[r]],ss=w->compiled.free_index[dofs->index[s]];
        if(rr>=0 && ss>=0)w->reduced[(size_t)rr*CS_FRAME_DOF+(size_t)ss]+=value;
    }
    return CORE_STRUCTURAL_OK;
}
static inline CoreStructuralStatus cs_frame_scatter_world_load_assumed_si(
    const CsFrameWorldLoads *world,const CsFrameWorldDofs *dofs,CsFrameWorkspace *w,
    const char *id,CoreStructuralDiagnostic *d) {
    double global[6];cs_physical_loads_pack(&world->value,global);
    for(size_t j=0;j<6;++j) {
        w->force[dofs->index[j]]+=global[j];
        int f=w->compiled.free_index[dofs->index[j]];
        if(f>=0)w->rhs[f]+=global[j];
        if(!isfinite(global[j]) || !isfinite(w->force[dofs->index[j]]) || (f>=0 && !isfinite(w->rhs[f])))
            return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,id,"Uniform load accumulation overflow");
    }
    return CORE_STRUCTURAL_OK;
}
static inline void cs_frame_restore_world_solution_assumed_si(const int *free_index,
    const double *solved_rhs,size_t total,double *world_displacement) {
    for(size_t i=0;i<total;++i) {
        int index=free_index[i];
        world_displacement[i]=index>=0 ? solved_rhs[index] : 0;
    }
}
#endif
