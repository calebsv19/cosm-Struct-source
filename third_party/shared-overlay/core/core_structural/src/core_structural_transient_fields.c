#include "core_structural_transient_internal.h"
#include "core_structural_plate_internal.h"
#include "core_base.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
CoreStructuralStatus core_structural_transient_fields(const CoreStructuralTransient *o,CoreStructuralTransientFields *out,CoreStructuralDiagnostic *d){
    if(!o||!out)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Missing transient field owner/output");
    if(core_structural_dynamic_view(o->system)->spatial)return cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Use explicit spatial transient field recovery for spatial coordinates");
    CoreStructuralTransientFields *r=core_calloc(1,sizeof(*r));if(!r)return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Transient raw field allocation failed");CoreStructuralTransientForces force;CoreStructuralStatus s=core_structural_transient_forces(o,&force,d);if(s!=CORE_STRUCTURAL_OK)goto done;
    const CoreStructuralDynamicView *w=core_structural_dynamic_view(o->system);
    if(o->frame){r->count=o->model->member_count;double zero[CORE_STRUCTURAL_TRANSIENT_FULL]={0};for(size_t i=0;i<r->count;i++){
        const char *id=o->model->members[i].id;double unused[6],base[6];(void)snprintf(r->id[i],96,"%s",id);
        s=core_structural_frame_operators_member(o->frame,id,force.u,force.count,r->frame_local_u[i],r->frame_end_force[i]);if(s!=CORE_STRUCTURAL_OK)goto done;
        s=core_structural_frame_operators_member(o->frame,id,zero,force.count,unused,base);if(s!=CORE_STRUCTURAL_OK)goto done;
        for(size_t j=0;j<6;j++){r->frame_end_force[i][j]+=(o->accepted.load_factor-1)*base[j];r->frame_local_u[i][j]+=(o->accepted.load_factor-1)*unused[j];}
    }}else{
        bool plate=o->model->profile==CORE_STRUCTURAL_PLATE_2D;unsigned c=plate?3:2;r->count=w->mesh->cell_count;double g=1/sqrt(3.0);
        for(size_t cell=0;cell<r->count;cell++){
            const CoreStructuralMeshCell *e=&w->mesh->cells[cell];(void)snprintf(r->id[cell],96,"%s",e->id);const CoreStructuralPanel *p=&o->model->panels[cs_find(o->model->panels,o->model->panel_count,sizeof(*o->model->panels),e->panel_id)];const CoreStructuralMaterial *m=&o->model->materials[cs_find(o->model->materials,o->model->material_count,sizeof(*o->model->materials),p->material)];double xy[8],u[12],law[9],shear[4];
            for(size_t i=0;i<4;i++){xy[2*i]=w->mesh->nodes[e->nodes[i]].x_m;xy[2*i+1]=w->mesh->nodes[e->nodes[i]].y_m;for(unsigned j=0;j<c;j++)u[c*i+j]=force.u[c*e->nodes[i]+j];}
            s=plate?cp_law(m,p->material_angle_rad,p->thickness_m,law,shear,d):cm_material(m,p->material_angle_rad,law,d);if(s!=CORE_STRUCTURAL_OK)goto done;
            for(unsigned q=0;q<4;q++){
                double shape[4],b[36],bs[24],jac,quality;s=plate?cp_operators(xy,q&1?g:-g,q&2?g:-g,shape,b,bs,&jac,d):cm_shape(xy,q&1?g:-g,q&2?g:-g,shape,b,&jac,&quality,d);if(s!=CORE_STRUCTURAL_OK)goto done;
                for(size_t i=0;i<3;i++)for(size_t j=0;j<4*c;j++)r->strain[cell][q][i]+=b[i*4*c+j]*u[j];
                for(size_t i=0;i<3;i++)for(size_t j=0;j<3;j++)r->stress[cell][q][i]+=law[i*3+j]*r->strain[cell][q][j];
                if(plate){for(size_t i=0;i<2;i++)for(size_t j=0;j<12;j++)r->shear_strain[cell][q][i]+=bs[i*12+j]*u[j];for(size_t i=0;i<2;i++)for(size_t j=0;j<2;j++)r->shear_resultant[cell][q][i]+=shear[i*2+j]*r->shear_strain[cell][q][j];}
                for(size_t i=0;i<3;i++)if(!isfinite(r->strain[cell][q][i])||!isfinite(r->stress[cell][q][i])){s=cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Transient raw field overflow");goto done;}
                for(size_t i=0;i<2;i++)if(!isfinite(r->shear_strain[cell][q][i])||!isfinite(r->shear_resultant[cell][q][i])){s=cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Transient shear field overflow");goto done;}
            }
        }
    }*out=*r;
done:core_free(r);return s;
}
