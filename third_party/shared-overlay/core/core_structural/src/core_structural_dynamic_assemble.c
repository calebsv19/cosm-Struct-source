#include "core_structural_dynamic_internal.h"
#include <math.h>
#include <string.h>
CoreStructuralStatus cd_assemble(const CoreStructuralModel *m,const CoreStructuralFrameInertia *mass,
    const CsFrameCompiled *c,CoreStructuralFrameOperators *o,CoreStructuralDiagnostic *d) {
    size_t n=o->view.coordinates,r=o->view.free_coordinates;
    double *k=(double *)o->view.stiffness,*mt=(double *)o->view.mass,*f=(double *)o->view.force;
    for(size_t i=0;i<m->member_count;i++){
        CdMember *e=&o->members[i];const CoreStructuralMember *v=&m->members[c->member_order[i]];
        double stiffness[36],inertia[36],total=0;cd_transform(&e->element,e->element.local_stiffness,stiffness);
        bool axial=false;for(size_t j=0;j<mass->axial_member_count;j++)if(!strcmp(v->id,mass->axial_members[j]))axial=true;
        CoreStructuralStatus status=cd_mass(m,v,&e->element,axial,inertia,&total,d);if(status!=CORE_STRUCTURAL_OK)return status;
        o->view.member_mass_kg+=total;
        double co=e->element.cosine,si=e->element.sine,l=e->element.length;
        double gx=total/l*m->gravity_m_s2[0],gy=total/l*m->gravity_m_s2[1];
        double qx=co*gx+si*gy,qy=-si*gx+co*gy;
        for(size_t j=0;j<m->load_count;j++){
            const CoreStructuralLoad *load=&m->loads[c->load_order[j]];
            if(strcmp(load->target,v->id)||(load->kind!=CORE_STRUCTURAL_UNIFORM_LOCAL&&load->kind!=CORE_STRUCTURAL_UNIFORM_GLOBAL))continue;
            qx+=load->kind==CORE_STRUCTURAL_UNIFORM_LOCAL?load->components[0]:co*load->components[0]+si*load->components[1];
            qy+=load->kind==CORE_STRUCTURAL_UNIFORM_LOCAL?load->components[1]:-si*load->components[0]+co*load->components[1];
        }
        double local[6]={qx*l/2,qy*l/2,qy*l*l/12,qx*l/2,qy*l/2,-qy*l*l/12};
        /* Gravity uses the same interpolation as rigid translational inertia. */
        if(axial){double couple=(-si*gx+co*gy)*l*l/12;local[2]-=couple;local[5]+=couple;}
        memcpy(e->local_load,local,sizeof(local));
        double global[6]={co*local[0]-si*local[1],si*local[0]+co*local[1],local[2],co*local[3]-si*local[4],si*local[3]+co*local[4],local[5]};
        for(size_t a=0;a<6;a++){
            f[e->dofs[a]]+=global[a];
            for(size_t b=0;b<6;b++){k[e->dofs[a]*n+e->dofs[b]]+=stiffness[a*6+b];mt[e->dofs[a]*n+e->dofs[b]]+=inertia[a*6+b];}
        }
    }
    for(size_t i=0;i<m->connection_count;i++){
        const CoreStructuralConnection *v=&m->connections[c->connection_order[i]];if(v->kind!=CORE_STRUCTURAL_ELASTIC)continue;
        size_t a=c->node_inverse[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node_a)]*3;
        size_t b=c->node_inverse[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node_b)]*3;
        for(size_t j=0;j<3;j++)if(v->dof_mask&(1u<<j)){k[(a+j)*n+a+j]+=v->stiffness[j];k[(b+j)*n+b+j]+=v->stiffness[j];k[(a+j)*n+b+j]-=v->stiffness[j];k[(b+j)*n+a+j]-=v->stiffness[j];}
    }
    for(size_t i=0;i<m->load_count;i++){
        const CoreStructuralLoad *v=&m->loads[c->load_order[i]];if(v->kind!=CORE_STRUCTURAL_NODAL)continue;
        size_t node=c->node_inverse[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->target)]*3;
        for(size_t j=0;j<3;j++){
            if(o->order[node+j].free_index==-2&&v->components[j]!=0)return cs_diagnostic(d,CORE_STRUCTURAL_UNDERCONSTRAINED,v->id,"Nodal moment on inactive released rotation");
            f[node+j]+=v->components[j];
        }
    }
    size_t mass_order[128];cs_order(mass->masses,mass->count,sizeof(mass->masses[0]),mass_order);
    for(size_t i=0;i<mass->count;i++){
        const CoreStructuralAttachedMass *v=&mass->masses[mass_order[i]];
        size_t node=c->node_inverse[cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node)]*3;
        mt[node*n+node]+=v->mass_kg;mt[(node+1)*n+node+1]+=v->mass_kg;mt[(node+2)*n+node+2]+=v->inertia_kg_m2;
        f[node]+=v->mass_kg*m->gravity_m_s2[0];f[node+1]+=v->mass_kg*m->gravity_m_s2[1];o->view.attached_mass_kg+=v->mass_kg;
    }
    double *kr=(double *)o->view.reduced_stiffness,*mr=(double *)o->view.reduced_mass,*fr=(double *)o->view.reduced_force;
    for(size_t i=0;i<n;i++){
        if(!isfinite(f[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Dynamic force overflow");
        int a=o->order[i].free_index;if(a>=0)fr[a]+=f[i];
        for(size_t j=0;j<n;j++){
            if(!isfinite(k[i*n+j])||!isfinite(mt[i*n+j]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Dynamic operator overflow");
            int b=o->order[j].free_index;if(a>=0&&b>=0){kr[(size_t)a*r+(size_t)b]+=k[i*n+j];mr[(size_t)a*r+(size_t)b]+=mt[i*n+j];}
        }
    }
    if(!isfinite(o->view.member_mass_kg)||!isfinite(o->view.attached_mass_kg))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Total mass overflow");
    for(size_t i=0;i<r*r;i++)if(!isfinite(kr[i])||!isfinite(mr[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Constraint pullback overflow");
    for(size_t i=0;i<r;i++)if(!isfinite(fr[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,NULL,"Reduced force overflow");
    return CORE_STRUCTURAL_OK;
}
