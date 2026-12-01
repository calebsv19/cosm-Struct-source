#include "core_structural_spatial_frame_internal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static double polynomial(const double *c,unsigned degree,double x){double v=c[degree];while(degree)v=v*x+c[--degree];return v;}
/* Isolate roots recursively between derivative roots; bounded cubic work only. */
static unsigned roots(const double *c,unsigned degree,double *out){
    while(degree&&c[degree]==0)degree--;if(!degree)return 0;
    if(degree==1){double x=-c[0]/c[1];if(x>0&&x<1){out[0]=x;return 1;}return 0;}
    double derivative[4]={0},cuts[5]={0};for(unsigned i=1;i<=degree;i++)derivative[i-1]=i*c[i];unsigned count=roots(derivative,degree-1,cuts+1);cuts[count+1]=1;unsigned n=0;
    for(unsigned i=0;i<count;i++)if(fabs(polynomial(c,degree,cuts[i+1]))<=1e-14*(fabs(c[0])+fabs(c[1])+fabs(c[degree])))out[n++]=cuts[i+1];
    for(unsigned i=0;i<=count;i++){double lo=cuts[i],hi=cuts[i+1],fl=polynomial(c,degree,lo),fh=polynomial(c,degree,hi);if((fl<0&&fh>0)||(fl>0&&fh<0)){for(unsigned k=0;k<80;k++){double mid=(lo+hi)/2,fm=polynomial(c,degree,mid);if((fl<=0&&fm>=0)||(fl>=0&&fm<=0))hi=mid;else {lo=mid;fl=fm;}}if(n<degree)out[n++]=(lo+hi)/2;}}
    /* recursive users require ordered cuts */
    for(unsigned i=1;i<n;i++){double x=out[i];unsigned j=i;while(j&&out[j-1]>x){out[j]=out[j-1];j--;}out[j]=x;}
    return n;
}
static void range(const double *c,unsigned degree,double *low,double *high){
    double der[4]={0},points[5]={0,1};for(unsigned i=1;i<=degree;i++)der[i-1]=i*c[i];unsigned n=roots(der,degree-1,points+2)+2;
    *low=*high=polynomial(c,degree,points[0]);for(unsigned i=1;i<n;i++){double v=polynomial(c,degree,points[i]);*low=fmin(*low,v);*high=fmax(*high,v);}
}
CoreStructuralStatus sf_recover(const CoreStructuralSpatialAnalysis *a,SfWork *w,CoreStructuralSpatialStaticResult *r,CoreStructuralDiagnostic *d){
    const CoreStructuralSpatialModel *m=&a->model;const CoreStructuralSpatialLayout *v=&a->layout;r->node_count=v->node_count;r->member_count=v->member_count;r->connection_count=m->connection_count;
    for(size_t i=0;i<w->n;i++){SfSum sum={0};for(size_t j=0;j<w->n;j++)sf_product(&sum,w->k[i*w->n+j],w->u[j]);double ku=sf_total(sum);r->strain_energy_j+=.5*w->u[i]*ku;if(i<6*v->node_count){CoreStructuralSpatialNodeResult *n=&r->nodes[i/6];n->displacement[i%6]=w->u[i];n->applied[i%6]=w->f[i]-w->thermal_f[i];n->thermal_equivalent[i%6]=w->thermal_f[i];n->reaction[i%6]=ku-w->f[i];}}
    /* Released-end equivalent moments act at the physical member node even
     * though their work-conjugate rotations are independent internal coordinates.
     * Include them in physical applied-wrench/balance reporting, not reactions. */
    for(size_t i=0;i<v->member_count;i++){
        const SfElement *e=&w->elements[i];const CoreStructuralSpatialMember *member=&m->members[e->member];
        for(unsigned end=0;end<2;end++)for(unsigned c=3;c<6;c++)if((end?member->release_b:member->release_a)&(1u<<(c-3))){
            size_t node=(size_t)cs_find(v->nodes,v->node_count,sizeof(v->nodes[0]),end?member->node_b:member->node_a);
            for(unsigned h=0;h<3;h++)r->nodes[node].applied[3+h]+=v->members[i].basis.axes[c-3][h]*e->element.equivalent_load[6*end+c];
        }
    }
    for(size_t i=0;i<v->node_count;i++){
        CoreStructuralSpatialNodeResult *n=&r->nodes[i];snprintf(n->id,48,"%s",v->nodes[i].id);
        for(unsigned c=0;c<3;c++){double force=n->applied[c]+n->reaction[c];r->force_balance_n[c]+=force;r->moment_balance_nm[c]+=n->applied[3+c]+n->reaction[3+c]+v->nodes[i].xyz_m[(c+1)%3]*(n->applied[(c+2)%3]+n->reaction[(c+2)%3])-v->nodes[i].xyz_m[(c+2)%3]*(n->applied[(c+1)%3]+n->reaction[(c+1)%3]);}
    }
    for(size_t i=0;i<v->member_count;i++){
        const SfElement *e=&w->elements[i];const CoreStructuralSpatialMember *member=&m->members[e->member];const CoreStructuralSpatialMaterial *mat=&m->materials[cs_find(m->materials,m->material_count,sizeof(m->materials[0]),member->material)];const CoreStructuralSpatialSection *sec=&m->sections[cs_find(m->sections,m->section_count,sizeof(m->sections[0]),member->section)];CoreStructuralSpatialMemberResult *p=&r->members[i];snprintf(p->id,48,"%s",member->id);p->length_m=e->element.length_m;double L=p->length_m;memcpy(p->uniform_load,e->element.uniform_load,sizeof(p->uniform_load));
        for(unsigned c=0;c<12;c++)for(unsigned j=0;j<e->map[c].count;j++)p->local_displacement[c]+=e->map[c].value[j]*w->u[e->map[c].index[j]];
        for(unsigned c=0;c<12;c++){p->end_forces[c]=-e->element.equivalent_load[c];for(unsigned j=0;j<12;j++)p->end_forces[c]+=e->element.stiffness[c][j]*p->local_displacement[j];}
        const double *q=p->uniform_load,*u=p->local_displacement,*f=p->end_forces;double (*coef)[5]=p->displacement_coefficients;
        double bubble=q[0]*L*L/(2*mat->youngs_modulus_pa*sec->area_m2);coef[0][0]=u[0];coef[0][1]=u[6]-u[0]+bubble;coef[0][2]=-bubble;
        for(unsigned axis=1;axis<3;axis++){
            double sa=axis==1?u[5]:-u[4],sb=axis==1?u[11]:-u[10],va=u[axis],vb=u[axis+6];double b=q[axis]*L*L*L*L/(24*mat->youngs_modulus_pa*(axis==1?sec->iz_m4:sec->iy_m4));
            coef[axis][0]=va;coef[axis][1]=L*sa;coef[axis][2]=-3*va-2*L*sa+3*vb-L*sb+b;coef[axis][3]=2*va+L*sa-2*vb+L*sb-2*b;coef[axis][4]=b;
            double magnitude=0;for(unsigned h=0;h<5;h++)magnitude+=fabs(coef[axis][h]);if(!isfinite(4*magnitude))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,p->id,"Spatial displacement polynomial overflow");
            double relative[5];memcpy(relative,coef[axis],sizeof(relative));relative[0]-=va;relative[1]-=vb-va;double low,high;range(relative,4,&low,&high);p->chord_deflection_components_m[axis-1]=fmax(fabs(low),fabs(high));
        }
        p->chord_deflection_bound_m=hypot(p->chord_deflection_components_m[0],p->chord_deflection_components_m[1]);
        p->normal_stress_assessed=sec->extreme_y_m>0&&sec->extreme_z_m>0;
        if(p->normal_stress_assessed)for(unsigned corner=0;corner<4;corner++){
            double y=(corner&1?1:-1)*sec->extreme_y_m,z=(corner&2?1:-1)*sec->extreme_z_m;
            double sigma[3]={-f[0]/sec->area_m2-f[4]*z/sec->iy_m4+f[5]*y/sec->iz_m4,-q[0]*L/sec->area_m2-f[2]*L*z/sec->iy_m4-f[1]*L*y/sec->iz_m4,-.5*q[2]*L*L*z/sec->iy_m4-.5*q[1]*L*L*y/sec->iz_m4};if(!sp_finite3(sigma)||!isfinite(4*(fabs(sigma[0])+fabs(sigma[1])+fabs(sigma[2]))))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,p->id,"Spatial stress polynomial overflow");double lo,hi;range(sigma,2,&lo,&hi);p->maximum_tension_pa=fmax(p->maximum_tension_pa,hi);p->maximum_compression_pa=fmax(p->maximum_compression_pa,-lo);
        }
        p->shear_stress_assessed=sec->shear_area_y_m2>0&&sec->shear_area_z_m2>0&&sec->torsion_modulus_m3>0;
        if(p->shear_stress_assessed){double vy=fmax(fabs(f[1]),fabs(f[1]+q[1]*L)),vz=fmax(fabs(f[2]),fabs(f[2]+q[2]*L));p->shear_stress_bound_pa=hypot(vy/sec->shear_area_y_m2,vz/sec->shear_area_z_m2)+fabs(f[3])/sec->torsion_modulus_m3;}
        p->stress_limits_assessed=p->normal_stress_assessed&&p->shear_stress_assessed&&mat->allowable_tension_pa>0;
        if(p->stress_limits_assessed)p->stress_utilization=fmax(fmax(p->maximum_tension_pa/mat->allowable_tension_pa,p->maximum_compression_pa/mat->allowable_compression_pa),p->shear_stress_bound_pa/mat->allowable_shear_pa);
        p->deflection_limit_assessed=member->deflection_limit_m>0;if(p->deflection_limit_assessed)p->deflection_utilization=p->chord_deflection_bound_m/member->deflection_limit_m;
        for(unsigned c=0;c<12;c++)if(!isfinite(p->end_forces[c])||!isfinite(p->local_displacement[c]))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,p->id,"Spatial end recovery overflow");
        for(unsigned c=0;c<3;c++){double magnitude=0;for(unsigned h=0;h<5;h++)magnitude+=fabs(coef[c][h]);if(!isfinite(magnitude))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,p->id,"Spatial field recovery overflow");}
        double scalars[]={p->chord_deflection_bound_m,p->maximum_tension_pa,p->maximum_compression_pa,p->shear_stress_bound_pa,p->stress_utilization,p->deflection_utilization};for(unsigned c=0;c<6;c++)if(!isfinite(scalars[c]))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,p->id,"Spatial limit recovery overflow");
    }
    for(size_t i=0;i<m->connection_count;i++){
        const CoreStructuralSpatialConnection *j=&m->connections[i];CoreStructuralSpatialConnectionResult *p=&r->connections[i];snprintf(p->id,48,"%s",j->id);p->force_assessed=j->kind==1;
        for(unsigned c=0;c<6;c++)if(j->dof_mask&(1u<<c)){
            for(unsigned end=0;end<2;end++)for(unsigned h=0;h<6;h++)p->relative_displacement[c]+=w->joint_rows[i][c][6*end+h]*w->u[6*w->joint_nodes[i][end]+h];
            if(j->kind){p->force_on_a_local[c]=j->stiffness[c]*p->relative_displacement[c];if(j->force_limits[c]>0){p->limits_assessed=true;p->utilization=fmax(p->utilization,fabs(p->force_on_a_local[c])/j->force_limits[c]);}}
            if(!isfinite(p->relative_displacement[c])||!isfinite(p->force_on_a_local[c])||!isfinite(p->utilization))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,p->id,"Spatial joint recovery overflow");
        }
    }
    if(!isfinite(r->strain_energy_j)||!sp_finite3(r->force_balance_n)||!sp_finite3(r->moment_balance_nm))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Spatial energy/balance overflow");
    return CORE_STRUCTURAL_OK;
}
