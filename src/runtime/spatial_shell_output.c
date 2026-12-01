#include "command_internal.h"
#include "core_structural_spatial_frame.h"
#include <stdio.h>
static cJSON *vec(const double *v,size_t n){cJSON *a=cJSON_CreateArray();for(size_t i=0;i<n;i++){char value[40];snprintf(value,sizeof(value),"%.17g",v[i]);cJSON_AddItemToArray(a,cJSON_CreateRaw(value));}return a;}
void ss_spatial_shell_output(cJSON *r,const CoreStructuralSpatialStaticResult *v){
    cJSON_AddStringToObject(r,"shell_field_scope","raw 2x2 Gauss points in panel axes; combined top/bottom membrane+bending stress, material axes and average transverse shear; sampled limits, no extrapolated peak");cJSON_AddStringToObject(r,"shell_deflection_scope","sampled absolute panel-normal displacement; reference/support motion is not subtracted");cJSON_AddStringToObject(r,"shell_drilling_scope","theta_z minus in-plane spin, artificial stiffness; global energy<=1%, cell energy<=10%; no grounded spring or inertia");
    cJSON_AddNumberToObject(r,"drilling_energy_j",v->drilling_energy_j);cJSON_AddNumberToObject(r,"drilling_energy_fraction",v->drilling_energy_fraction);
    cJSON *panels=cJSON_AddArrayToObject(r,"panels");for(size_t i=0;i<v->panel_count;i++){
        const CoreStructuralSpatialPanelResult *p=&v->panels[i];cJSON *out=cJSON_CreateObject();cJSON_AddStringToObject(out,"id",p->id);cJSON_AddItemToObject(out,"origin_m",vec(p->basis.origin_m,3));cJSON *axes=cJSON_AddArrayToObject(out,"axes_local_to_world");for(unsigned c=0;c<3;c++)cJSON_AddItemToArray(axes,vec(p->basis.axes[c],3));
#define NUMBER(name) cJSON_AddNumberToObject(out,#name,p->name)
#define FLAG(name) cJSON_AddBoolToObject(out,#name,p->name)
        NUMBER(width_m);NUMBER(height_m);NUMBER(thickness_m);NUMBER(area_m2);NUMBER(mass_kg);NUMBER(strain_energy_j);NUMBER(drilling_energy_j);NUMBER(drilling_energy_fraction);NUMBER(maximum_sampled_normal_displacement_m);NUMBER(maximum_sampled_utilization);NUMBER(deflection_utilization);FLAG(stress_limits_assessed);FLAG(deflection_limit_assessed);
#undef NUMBER
#undef FLAG
        cJSON_AddItemToObject(out,"local_displacement",vec(p->local_displacement,24));cJSON_AddItemToObject(out,"end_forces",vec(p->end_forces,24));cJSON *points=cJSON_AddArrayToObject(out,"points");
        for(unsigned c=0;c<4;c++){
            const CoreStructuralSpatialShellPoint *z=&p->points[c];cJSON *point=cJSON_CreateObject();
#define VECTOR(name,count) cJSON_AddItemToObject(point,#name,vec(z->name,count))
            VECTOR(natural,2);VECTOR(xyz_m,3);VECTOR(local_xy_m,2);VECTOR(displacement_m,3);VECTOR(membrane_strain,3);VECTOR(curvature_per_m,3);VECTOR(shear_strain,2);VECTOR(membrane_n_per_m,3);VECTOR(moment_nm_per_m,3);VECTOR(shear_n_per_m,2);VECTOR(top_stress_pa,3);VECTOR(bottom_stress_pa,3);VECTOR(material_top_stress_pa,3);VECTOR(material_bottom_stress_pa,3);VECTOR(material_average_shear_pa,2);
#undef VECTOR
            cJSON_AddNumberToObject(point,"drilling_strain",z->drilling_strain);cJSON_AddNumberToObject(point,"utilization",z->utilization);cJSON_AddItemToArray(points,point);
        }
        cJSON_AddItemToArray(panels,out);
    }
}
