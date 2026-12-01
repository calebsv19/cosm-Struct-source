#include "core_structural_dynamic_internal.h"
#include <math.h>
#include <string.h>
void cd_transform(const CsFrameElement *e,const double local[36],double global[36]) {
    double c=e->cosine,s=e->sine;
    double t[6][6]={{c,s,0,0,0,0},{-s,c,0,0,0,0},{0,0,1,0,0,0},
        {0,0,0,c,s,0},{0,0,0,-s,c,0},{0,0,0,0,0,1}};
    for(size_t i=0;i<6;i++)for(size_t j=0;j<6;j++){
        double v=0;for(size_t a=0;a<6;a++)for(size_t b=0;b<6;b++)v+=t[a][i]*local[a*6+b]*t[b][j];
        global[i*6+j]=v;
    }
}
void cd_consistent_mass(const CsFrameElement *e,double mass,double out[36]) {
    double l=e->length;
    double local[36]={0};local[0]=local[21]=mass/3;local[3]=local[18]=mass/6;
    size_t ix[4]={1,2,4,5};double b[4][4]={{156,22*l,54,-13*l},{22*l,4*l*l,13*l,-3*l*l},
        {54,13*l,156,-22*l},{-13*l,-3*l*l,-22*l,4*l*l}};
    for(size_t i=0;i<4;i++)for(size_t j=0;j<4;j++)local[ix[i]*6+ix[j]]=mass*b[i][j]/420;
    cd_transform(e,local,out);
}
CoreStructuralStatus cd_mass(const CoreStructuralModel *m,const CoreStructuralMember *v,
    const CsFrameElement *e,bool axial,double out[36],double *total,CoreStructuralDiagnostic *d) {
    const CoreStructuralMaterial *mat=&m->materials[cs_find(m->materials,m->material_count,sizeof(m->materials[0]),v->material)];
    const CoreStructuralSection *sec=&m->sections[cs_find(m->sections,m->section_count,sizeof(m->sections[0]),v->section)];
    double mass=mat->density_kg_m3*sec->width_m*sec->height_m*e->length;
    if(axial)cd_axial_mass(mass,out);else cd_consistent_mass(e,mass,out);
    if(!isfinite(mass))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,v->id,"Frame inertia overflow");
    for(size_t i=0;i<36;i++)if(!isfinite(out[i]))return cs_diagnostic(d,CORE_STRUCTURAL_NUMERICAL_FAILURE,v->id,"Frame inertia coefficient overflow");
    *total=mass;return CORE_STRUCTURAL_OK;
}
