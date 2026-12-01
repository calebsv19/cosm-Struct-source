#include "core_structural_dynamic_internal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static bool identifier(const char *s) {
    const char *end=memchr(s,0,48);if(!end||end==s)return false;
    for(const char *p=s;p<end;p++)if(!((*p>='a'&&*p<='z')||(*p>='A'&&*p<='Z')||(*p>='0'&&*p<='9')||strchr("_-",*p)))return false;
    return true;
}
CoreStructuralStatus cd_compile(const CoreStructuralModel *m,const CoreStructuralFrameInertia *mass,
    CsFrameCompiled *c,CoreStructuralFrameOperators *o,CoreStructuralDiagnostic *d) {
    CoreStructuralStatus status=cs_frame_compile(m,c,d);if(status!=CORE_STRUCTURAL_OK)return status;
    if(mass->count>128)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Attached mass capacity exceeded");
    if(mass->axial_member_count>CORE_STRUCTURAL_MEMBER_CAPACITY)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Axial inertia selection capacity exceeded");
    for(size_t i=0;i<mass->axial_member_count;i++){
        const char *id=mass->axial_members[i];
        if(!identifier(id)||cs_find(m->members,m->member_count,sizeof(m->members[0]),id)<0)
            return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Invalid/unknown axial inertia member ID");
        for(size_t j=0;j<i;j++)if(!strcmp(id,mass->axial_members[j]))
            return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,id,"Duplicate axial inertia member ID");
    }
    for(size_t i=0;i<mass->count;i++){
        const CoreStructuralAttachedMass *v=&mass->masses[i];
        if(!identifier(v->id)||!identifier(v->node)||!isfinite(v->mass_kg)||!isfinite(v->inertia_kg_m2)||v->mass_kg<0||v->inertia_kg_m2<0||(v->mass_kg==0&&v->inertia_kg_m2==0))
            return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,NULL,"Invalid attached mass ID/value");
        for(size_t j=0;j<i;j++)if(!strcmp(v->id,mass->masses[j].id))return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,v->id,"Duplicate attached mass ID");
        int node=cs_find(m->nodes,m->node_count,sizeof(m->nodes[0]),v->node);
        if(node<0)return cs_diagnostic(d,CORE_STRUCTURAL_INVALID_MODEL,v->id,"Unknown attached mass node");
        if(v->inertia_kg_m2>0)c->active[c->parent[c->node_inverse[node]*3+2]]=true;
    }
    c->free_count=0;
    size_t n=m->node_count*3;
    for(size_t i=0;i<n;i++)if(c->parent[i]==i)c->free_index[i]=c->support_owner[i]>=0?-1:c->active[i]?(int)c->free_count++:-2;
    for(size_t i=0;i<n;i++){
        size_t node=c->node_order[i/3];CoreStructuralDynamicCoordinate *q=&o->order[i];
        (void)snprintf(q->id,48,"%s",m->nodes[node].id);q->component=(unsigned)(i%3);q->free_index=c->free_index[c->parent[i]];
    }
    o->member_count=m->member_count;
    for(size_t i=0;i<m->member_count;i++){
        const CoreStructuralMember *v=&m->members[c->member_order[i]];CdMember *e=&o->members[i];e->element=c->elements[i];
        (void)snprintf(e->id,48,"%s",v->id);
        size_t a=c->node_inverse[e->element.node_a]*3,b=c->node_inverse[e->element.node_b]*3;
        for(size_t j=0;j<3;j++){e->dofs[j]=a+j;e->dofs[j+3]=b+j;}
        for(size_t end=0;end<2;end++)if(end?v->release_b:v->release_a){
            if(n>=CORE_STRUCTURAL_FRAME_DYNAMIC_COORDINATES)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,v->id,"Extended frame coordinate capacity exceeded");
            e->dofs[end*3+2]=n;CoreStructuralDynamicCoordinate *q=&o->order[n++];
            (void)snprintf(q->id,48,"%s",v->id);q->component=2;q->member_end=(unsigned)end+1;q->free_index=(int)c->free_count++;
            o->view.released_coordinates++;
        }
    }
    o->view.coordinates=n;o->view.free_coordinates=c->free_count;o->view.order=o->order;
    return CORE_STRUCTURAL_OK;
}
