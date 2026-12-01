#include "core_structural_transient_internal.h"
#include "core_structural_plate_internal.h"
#include "core_base.h"
#include <math.h>
#include <string.h>
static void cleanup(CmWork *w){if(!w)return;core_free(w->rb_basis);core_free(w->constraints);core_free(w->springs);core_free(w->result);core_free(w);}
static size_t coordinate(const CoreStructuralDynamicView *v,const char *id,unsigned c){for(size_t i=0;i<v->coordinates;i++)if(v->order[i].kind==0&&v->order[i].component==c&&!strcmp(v->order[i].id,id))return i;return SIZE_MAX;}
static double rigid(unsigned profile,unsigned axis,unsigned c,double x,double y){if(profile==CORE_STRUCTURAL_PLATE_2D)return c==0?(axis==0?1:axis==1?y:-x):(axis==c?1:0);return c==0?(axis==0?1:axis==2?-y:0):c==1?(axis==1?1:axis==2?x:0):(axis==2?1:0);}
CoreStructuralStatus st_motion_patterns(CoreStructuralTransient *o,CoreStructuralDiagnostic *d){
    if(!o->motion_count)return CORE_STRUCTURAL_OK;const CoreStructuralDynamicView *v=core_structural_dynamic_view(o->system);size_t f=v->coordinates,channels=o->motion_count,stride=f+channels;const CoreStructuralModel *m=o->model;
    size_t workspace=sizeof(CmWork)+sizeof(CoreStructuralMembraneResult)+f*stride*sizeof(double)+CM_CONSTRAINT_CAPACITY*sizeof(CmRow)+CM_SPRING_CAPACITY*sizeof(CmSpring)+CM_RB_CAPACITY*CM_RB_CAPACITY*sizeof(double);
    size_t n=v->free_coordinates,owner=sizeof(*o)+sizeof(*m)+(3*n*n+2*f*f+f)*sizeof(double);
    if(v->scratch_estimate_bytes+owner+workspace>128u*1024u*1024u)return cs_diagnostic(d,CORE_STRUCTURAL_CAPACITY,NULL,"Combined support affine allocation exceeds128MiB");
    CmWork *w=core_calloc(1,sizeof(*w));double *basis=core_calloc(f*stride,sizeof(double));if(!w||!basis){cleanup(w);core_free(basis);return cs_diagnostic(d,CORE_STRUCTURAL_ALLOCATION_FAILED,NULL,"Support affine workspace allocation failed");}
    w->model=m;w->result=core_calloc(1,sizeof(*w->result));CoreStructuralStatus s=CORE_STRUCTURAL_OK;char owners[CORE_STRUCTURAL_SUPPORT_CAPACITY+CORE_STRUCTURAL_CONNECTION_CAPACITY][48]={{0}};size_t owner_count=0;
    if(!w->result){s=CORE_STRUCTURAL_ALLOCATION_FAILED;goto done;}
    if(m->profile==CORE_STRUCTURAL_FRAME_2D){
        w->constraints=core_calloc(CM_CONSTRAINT_CAPACITY,sizeof(*w->constraints));if(!w->constraints){s=CORE_STRUCTURAL_ALLOCATION_FAILED;goto done;}
        for(size_t i=0;i<m->support_count;i++){
            const CoreStructuralSupport *p=&m->supports[i];strcpy(owners[owner_count],p->id);const CoreStructuralNode *node=&m->nodes[cs_find(m->nodes,m->node_count,sizeof(*m->nodes),p->node)];
            for(unsigned c=0;c<3;c++)if(p->dof_mask&(1u<<c)){CmRow *row=&w->constraints[w->constraint_count++];row->count=1;row->dofs[0]=coordinate(v,p->node,c);row->coefficients[0]=1;row->owner=(int)owner_count;for(unsigned a=0;a<3;a++)row->resultant[a]=rigid(m->profile,a,c,node->x_m,node->y_m);}owner_count++;
        }
        for(size_t i=0;i<m->connection_count;i++){const CoreStructuralConnection *p=&m->connections[i];if(p->kind==CORE_STRUCTURAL_RELEASED||p->kind==CORE_STRUCTURAL_ELASTIC)continue;for(unsigned c=0;c<3;c++)if(p->dof_mask&(1u<<c)){CmRow *row=&w->constraints[w->constraint_count++];row->owner=-1;row->count=2;row->dofs[0]=coordinate(v,p->node_a,c);row->dofs[1]=coordinate(v,p->node_b,c);row->coefficients[0]=1;row->coefficients[1]=-1;}}
        const CoreStructuralFrameOperatorView *frame=core_structural_frame_operators_view(o->frame);for(size_t i=0;i<f;i++)if(frame->order[i].free_index==-2){CmRow *row=&w->constraints[w->constraint_count++];row->owner=-1;row->count=1;row->dofs[0]=i;row->coefficients[0]=1;}
    }else{
        s=cm_mesh(m,&w->result->mesh,d);if(s==CORE_STRUCTURAL_OK)s=m->profile==CORE_STRUCTURAL_PLATE_2D?cp_constraints(w,d):cm_constraints(w,d);if(s!=CORE_STRUCTURAL_OK)goto done;
        owner_count=w->result->reaction_count;for(size_t i=0;i<owner_count;i++)strcpy(owners[i],w->result->reactions[i].id);
    }
    for(size_t c=0;c<channels;c++){bool found=!strcmp(o->motions[c].support_id,"*");for(size_t i=0;i<owner_count;i++)found|=!strcmp(owners[i],o->motions[c].support_id);if(!found){s=cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Unknown prescribed support ID");goto done;}}
    for(size_t c=0;c<channels;c++){bool restrained=false;for(size_t r=0;r<w->constraint_count;r++){const CmRow *q=&w->constraints[r];if(q->owner>=0&&(!strcmp(o->motions[c].support_id,"*")||!strcmp(o->motions[c].support_id,owners[q->owner]))&&q->resultant[o->motions[c].component]!=0)restrained=true;}if(!restrained){s=cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Selected support motion has no restrained component");goto done;}}
    bool occupied[CORE_STRUCTURAL_TRANSIENT_FULL]={0};
    for(size_t r=0;r<w->constraint_count+v->free_coordinates;r++){
        double row[520]={0};if(r<w->constraint_count){const CmRow *q=&w->constraints[r];for(size_t i=0;i<q->count;i++)row[q->dofs[i]]+=q->coefficients[i];
            if(q->owner>=0)for(size_t c=0;c<channels;c++)if(!strcmp(o->motions[c].support_id,"*")||!strcmp(o->motions[c].support_id,owners[q->owner]))row[f+c]=q->resultant[o->motions[c].component];
        }else row[v->free_full_indices[r-w->constraint_count]]=1;
        bool inserted=false;for(size_t i=0;i<f;i++){
            if(fabs(row[i])<1e-12){row[i]=0;continue;}
            if(occupied[i]){double x=row[i];for(size_t j=i;j<stride;j++)row[j]-=x*basis[i*stride+j];}
            else{double scale=row[i];for(size_t j=i;j<stride;j++)basis[i*stride+j]=row[j]/scale;occupied[i]=true;inserted=true;break;}
        }
        if(!inserted)for(size_t c=0;c<channels;c++)if(fabs(row[f+c])>1e-10){s=cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Support excitation conflicts with a redundant/exact constraint; use compatible common base");goto done;}
    }
    for(size_t i=f;i-->0;){if(!occupied[i]){s=cs_diagnostic(d,CORE_STRUCTURAL_UNSUPPORTED,NULL,"Support affine lift is not uniquely constrained");goto done;}for(size_t c=0;c<channels;c++){double value=basis[i*stride+f+c];for(size_t j=i+1;j<f;j++)value-=basis[i*stride+j]*o->lift[c][j];o->lift[c][i]=value;}}
    for(size_t c=0;c<channels;c++)if(!strcmp(o->motions[c].support_id,"*"))for(size_t i=0;i<f;i++){
        const CoreStructuralDynamicDof *q=&v->order[i];double x=0,y=0;
        if(m->profile==CORE_STRUCTURAL_FRAME_2D&&q->kind==0){int node=cs_find(m->nodes,m->node_count,sizeof(*m->nodes),q->id);x=m->nodes[node].x_m;y=m->nodes[node].y_m;}
        else if(q->kind==3){unsigned n=m->profile==CORE_STRUCTURAL_PLATE_2D?3:2;const CoreStructuralMeshNode *node=&v->mesh->nodes[i/n];x=node->x_m;y=node->y_m;}
        else if(q->kind==4){for(size_t k=0;k<m->region_count;k++)if(w->regions[k].rigid&&i>=w->regions[k].reference&&i<w->regions[k].reference+3){x=w->regions[k].x;y=w->regions[k].y;}}
        o->lift[c][i]=rigid(m->profile,o->motions[c].component,q->component,x,y);
    }
    for(size_t r=0;r<w->constraint_count;r++){const CmRow *q=&w->constraints[r];for(size_t c=0;c<channels;c++){
        double value=0,expected=0;for(size_t j=0;j<q->count;j++)value+=q->coefficients[j]*o->lift[c][q->dofs[j]];
        if(q->owner>=0&&(!strcmp(o->motions[c].support_id,"*")||!strcmp(o->motions[c].support_id,owners[q->owner])))expected=q->resultant[o->motions[c].component];
        if(!isfinite(value)||fabs(value-expected)>1e-10*(1+fabs(expected))){s=cs_diagnostic(d,CORE_STRUCTURAL_INVALID_ARGUMENT,NULL,"Support lift violates an exact/ inactive constraint");goto done;}
    }}
done:cleanup(w);core_free(basis);if(s==CORE_STRUCTURAL_ALLOCATION_FAILED)return cs_diagnostic(d,s,NULL,"Support affine allocation failed");return s;
}
