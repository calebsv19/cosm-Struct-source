#include "core_structural_contact.h"
#include "cJSON.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int vector(const cJSON *v,double *out,size_t n){
    if(!cJSON_IsArray(v)||(size_t)cJSON_GetArraySize(v)!=n)return 0;
    for(size_t i=0;i<n;i++){const cJSON *x=cJSON_GetArrayItem(v,(int)i);if(!cJSON_IsNumber(x)||!isfinite(x->valuedouble))return 0;out[i]=x->valuedouble;}return 1;
}
static cJSON *array(const double *v,size_t n){cJSON *a=cJSON_CreateArray();for(size_t i=0;i<n;i++){char text[40];snprintf(text,sizeof(text),"%.17g",v[i]);cJSON_AddItemToArray(a,cJSON_CreateRaw(text));}return a;}
static void scalar(cJSON *o,const char *name,double v){char text[40];snprintf(text,sizeof(text),"%.17g",v);cJSON_AddItemToObject(o,name,cJSON_CreateRaw(text));}
int main(int argc,char **argv){
    int status=2;FILE *f=NULL;char *bytes=NULL;cJSON *request=NULL,*out=NULL;
    CoreStructuralContactModel model={0};CoreStructuralContactState state={0};CoreStructuralDiagnostic diag={0};
    if(argc!=2||(f=fopen(argv[1],"rb"))==NULL)goto done;
    bytes=calloc(1048577,1);if(!bytes)goto done;size_t size=fread(bytes,1,1048576,f);if(ferror(f)||!feof(f))goto done;
    request=cJSON_ParseWithLength(bytes,size);if(!cJSON_IsObject(request))goto done;
    const char *keys[]={"count","compliance","normal_stiffness","shear_stiffness","gap_m","friction","free_relative_steps","maximum_iterations","tension_bypass_stiffness","tension_bypass_rest_shift_m","preload_factors"};
    for(const cJSON *p=request->child;p;p=p->next){int known=0;for(size_t i=0;i<11;i++)if(!strcmp(keys[i],p->string))known=1;if(!known)goto done;for(const cJSON *q=p->next;q;q=q->next)if(!strcmp(p->string,q->string))goto done;}
    cJSON *count=cJSON_GetObjectItemCaseSensitive(request,"count"),*iters=cJSON_GetObjectItemCaseSensitive(request,"maximum_iterations");
    if(!cJSON_IsNumber(count)||count->valuedouble<1||count->valuedouble>16||floor(count->valuedouble)!=count->valuedouble||!cJSON_IsNumber(iters)||iters->valuedouble<1||iters->valuedouble>128||floor(iters->valuedouble)!=iters->valuedouble)goto done;
    model.count=(size_t)count->valuedouble;size_t n=3*model.count;
    if(!vector(cJSON_GetObjectItemCaseSensitive(request,"compliance"),model.compliance,n*n)||
       !vector(cJSON_GetObjectItemCaseSensitive(request,"normal_stiffness"),model.normal_stiffness,model.count)||
       !vector(cJSON_GetObjectItemCaseSensitive(request,"shear_stiffness"),model.shear_stiffness,model.count)||
       !vector(cJSON_GetObjectItemCaseSensitive(request,"gap_m"),model.gap_m,model.count)||
       !vector(cJSON_GetObjectItemCaseSensitive(request,"friction"),model.friction,model.count))goto done;
    cJSON *steps=cJSON_GetObjectItemCaseSensitive(request,"free_relative_steps");int total=cJSON_GetArraySize(steps);if(!cJSON_IsArray(steps)||total<1||total>128)goto done;
    double shifts[16][4]={{0}},factors[128]={0};for(int i=0;i<total;i++)factors[i]=1;
    cJSON *ks=cJSON_GetObjectItemCaseSensitive(request,"tension_bypass_stiffness"),*ss=cJSON_GetObjectItemCaseSensitive(request,"tension_bypass_rest_shift_m"),*pf=cJSON_GetObjectItemCaseSensitive(request,"preload_factors");
    if(ks||ss||pf){
        if(!cJSON_IsArray(ks)||!cJSON_IsArray(ss)||cJSON_GetArraySize(ks)!=(int)model.count||cJSON_GetArraySize(ss)!=(int)model.count||!vector(pf,factors,(size_t)total))goto done;
        for(size_t g=0;g<model.count;g++){
            cJSON *row=cJSON_GetArrayItem(ks,(int)g);int cnt=cJSON_GetArraySize(row);if(!cJSON_IsArray(row)||cnt<0||cnt>4)goto done;
            model.tension_bypass_count[g]=(unsigned)cnt;
            if(!vector(row,model.tension_bypass_stiffness[g],(size_t)cnt)||!vector(cJSON_GetArrayItem(ss,(int)g),shifts[g],(size_t)cnt))goto done;
        }
        for(int i=0;i<total;i++)if(factors[i]<0||factors[i]>1)goto done;
    }
    out=cJSON_CreateObject();cJSON_AddStringToObject(out,"schema","structural_sim_contact_core_history_v1");cJSON *history=cJSON_AddArrayToObject(out,"steps");
    for(int i=0;i<total;i++){
        double free_q[48]={0};CoreStructuralContactResult result={0};if(!vector(cJSON_GetArrayItem(steps,i),free_q,n))goto done;
        for(size_t g=0;g<model.count;g++)for(unsigned j=0;j<model.tension_bypass_count[g];j++)model.tension_bypass_rest_shift_m[g][j]=shifts[g][j]*factors[i];
        if(core_structural_contact_step(&model,&state,free_q,(unsigned)iters->valuedouble,&result,&diag)!=CORE_STRUCTURAL_OK)goto done;
        state=result.state;cJSON *s=cJSON_CreateObject();cJSON_AddItemToObject(s,"relative_m",array(state.relative_m,n));cJSON_AddItemToObject(s,"traction_on_a_local",array(state.traction,n));
        cJSON_AddItemToObject(s,"pad_traction_on_a_local",array(result.pad_traction,n));
        cJSON *slip=cJSON_AddArrayToObject(s,"slip_m"),*mode=cJSON_AddArrayToObject(s,"mode");for(size_t g=0;g<model.count;g++){cJSON_AddItemToArray(slip,array(state.slip_m[g],2));cJSON_AddItemToArray(mode,cJSON_CreateNumber(result.mode[g]));}
        cJSON_AddNumberToObject(s,"iterations",result.iterations);scalar(s,"residual_n",result.residual_n);
        scalar(s,"normal_energy_j",result.normal_energy_j);scalar(s,"shear_energy_j",result.shear_energy_j);
        scalar(s,"dissipation_increment_j",result.dissipation_increment_j);scalar(s,"accumulated_dissipation_j",state.accumulated_dissipation_j);cJSON_AddItemToArray(history,s);
    }
    {char *text=cJSON_PrintUnformatted(out);if(!text)goto done;puts(text);free(text);}status=0;
done:
    if(status){cJSON *error=cJSON_CreateObject();cJSON_AddBoolToObject(error,"ok",0);cJSON_AddNumberToObject(error,"status",diag.status);cJSON_AddStringToObject(error,"message",diag.message[0]?diag.message:"Invalid bounded contact request");char *text=cJSON_PrintUnformatted(error);if(text){puts(text);free(text);}cJSON_Delete(error);}
    if(f)fclose(f);free(bytes);cJSON_Delete(request);cJSON_Delete(out);return status;
}
