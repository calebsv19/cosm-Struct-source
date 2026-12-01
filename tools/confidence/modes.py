"""Mass-weighted mode assignment and close-mode subspace diagnostics."""
import numpy as np
from .geometry import expansion,interpolate,representatives

def assignment(scores):
    """Maximum-sum one-to-one assignment. Sign/rank independent, <=16 modes."""
    scores=np.asarray(scores);n=len(scores)
    if scores.shape!=(n,n) or n>16:raise ValueError('Square bank of at most16 modes required')
    dp=np.full(1<<n,-np.inf);dp[0]=0;parent=np.full(1<<n,-1,dtype=int)
    for mask in range(1<<n):
        i=mask.bit_count()
        if i==n:continue
        for j in range(n):
            if mask&(1<<j):continue
            nxt=mask|(1<<j);value=dp[mask]+scores[i,j]
            if value>dp[nxt]:dp[nxt]=value;parent[nxt]=j
    out=[0]*n;mask=(1<<n)-1
    for i in range(n-1,-1,-1):out[i]=int(parent[mask]);mask^=1<<out[i]
    return out

def mac(a,b,mass):
    cross=a.T@mass@b;aa=np.diag(a.T@mass@a);bb=np.diag(b.T@mass@b)
    if np.any(aa<=0) or np.any(bb<=0):raise ValueError('Zero modal mass in comparison basis')
    return np.clip(cross*cross/(aa[:,None]*bb[None,:]),0,1)

def subspace_mac(a,b,mass):
    try:
        qa=a@np.linalg.inv(np.linalg.cholesky(a.T@mass@a).T);qb=b@np.linalg.inv(np.linalg.cholesky(b.T@mass@b).T)
    except np.linalg.LinAlgError:return 0.
    return float(np.min(np.linalg.svd(qa.T@mass@qb,compute_uv=False))**2)

def bank_quality(result):
    n=result['free_coordinates'];K=np.array(result['stiffness']).reshape(n,n);M=np.array(result['mass']).reshape(n,n);vectors=np.array([m['vector'] for m in result['modes']]).T
    backward=[];action=[]
    for i,mode in enumerate(result['modes']):
        x=vectors[:,i];eigen=mode.get('eigenvalue',(2*np.pi*mode['frequency_hz'])**2);r=K@x-eigen*M@x
        backward.append(float(np.linalg.norm(r)/((np.linalg.norm(K)+eigen*np.linalg.norm(M))*np.linalg.norm(x))))
        action.append(float(np.linalg.norm(r)/max(np.linalg.norm(K@x),1.)))
    orthogonality=float(np.max(abs(vectors.T@M@vectors-np.eye(len(result['modes'])))))
    return dict(status='within_native_contract' if max(backward)<=1e-10 and orthogonality<=1e-8 else 'needs_attention',operator_scaled_residuals=backward,modal_action_scaled_residuals=action,maximum_mass_orthogonality_error=orthogonality,scope='Existing native gate: residual / ((Frobenius K + lambda*Frobenius M)*norm(vector)) <=1e-10; mass orthogonality <=1e-8. Action-scaled residuals are separately reported, not hidden by changing their threshold.')

def compare(scene,coarse,target_scene,fine,limits):
    T=expansion(coarse);a=T@np.array([m['vector'] for m in coarse['modes']]).T
    a=interpolate(scene,coarse,a.T,target_scene,fine).T[representatives(fine)]
    b=np.array([m['vector'] for m in fine['modes']]).T;M=np.array(fine['mass']).reshape(len(b),-1);scores=mac(b,a,M);matched=assignment(scores)
    cf=np.array([m['frequency_hz'] for m in coarse['modes']]);ff=np.array([m['frequency_hz'] for m in fine['modes']]);pairs=[];clusters=[]
    groups=[];start=0
    for i in range(1,len(ff)+1):
        if i==len(ff) or (ff[i]-ff[i-1])/ff[i-1]>limits['cluster_gap_relative']:groups.append(list(range(start,i)));start=i
    for group in groups:
        cols=[matched[i] for i in group];score=subspace_mac(b[:,group],a[:,cols],M);truncated=len(group)>1 and group[-1]==len(ff)-1
        frequency_errors=np.abs(np.sort(cf[cols])-ff[group])/ff[group]
        cluster_ok=not truncated and score>=limits['modal_assurance'] and max(frequency_errors)<=limits['frequency_relative']
        if len(group)>1:clusters.append(dict(fine_ranks=[i+1 for i in group],coarse_ranks=[i+1 for i in cols],minimum_subspace_mac=score,bank_boundary_ambiguous=truncated,accepted=bool(cluster_ok)))
        for i in group:
            j=matched[i];freq_error=float(abs(cf[j]-ff[i])/ff[i]);individual=scores[i,j]>=limits['modal_assurance'] and freq_error<=limits['frequency_relative']
            accepted=cluster_ok if len(group)>1 else bool(individual)
            pairs.append(dict(fine_rank=i+1,coarse_rank=j+1,fine_frequency_hz=float(ff[i]),coarse_frequency_hz=float(cf[j]),mac=float(scores[i,j]),frequency_relative_difference=freq_error,identity='cluster_only' if len(group)>1 else ('matched' if individual else 'unresolved'),accepted=bool(accepted)))
    rows=representatives(fine);influence=np.array([1. if fine['full_order'][i]['component']==0 else 0. for i in rows]);den=float(influence@M@influence);participation=(b.T@M@influence)**2/den
    monitored=[p for p in pairs if p['fine_rank']<=12]
    quality=dict(coarse=bank_quality(coarse),fine=bank_quality(fine));passed=all(p['accepted'] for p in monitored) and all(q['status']=='within_native_contract' for q in quality.values())
    return dict(status='within_tolerances' if passed else 'needs_refinement_or_larger_bank',pairs=pairs,clusters=clusters,native_bank_quality=quality,monitored_fine_ranks=list(range(1,13)),bank_size=len(ff),free_lateral_mass_fraction_by_rank=participation.tolist(),reported_free_lateral_mass_fraction=float(sum(participation)),participation_scope='Homogeneous-support free-coordinate lateral influence, not total structural mass; omitted modes are not renormalized.')
