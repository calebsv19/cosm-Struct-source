"""Reference-coordinate Hermite comparison basis, never used for solving."""
import math
import numpy as np

def expansion(result):
    T=np.zeros((len(result['full_order']),result['free_coordinates']))
    for i,row in enumerate(result['expansion']):
        for col,value in row:T[i,int(col)]=value
    return T

def representatives(result):
    T=expansion(result);rows=[]
    for j in range(T.shape[1]):
        found=np.flatnonzero((abs(T[:,j]-1)<1e-14)&(np.count_nonzero(T,axis=1)==1))
        if not len(found):raise ValueError('Confidence comparison requires coincident unit-coordinate ties')
        rows.append(int(found[0]))
    return rows

def interpolate(scene,result,values,target_scene,target_result):
    """Displacement/rotation at target material nodes. IDs alone are insufficient:
    parent-n2 changes its physical station when the segmentation changes.
    End leaves retain their own rotations instead of merging coincident joints.
    """
    source={n['id']:n for n in scene['nodes']};target={n['id']:n for n in target_scene['nodes']};index={(d['id'],d['component']):i for i,d in enumerate(result['full_order'])};values=np.asarray(values);out=np.zeros(values.shape[:-1]+(len(target_result['full_order']),))
    for row,dof in enumerate(target_result['full_order']):
        name=dof['id'];component=dof['component'];point=target[name]
        if name in source and math.hypot(source[name]['x_m']-point['x_m'],source[name]['y_m']-point['y_m'])<1e-12:
            out[...,row]=values[...,index[name,component]];continue
        if '-n' not in name:raise ValueError('Unknown material station '+name)
        parent=name.rsplit('-n',1)[0];found=False
        for e in scene['members']:
            if e['id'].rsplit('-e',1)[0]!=parent:continue
            a,b=source[e['node_a']],source[e['node_b']];dx=b['x_m']-a['x_m'];dy=b['y_m']-a['y_m'];L=math.hypot(dx,dy);c,s=dx/L,dy/L;x=((point['x_m']-a['x_m'])*c+(point['y_m']-a['y_m'])*s)/L
            if x < -1e-10 or x > 1+1e-10:continue
            qa=np.stack([values[...,index[e['node_a'],j]] for j in range(3)],axis=-1);qb=np.stack([values[...,index[e['node_b'],j]] for j in range(3)],axis=-1)
            ua=c*qa[...,0]+s*qa[...,1];ub=c*qb[...,0]+s*qb[...,1];va=-s*qa[...,0]+c*qa[...,1];vb=-s*qb[...,0]+c*qb[...,1]
            u=(1-x)*ua+x*ub;v=(1-3*x*x+2*x**3)*va+L*(x-2*x*x+x**3)*qa[...,2]+(3*x*x-2*x**3)*vb+L*(-x*x+x**3)*qb[...,2]
            rotation=(-6*x+6*x*x)/L*va+(1-4*x+3*x*x)*qa[...,2]+(6*x-6*x*x)/L*vb+(-2*x+3*x*x)*qb[...,2]
            out[...,row]=(c*u-s*v,s*u+c*v,rotation)[component];found=True;break
        if not found:raise ValueError('Missing physical member station '+name)
    return out
