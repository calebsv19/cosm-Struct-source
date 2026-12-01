"""Independent scalar elastic energy with second-order jets and SVD constraints."""
import math
import numpy as np
from imperfect_vibration_reference import Jet
from frame_connections_reference import assemble


BRACES={}

def evaluate(scene,u):
    count=len(u);force=np.zeros(count);tangent=np.zeros((count,count));energy=0.
    nodes={n['id']:(i,n['x_m'],n['y_m']) for i,n in enumerate(scene['nodes'])}
    sections={s['id']:s for s in scene['sections']};materials={m['id']:m for m in scene['materials']}
    for member in scene['members']:
        na,xa,ya=nodes[member['node_a']];nb,xb,yb=nodes[member['node_b']]
        at=[3*n+j for n in (na,nb) for j in range(3)];q=[Jet(float(u[k]),[float(i==j) for j in range(6)]) for i,k in enumerate(at)]
        rx,ry=xb-xa,yb-ya;length=math.hypot(rx,ry);dx=q[3]-q[0];dy=q[4]-q[1]
        x,y=rx+dx,ry+dy;l=(x*x+y*y).sqrt();extension=(2*(rx*dx+ry*dy)+dx*dx+dy*dy)/(l+length)
        phi=((rx*y-ry*x)/(rx*x+ry*y)).atan();a,b=q[2]-phi,q[5]-phi
        section=sections[member['section']];E=materials[member['material']]['youngs_modulus_pa'];A=section['width_m']*section['height_m'];I=A*section['height_m']**2/12
        if member['id'] in BRACES:
            margin=extension-BRACES[member['id']]
            value=E*A/(2*length)*margin*margin if margin.v>0 else Jet(0.,[0.]*6)
        else:
            value=E*A/(2*length)*extension*extension+2*E*I/length*(a*a+a*b+b*b)
        energy+=value.v;force[at]+=value.g;tangent[np.ix_(at,at)]+=np.array(value.h)
    for connection in scene['connections']:
        if connection['kind']!='elastic':continue
        for j in range(3):
            if not connection['dof_mask']&(1<<j):continue
            a=3*nodes[connection['node_a']][0]+j;b=3*nodes[connection['node_b']][0]+j;k=connection['stiffness'][j];delta=u[b]-u[a]
            energy+=.5*k*delta*delta;force[a]-=k*delta;force[b]+=k*delta
            tangent[a,a]+=k;tangent[b,b]+=k;tangent[a,b]-=k;tangent[b,a]-=k
    return energy,force,tangent


def mass_matrix(scene,masses,axial_members=()):
    M=assemble(scene,axial_members)['mass'].copy();nodes={n['id']:i for i,n in enumerate(scene['nodes'])}
    for mass in masses:
        i=3*nodes[mass['node']];M[i,i]+=mass['mass_kg'];M[i+1,i+1]+=mass['mass_kg'];M[i+2,i+2]+=mass.get('inertia_kg_m2',0)
    return M


def solve(scene,masses,axial_members=()):
    base=assemble(scene,axial_members);Z=base['nullspace'];u=np.zeros(len(base['force']));held=base['force']
    for factor in (.25,.5,.75,1.):
        for _ in range(35):
            energy,g,K=evaluate(scene,u);r=Z.T@(g-factor*held)
            if max(abs(r))<1e-8:break
            step=Z@np.linalg.solve(Z.T@K@Z,-r);scale=1.
            for _ in range(25):
                trial=u+scale*step;_,new,_=evaluate(scene,trial)
                if np.linalg.norm(Z.T@(new-factor*held),np.inf)<np.linalg.norm(r,np.inf):break
                scale*=.5
            u=trial
        assert max(abs(Z.T@(evaluate(scene,u)[1]-factor*held)))<1e-6
    energy,g,K=evaluate(scene,u);M=base['mass'].copy();nodes={n['id']:i for i,n in enumerate(scene['nodes'])}
    for mass in masses:
        i=3*nodes[mass['node']];M[i,i]+=mass['mass_kg'];M[i+1,i+1]+=mass['mass_kg'];M[i+2,i+2]+=mass.get('inertia_kg_m2',0)
    kr,mr=Z.T@K@Z,Z.T@M@Z;np.linalg.cholesky(kr)
    inv=np.linalg.solve(np.linalg.cholesky(mr).T,np.eye(len(mr)));lam,vec=np.linalg.eigh(inv.T@kr@inv)
    return dict(u=u,energy=energy,g=g,K=K,M=M,Z=Z,phi=Z@inv@vec,eigen=lam,frequencies=np.sqrt(lam)/(2*np.pi))
