"""Independent planar x/z Euler–Bernoulli reference, no native/library imports.
Three DOFs/node: Ux,Uz,theta=-Ry. Constant EA/EIy, rigid shared joints,
zero gravity, global nodal loads and uniform axial eigenstrain per segment.
A dense pivoted elimination intentionally differs from the native reducer.
"""
import math

def solve(model, thermal, factor):
    nodes = model['nodes']; tags = {x['id']:i for i,x in enumerate(nodes)}; n = 3*len(nodes)
    K = [[0.0]*n for _ in range(n)]; F = [0.0]*n; elements = []
    mats = {x['id']:x for x in model['materials']}; secs = {x['id']:x for x in model['sections']}; temperatures = {x['member']:x for x in thermal['members']}
    assert model['gravity_m_s2'] == [0,0,0]
    for member in model['members']:
        ia,ib = tags[member['node_a']],tags[member['node_b']]; a,b = nodes[ia]['xyz_m'],nodes[ib]['xyz_m']; assert a[1] == b[1] == 0
        dx,dz = b[0]-a[0],b[2]-a[2]; L = math.hypot(dx,dz); c,s = dx/L,dz/L
        E = mats[member['material']]['youngs_modulus_pa']; sec = secs[member['section']]; EA = E*sec['area_m2']; EI = E*sec['iy_m4']
        k = [[0.0]*6 for _ in range(6)]
        for i,j,v in [(0,0,EA/L),(0,3,-EA/L),(3,0,-EA/L),(3,3,EA/L)]:k[i][j]=v
        ids = [1,2,4,5]; bending = [[12,6*L,-12,6*L],[6*L,4*L*L,-6*L,2*L*L],[-12,-6*L,12,-6*L],[6*L,2*L*L,-6*L,4*L*L]]
        for i in range(4):
            for j in range(4):k[ids[i]][ids[j]] = EI/L**3*bending[i][j]
        T = [[0.0]*6 for _ in range(6)]
        for offset in [0,3]:T[offset][offset]=c;T[offset][offset+1]=s;T[offset+1][offset]=-s;T[offset+1][offset+1]=c;T[offset+2][offset+2]=1
        row=temperatures[member['id']];eps=row['expansion_per_k']*(row['temperature_k']-row['stress_free_temperature_k']);fe=[-EA*eps,0,0,EA*eps,0,0]
        indices=[3*ia,3*ia+1,3*ia+2,3*ib,3*ib+1,3*ib+2]
        for i in range(6):
            F[indices[i]] += sum(T[j][i]*fe[j] for j in range(6))
            for j in range(6):K[indices[i]][indices[j]] += sum(T[p][i]*k[p][q]*T[q][j] for p in range(6) for q in range(6))
        elements.append((member,indices,T,k,fe,eps,L,EA))
    for load in model['loads']:
        assert load['kind']==0 and not load['local'];v=load['values'];i=3*tags[load['target']]
        F[i]+=factor*v[0];F[i+1]+=factor*v[2];F[i+2]-=factor*v[4]
    fixed=set()
    for support in model['supports']:
        for axis,bit in enumerate([1,4,16]):
            if support['dof_mask']&bit:fixed.add(3*tags[support['node']]+axis)
    free=[i for i in range(n) if i not in fixed];A=[[K[i][j] for j in free]+[F[i]] for i in free]
    for k in range(len(free)):
        pivot=max(range(k,len(free)),key=lambda i:abs(A[i][k]));A[k],A[pivot]=A[pivot],A[k];assert abs(A[k][k])>1e-16
        for i in range(k+1,len(free)):
            f=A[i][k]/A[k][k]
            for j in range(k,len(free)+1):A[i][j]-=f*A[k][j]
    u=[0.0]*n
    for k in range(len(free)-1,-1,-1):u[free[k]]=(A[k][-1]-sum(A[k][j]*u[free[j]] for j in range(k+1,len(free))))/A[k][k]
    reactions=[sum(K[i][j]*u[j] for j in range(n))-F[i] for i in range(n)];forces={};energy=0
    for member,indices,T,k,fe,eps,L,EA in elements:
        local=[sum(T[i][j]*u[indices[j]] for j in range(6)) for i in range(6)];q=[sum(k[i][j]*local[j] for j in range(6))-fe[i] for i in range(6)];forces[member['id']]=q
        energy+=.5*EA/L*(local[3]-local[0]-eps*L)**2
        energy+=.5*sum(local[i]*k[i][j]*local[j] for i in [1,2,4,5] for j in [1,2,4,5])
    return dict(nodes={node['id']:dict(u=u[3*i:3*i+3],reaction=reactions[3*i:3*i+3]) for i,node in enumerate(nodes)},forces=forces,energy=energy)
