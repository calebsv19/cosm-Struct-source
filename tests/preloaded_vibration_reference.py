"""Independent shortened-column tangent, reference inertia and softening."""
import math
import frame_stability_reference as elastic
import frame_vibration_reference as vibration


def operators(n,support,P,angle=0):
    K=elastic.matrix(n,16,support,P)
    _,mass=vibration.operators(n)
    if angle:
        R=[[0.]*len(K) for _ in K]
        for i in range(n+1):
            R[3*i][3*i]=R[3*i+1][3*i+1]=math.cos(angle)
            R[3*i][3*i+1]=-math.sin(angle);R[3*i+1][3*i]=math.sin(angle)
            R[3*i+2][3*i+2]=1
        RK=[[sum(x*y for x,y in zip(row,col)) for col in zip(*K)] for row in R]
        K=[[sum(x*y for x,y in zip(row,col)) for col in R] for row in RK]
    return K,mass


def first_mode(n,support,P):
    K,mass=operators(n,support,P);free=elastic.free_indices(n,support)
    B=[[K[i][j]/math.sqrt(mass[i]*mass[j]) for j in free] for i in free]
    x=[math.sin(math.pi*(i//3+.5)/(n+1)) if i%3==1 else 0. for i in free]
    for _ in range(32):
        v=elastic.solve(B,x);norm=math.sqrt(sum(y*y for y in v));x=[y/norm for y in v]
    value=sum(x[i]*sum(k*v for k,v in zip(row,x)) for i,row in enumerate(B))
    assert value>0,'Reference needs a stable preloaded tangent'
    mode=[0.]*len(K)
    for i,y in zip(free,x):mode[i]=y/math.sqrt(mass[i])
    scale=max(abs(mode[3*i+1]) for i in range(n+1))
    return math.sqrt(value),[y/scale for y in mode]


def equilibrium(n,P,angle=0):
    result=[]
    for i in range(n+1):
        u=-P*(elastic.L*i/n)/(elastic.E*elastic.A)
        result.extend([u*math.cos(angle),u*math.sin(angle),0.])
    return result


def pinned_continuum(P):
    return vibration.continuum('pinned')*math.sqrt(1-P/elastic.euler('pinned'))
