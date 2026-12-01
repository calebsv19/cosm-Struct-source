"""Independent connected-frame energy, AD, equilibrium and vibration references.

Pure Python; no native operators/state used in equilibrium or modal calculation.
Six-variable second-order jets differentiate scalar elastic energy, separately
from the production manual force/tangent assembly. SI coordinates throughout.
"""
import math
import frame_stability_reference as beam
import frame_vibration_reference as vibration


from imperfect_vibration_reference import Jet, rotate


def geometry(subdivisions, mirror=False, angle=0):
    vertices=[(0,0),(0,2),(2,2),(2,0)];xy=[]
    for a,b in zip(vertices,vertices[1:]):
        for i in range(subdivisions):
            t=i/subdivisions;x=(1-t)*a[0]+t*b[0];y=(1-t)*a[1]+t*b[1]
            if mirror:x=-x
            xy.append((math.cos(angle)*x-math.sin(angle)*y,math.sin(angle)*x+math.cos(angle)*y))
    x,y=vertices[-1];x=-x if mirror else x;xy.append((math.cos(angle)*x-math.sin(angle)*y,math.sin(angle)*x+math.cos(angle)*y));return xy


def edges(subdivisions):return [(i,i+1) for i in range(3*subdivisions)]


def free_indices(subdivisions):return list(range(3,9*subdivisions))


def evaluate(subdivisions,u,mirror=False,angle=0):
    xy=geometry(subdivisions,mirror,angle);nd=len(u);force=[0.]*nd;K=[[0.]*nd for _ in u];energy=0
    for na,nb in edges(subdivisions):
        at=[3*node+j for node in [na,nb] for j in range(3)];q=[Jet(u[k],[float(i==j) for j in range(6)]) for i,k in enumerate(at)]
        rx,ry=xy[nb][0]-xy[na][0],xy[nb][1]-xy[na][1];h=math.hypot(rx,ry);dx=q[3]-q[0];dy=q[4]-q[1]
        x,y=rx+dx,ry+dy;l=(x*x+y*y).sqrt();extension=(2*(rx*dx+ry*dy)+dx*dx+dy*dy)/(l+h)
        phi=((rx*y-ry*x)/(rx*x+ry*y)).atan();a,b=q[2]-phi,q[5]-phi
        U=beam.E*beam.A/(2*h)*extension*extension+2*beam.E*beam.inertia(16)/h*(a*a+a*b+b*b)
        energy+=U.v
        for i,k in enumerate(at):
            force[k]+=U.g[i]
            for j,z in enumerate(at):K[k][z]+=U.h[i][j]
    return energy,force,K


def mass(subdivisions):
    xy=geometry(subdivisions);m=[0.]* (3*len(xy))
    for a,b in edges(subdivisions):
        h=math.dist(xy[a],xy[b]);rho=7850
        for i in [a,b]:
            for j in [0,1]:m[3*i+j]+=rho*beam.A*h/2
            m[3*i+2]+=rho*beam.A*h**3/105+rho*beam.inertia(16)*h/2
    return m


def held(subdivisions,P,angle=0):
    load=[0.]* (3*(3*subdivisions+1))
    for node in [subdivisions,2*subdivisions]:load[3*node]=P*math.sin(angle);load[3*node+1]=-P*math.cos(angle)
    return load


def equilibrium(subdivisions,P):
    u=[0.]*(3*(3*subdivisions+1));free=free_indices(subdivisions);load=held(subdivisions,P)
    for factor in [.25,.5,.75,1]:
        for _ in range(30):
            _,g,K=evaluate(subdivisions,u);res=[g[i]-factor*load[i] for i in free]
            if max(abs(v) for v in res)<1e-8:break
            step=beam.solve(beam.reduced(K,free),[-v for v in res]);norm=max(abs(v) for v in res);alpha=1
            for _ in range(25):
                v=u.copy()
                for i,du in zip(free,step):v[i]+=alpha*du
                _,trial,_=evaluate(subdivisions,v)
                if max(abs(trial[i]-factor*load[i]) for i in free)<norm or alpha<1e-6:break
                alpha*=.5
            u=v
        _,g,K=evaluate(subdivisions,u)
        assert max(abs(g[i]-factor*load[i]) for i in free)<1e-6,'Independent equilibrium did not converge'
        assert beam.positive(beam.reduced(K,free)),'Stop: nonpositive loaded tangent'
    return u


def first_mode(K,mass,free):
    B=[[K[i][j]/math.sqrt(mass[i]*mass[j]) for j in free] for i in free]
    x=[math.sin(math.pi*(i//3+.5)/(len(K)//3)) if i%3==0 else 0. for i in free]
    for _ in range(40):
        y=beam.solve(B,x);norm=math.sqrt(sum(v*v for v in y));x=[v/norm for v in y]
    value=sum(v*sum(k*w for k,w in zip(row,x)) for v,row in zip(x,B));assert value>0
    mode=[0.]*len(K)
    for i,v in zip(free,x):mode[i]=v/math.sqrt(mass[i])
    scale=max(abs(v) for i,v in enumerate(mode) if i%3==0)
    # Fix sign to make positive modal amplitude comparable under reflection.
    k=max((i for i in range(len(mode)) if i%3==0),key=lambda i:abs(mode[i]));sign=1 if mode[k]>0 else -1
    return math.sqrt(value),[sign*v/scale for v in mode]


