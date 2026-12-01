"""Independent crooked-column energy, AD, equilibrium and vibration references.

Pure Python; no native operators/state used in equilibrium or modal calculation.
Six-variable second-order jets differentiate scalar elastic energy, separately
from the production manual force/tangent assembly. SI coordinates throughout.
"""
import math
import frame_stability_reference as beam
import frame_vibration_reference as vibration


class Jet:
    def __init__(self, value, gradient=None, hessian=None):
        self.v=value;self.g=gradient or [0.]*6;self.h=hessian or [[0.]*6 for _ in range(6)]

    def __add__(self, other):
        b=other if isinstance(other,Jet) else Jet(other)
        return Jet(self.v+b.v,[x+y for x,y in zip(self.g,b.g)],[[x+y for x,y in zip(r,s)] for r,s in zip(self.h,b.h)])
    __radd__=__add__

    def __neg__(self):return self*-1
    def __sub__(self,b):return self+-b
    def __rsub__(self,b):return b+-self

    def __mul__(self, other):
        b=other if isinstance(other,Jet) else Jet(other)
        return Jet(self.v*b.v,[x*b.v+self.v*y for x,y in zip(self.g,b.g)],[[self.h[i][j]*b.v+self.v*b.h[i][j]+self.g[i]*b.g[j]+b.g[i]*self.g[j] for j in range(6)] for i in range(6)])
    __rmul__=__mul__

    def compose(self,value,first,second):
        return Jet(value,[first*x for x in self.g],[[first*self.h[i][j]+second*self.g[i]*self.g[j] for j in range(6)] for i in range(6)])

    def __truediv__(self,b):
        if not isinstance(b,Jet):return self*(1/b)
        return self*b.compose(1/b.v,-1/b.v**2,2/b.v**3)

    def sqrt(self):
        v=math.sqrt(self.v);return self.compose(v,.5/v,-.25/v**3)

    def atan(self):return self.compose(math.atan(self.v),1/(1+self.v**2),-2*self.v/(1+self.v**2)**2)


def geometry(n,support,amplitude,angle=0):
    xy=[]
    for i,shape in enumerate(beam.mode_shape(n,support)):
        x,y=beam.L*i/n,amplitude*shape
        xy.append((math.cos(angle)*x-math.sin(angle)*y,math.sin(angle)*x+math.cos(angle)*y))
    return xy


def evaluate(n,support,amplitude,u,angle=0):
    xy=geometry(n,support,amplitude,angle);nd=len(u);force=[0.]*nd;K=[[0.]*nd for _ in u];energy=0
    for e in range(n):
        at=[3*e+i for i in range(6)];q=[Jet(u[k],[float(i==j) for j in range(6)]) for i,k in enumerate(at)]
        rx,ry=xy[e+1][0]-xy[e][0],xy[e+1][1]-xy[e][1];h=math.hypot(rx,ry);dx=q[3]-q[0];dy=q[4]-q[1]
        # Rationalized extension avoids subtracting almost equal lengths.
        x,y=rx+dx,ry+dy;l=(x*x+y*y).sqrt();extension=(2*(rx*dx+ry*dy)+dx*dx+dy*dy)/(l+h)
        phi=((rx*y-ry*x)/(rx*x+ry*y)).atan();a,b=q[2]-phi,q[5]-phi
        U=beam.E*beam.A/(2*h)*extension*extension+2*beam.E*beam.inertia(16)/h*(a*a+a*b+b*b)
        energy+=U.v
        for i,k in enumerate(at):
            force[k]+=U.g[i]
            for j,z in enumerate(at):K[k][z]+=U.h[i][j]
    return energy,force,K


def mass(n,support,amplitude):
    xy=geometry(n,support,amplitude);m=[0.]* (3*(n+1))
    for e in range(n):
        h=math.dist(xy[e],xy[e+1]);rho=7850
        for i in [e,e+1]:
            for j in [0,1]:m[3*i+j]+=rho*beam.A*h/2
            m[3*i+2]+=rho*beam.A*h**3/105+rho*beam.inertia(16)*h/2
    return m


def held(n,P,angle=0):
    load=[0.]* (3*(n+1));load[3*n]=-P*math.cos(angle);load[3*n+1]=-P*math.sin(angle);return load


def equilibrium(n,support,amplitude,P):
    nd=3*(n+1);u=[0.]*nd;free=beam.free_indices(n,support);load=held(n,P)
    # Separate continuation/Newton solve on AD energy with partial-pivot elimination.
    for factor in [.25,.5,.75,1]:
        for _ in range(30):
            U,g,K=evaluate(n,support,amplitude,u);res=[g[i]-factor*load[i] for i in free]
            if max(abs(v) for v in res)<1e-8:break
            step=beam.solve(beam.reduced(K,free),[-v for v in res]);norm=max(abs(v) for v in res);alpha=1
            for _ in range(25):
                v=u.copy()
                for i,du in zip(free,step):v[i]+=alpha*du
                _,trial,_=evaluate(n,support,amplitude,v)
                if max(abs(trial[i]-factor*load[i]) for i in free)<norm or alpha<1e-6:break
                alpha*=.5
            u=v
        _,g,K=evaluate(n,support,amplitude,u)
        assert max(abs(g[i]-factor*load[i]) for i in free)<1e-6,'Independent equilibrium did not converge'
    return u


def first_mode(K,mass,free):
    B=[[K[i][j]/math.sqrt(mass[i]*mass[j]) for j in free] for i in free]
    x=[math.sin(math.pi*(i//3+.5)/(len(K)//3)) if i%3==1 else 0. for i in free]
    for _ in range(40):
        y=beam.solve(B,x);norm=math.sqrt(sum(v*v for v in y));x=[v/norm for v in y]
    value=sum(v*sum(k*w for k,w in zip(row,x)) for v,row in zip(x,B));assert value>0
    mode=[0.]*len(K)
    for i,v in zip(free,x):mode[i]=v/math.sqrt(mass[i])
    scale=max(abs(v) for i,v in enumerate(mode) if i%3==1)
    # Fix sign to make positive modal amplitude comparable under reflection.
    k=max((i for i in range(len(mode)) if i%3==1),key=lambda i:abs(mode[i]));sign=1 if mode[k]>0 else -1
    return math.sqrt(value),[sign*v/scale for v in mode]


def rotate(vector,angle):
    v=vector.copy()
    for i in range(len(v)//3):
        x,y=v[3*i:3*i+2];v[3*i]=math.cos(angle)*x-math.sin(angle)*y;v[3*i+1]=math.sin(angle)*x+math.cos(angle)*y
    return v
