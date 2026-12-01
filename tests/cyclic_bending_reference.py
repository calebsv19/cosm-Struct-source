"""Independent exact-in-depth piecewise-affine isotropic plastic history.

No production operator/tangent imports. Spatial Simpson refinement is separate
from native member and fiber integration. Signed stress convention matches the
previous scalar point reference: strain=-curvature*y.
"""
import math
from nonuniform_bending_reference import L,B,D,E,Y,H,SAMPLE_X

# Segments carry [a,b,p_slope,p_intercept,q_slope,q_intercept].
VIRGIN=[(0.,D/2,0.,0.,0.,0.)]

def integral_linear(a,b,c,d):
    return c*(b*b-a*a)/2+d*(b-a)

def integral_square(a,b,c,d):
    return c*c*(b**3-a**3)/3+c*d*(b*b-a*a)+d*d*(b-a)

def trial(k,history,details=False):
    moment=elastic=hardening=dissipation=0.;updated=[]
    for a,b,pa,pb,qa,qb in history:
        sa,sb=E*(-k-pa),-E*pb
        cuts=[a,b]
        for sign in [-1,1]:
            ca,cb=sign*sa-H*qa,sign*sb-Y-H*qb
            if ca:
                root=-cb/ca
                if a+1e-16<root<b-1e-16:cuts.append(root)
        cuts.sort()
        for lo,hi in zip(cuts,cuts[1:]):
            mid=(lo+hi)/2;t=sa*mid+sb;radius=Y+H*(qa*mid+qb)
            p0,p1,q0,q1=pa,pb,qa,qb
            if abs(t)>radius:
                sign=1 if t>0 else -1
                da,db=(sign*sa-H*qa)/(E+H),(sign*sb-Y-H*qb)/(E+H)
                p0+=sign*da;p1+=sign*db;q0+=da;q1+=db
            ca,cb=E*(-k-p0),-E*p1
            moment-=2*B*(ca*(hi**3-lo**3)/3+cb*(hi*hi-lo*lo)/2)
            if details:
                elastic+=B/E*integral_square(lo,hi,ca,cb)
                hardening+=B*H*integral_square(lo,hi,q0,q1)
                dissipation+=2*B*Y*integral_linear(lo,hi,q0,q1)
                updated.append((lo,hi,p0,p1,q0,q1))
    return moment,updated,(elastic,hardening,dissipation)

def solve(moment,history):
    lo,hi=-1.,1.
    for _ in range(60):
        mid=(lo+hi)/2
        if trial(mid,history)[0]<moment:lo=mid
        else:hi=mid
    k=(lo+hi)/2
    _,updated,energy=trial(k,history,True)
    return k,updated,energy

def continuous(factors,peak,cells):
    h=L/cells;xs=[i*h for i in range(cells+1)]
    histories=[VIRGIN for _ in xs];frames=[]
    for factor in factors:
        ks=[];energies=[]
        for i,x in enumerate(xs):
            k,histories[i],values=solve(peak*factor*(L-x),histories[i]);ks.append(k);energies.append(values)
        theta=weighted=0.;totals=[0.,0.,0.];samples=[[0.,0.,0.,ks[0]]]
        for i in range(2,cells+1,2):
            theta+=h/3*(ks[i-2]+4*ks[i-1]+ks[i]);weighted+=h/3*(xs[i-2]*ks[i-2]+4*xs[i-1]*ks[i-1]+xs[i]*ks[i])
            for j in range(3):totals[j]+=h/3*(energies[i-2][j]+4*energies[i-1][j]+energies[i][j])
            if i%(cells//16)==0:samples.append([0.,xs[i]*theta-weighted,theta,ks[i]])
        root=histories[0][-1];qroot=root[4]*D/2+root[5];proot=root[2]*D/2+root[3]
        frames.append(dict(factor=factor,samples=samples,elastic_j=totals[0],hardening_j=totals[1],dissipation_j=totals[2],internal_work_j=sum(totals),root_q=qroot,root_p=proot))
    return frames
