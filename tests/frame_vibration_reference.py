"""Independent diagonal inertia, elastic energy and oscillator references."""
import math
import frame_stability_reference as elastic


def operators(n, rho=7850., extra=0., angle=0.):
    K = elastic.matrix(n,16,'cantilever',0)
    mass = [0.] * len(K)
    h, A, I = elastic.L/n, elastic.A, elastic.inertia(16)
    for e in range(n):
        for node in [e,e+1]:
            for j in [0,1]:
                mass[3*node+j] += rho*A*h/2
            # Integral of squared Hermite end-rotation shape plus section
            # rotary inertia, diagonalized by the admitted formulation.
            mass[3*node+2] += rho*A*h**3/105+rho*I*h/2
    for j in [0,1]:
        mass[3*n+j] += extra
    if angle:
        R = [[0.]*len(K) for _ in K]
        for i in range(n+1):
            R[3*i][3*i] = R[3*i+1][3*i+1] = math.cos(angle)
            R[3*i][3*i+1] = -math.sin(angle)
            R[3*i+1][3*i] = math.sin(angle)
            R[3*i+2][3*i+2] = 1
        RK = [[sum(a*b for a,b in zip(row,col)) for col in zip(*K)] for row in R]
        K = [[sum(a*b for a,b in zip(row,col)) for col in R] for row in RK]
    return K,mass


def first_mode(n,support,rho=7850.,extra=0.):
    K,mass = operators(n,rho,extra)
    free = elastic.free_indices(n,support)
    B = [[K[i][j]/math.sqrt(mass[i]*mass[j]) for j in free] for i in free]
    # Inverse iteration with independent partial-pivot elimination. Production
    # static scaled-spectrum code and native tangent are never imported.
    x = [math.sin(math.pi*(i//3+.5)/(n+1)) if i%3==1 else 0. for i in free]
    for _ in range(32):
        v=elastic.solve(B,x);norm=math.sqrt(sum(y*y for y in v));x=[y/norm for y in v]
    value=sum(x[i]*sum(a*b for a,b in zip(row,x)) for i,row in enumerate(B))
    mode=[0.]*len(K)
    for i,y in zip(free,x):
        mode[i]=y/math.sqrt(mass[i])
    scale=max(abs(mode[3*i+1]) for i in range(n+1))
    mode=[y/scale for y in mode]
    return math.sqrt(value),mode


def continuum(support,rho=7850.):
    beta=1.875104068711961 if support=='cantilever' else math.pi
    return beta**2*math.sqrt(elastic.E*elastic.I/(rho*elastic.A))/elastic.L**2


def newmark(w,alpha,dt,count,q0):
    q,v,a=q0,0.,-w*w*q0
    result=[(q,v)]
    for _ in range(count):
        qp=q+dt*v+dt*dt*a/4;vp=v+dt*a/2
        a=(-w*w*qp-alpha*vp)/(1+alpha*dt/2+w*w*dt*dt/4)
        q=qp+dt*dt*a/4;v=vp+dt*a/2;result.append((q,v))
    return result


def analytic(w,alpha,t,q0):
    wd=math.sqrt(w*w-alpha*alpha/4)
    return q0*math.exp(-alpha*t/2)*(math.cos(wd*t)+alpha/(2*wd)*math.sin(wd*t))
