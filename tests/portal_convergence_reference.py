"""Portal mesh and reference-inertia study, independent of native assembly.

Reuses scalar-energy AD primitives, not native matrices or modal solvers.
Consistent mass is a reference only; the production diagonal owner is unchanged.
"""
import math
from imperfect_vibration_reference import Jet
import frame_stability_reference as beam
import frame_vibration_reference as vibration

RHO = 7850.
GAUSS = {
    4: ([-.8611363115940526, -.3399810435848563, .3399810435848563, .8611363115940526],
        [.34785484513745385, .6521451548625461, .6521451548625461, .34785484513745385]),
    5: ([-.9061798459386640, -.5384693101056831, 0., .5384693101056831, .9061798459386640],
        [.2369268850561891, .4786286704993665, .5688888888888889, .4786286704993665, .2369268850561891]),
}


def geometry(counts):
    vertices = [(0., 0.), (0., 2.), (2., 2.), (2., 0.)]
    xy = []
    for n, a, b in zip(counts, vertices, vertices[1:]):
        for k in range(n):
            t = k/n
            xy.append(((1-t)*a[0]+t*b[0], (1-t)*a[1]+t*b[1]))
    return xy+[vertices[-1]]


def free_indices(counts):
    return list(range(3, 3*sum(counts)))


def evaluate(counts, u):
    xy = geometry(counts); nd = len(u)
    force = [0.]*nd; K = [[0.]*nd for _ in u]; energy = 0.
    for na in range(len(xy)-1):
        nb = na+1
        at = [3*node+j for node in [na, nb] for j in range(3)]
        q = [Jet(u[k], [float(i == j) for j in range(6)]) for i, k in enumerate(at)]
        rx, ry = xy[nb][0]-xy[na][0], xy[nb][1]-xy[na][1]
        h = math.hypot(rx, ry); dx = q[3]-q[0]; dy = q[4]-q[1]
        x, y = rx+dx, ry+dy; length = (x*x+y*y).sqrt()
        extension = (2*(rx*dx+ry*dy)+dx*dx+dy*dy)/(length+h)
        phi = ((rx*y-ry*x)/(rx*x+ry*y)).atan()
        a, b = q[2]-phi, q[5]-phi
        U = beam.E*beam.A/(2*h)*extension*extension+2*beam.E*beam.inertia(16)/h*(a*a+a*b+b*b)
        energy += U.v
        for i, k in enumerate(at):
            force[k] += U.g[i]
            for j, z in enumerate(at):
                K[k][z] += U.h[i][j]
    return energy, force, K


def held(counts, P):
    load = [0.]*(3*(sum(counts)+1))
    for node in [counts[0], counts[0]+counts[1]]:
        load[3*node+1] = -P
    return load


def factor(K):
    """Factor once for repeated reference inverse iteration; no native helper."""
    L = [[0.]*len(K) for _ in K]
    for i in range(len(K)):
        for j in range(i+1):
            v = K[i][j]-sum(L[i][k]*L[j][k] for k in range(j))
            if i == j:
                assert v > 0, 'Stop: nonpositive reference tangent'
                L[i][j] = math.sqrt(v)
            else:
                L[i][j] = v/L[j][j]
    return L


def backsolve(L, rhs):
    y = []
    for i, row in enumerate(L):
        y.append((rhs[i]-sum(row[j]*y[j] for j in range(i)))/row[i])
    x = [0.]*len(y)
    for i in reversed(range(len(y))):
        x[i] = (y[i]-sum(L[j][i]*x[j] for j in range(i+1, len(y))))/L[i][i]
    return x


def multiply(A, x):
    return [sum(a*b for a, b in zip(row, x)) for row in A]


def quadratic(A, x):
    return sum(a*b for a, b in zip(x, multiply(A, x)))


def equilibrium(counts, P):
    u = [0.]*(3*(sum(counts)+1)); free = free_indices(counts); load = held(counts, P)
    for fraction in [.25, .5, .75, 1.]:
        for _ in range(12):
            _, g, K = evaluate(counts, u)
            residual = [fraction*load[i]-g[i] for i in free]
            if max(map(abs, residual)) < 1e-8:
                break
            du = backsolve(factor(beam.reduced(K, free)), residual)
            for i, v in zip(free, du):
                u[i] += v
        _, g, K = evaluate(counts, u)
        assert max(abs(fraction*load[i]-g[i]) for i in free) < 1e-6
    factor(beam.reduced(K, free))
    return u


def shape(t, h):
    axial = [1-t, 0., 0., t, 0., 0.]
    transverse = [0., 1-3*t*t+2*t**3, h*(t-2*t*t+t**3), 0., 3*t*t-2*t**3, h*(-t*t+t**3)]
    rotation = [0., (-6*t+6*t*t)/h, 1-4*t+3*t*t, 0., (6*t-6*t*t)/h, -2*t+3*t*t]
    return axial, transverse, rotation


def local_mass(h, rotary=True, order=4):
    M = [[0.]*6 for _ in range(6)]
    for xi, weight in zip(*GAUSS[order]):
        a, v, theta = shape((xi+1)/2, h)
        for i in range(6):
            for j in range(6):
                M[i][j] += RHO*h*weight/2*(beam.A*(a[i]*a[j]+v[i]*v[j])+(beam.inertia(16)*theta[i]*theta[j] if rotary else 0.))
    return M


def mass(counts, kind='diagonal', rotary=True, order=4):
    xy = geometry(counts); nd = 3*len(xy); M = [[0.]*nd for _ in range(nd)]
    for na in range(len(xy)-1):
        nb = na+1; dx = xy[nb][0]-xy[na][0]; dy = xy[nb][1]-xy[na][1]
        h = math.hypot(dx, dy); c, s = dx/h, dy/h
        at = [3*node+j for node in [na, nb] for j in range(3)]
        if kind == 'diagonal':
            for node in [na, nb]:
                M[3*node][3*node] += RHO*beam.A*h/2
                M[3*node+1][3*node+1] += RHO*beam.A*h/2
                M[3*node+2][3*node+2] += RHO*beam.A*h**3/105+RHO*beam.inertia(16)*h/2
        else:
            T = [[0.]*6 for _ in range(6)]
            for a in [0, 3]:
                T[a][a] = c; T[a][a+1] = s
                T[a+1][a] = -s; T[a+1][a+1] = c; T[a+2][a+2] = 1.
            local = local_mass(h, rotary, order)
            for i, k in enumerate(at):
                for j, z in enumerate(at):
                    M[k][z] += sum(T[a][i]*local[a][b]*T[b][j] for a in range(6) for b in range(6))
    return M


def first_mode(K, M, free):
    kr, mr = beam.reduced(K, free), beam.reduced(M, free)
    L = factor(kr); x = [1. if i % 3 == 0 else 0. for i in free]
    for _ in range(60):
        x = backsolve(L, multiply(mr, x))
        scale = math.sqrt(quadratic(mr, x)); x = [v/scale for v in x]
    eigenvalue = quadratic(kr, x)/quadratic(mr, x)
    assert eigenvalue > 0
    residual = max(abs(a-eigenvalue*b) for a, b in zip(multiply(kr, x), multiply(mr, x)))/max(map(abs, multiply(kr, x)))
    out = [0.]*len(K)
    for i, v in zip(free, x): out[i] = v
    scale = max(abs(v) for i, v in enumerate(out) if i % 3 == 0)
    return math.sqrt(eigenvalue), [v/scale for v in out], residual


def sway_compliance(K, counts):
    load = [0.]*len(K); free = free_indices(counts)
    for node in [counts[0], counts[0]+counts[1]]: load[3*node] = .5
    u = backsolve(factor(beam.reduced(K, free)), [load[i] for i in free])
    return sum(a*b for a, b in zip(u, [load[i] for i in free]))
