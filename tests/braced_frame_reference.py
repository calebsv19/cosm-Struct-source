"""Validation-only quadrature assembly and exact modal polynomial forcing.

Imports no native matrices, fields, eigensolver or integration algorithm.
Euler-Bernoulli translational consistent mass matches the declared model; no
separate physical cross-section rotary inertia is added by either model.
"""
import math
import numpy as np


def assemble(scene):
    nodes = {n['id']: (i, np.array([n['x_m'], n['y_m']])) for i, n in enumerate(scene['nodes'])}
    n = len(nodes)*3
    k, mass, force = np.zeros((n, n)), np.zeros((n, n)), np.zeros(n)
    sections = {s['id']: s for s in scene['sections']}
    materials = {m['id']: m for m in scene['materials']}
    elements = {}
    points, weights = np.polynomial.legendre.leggauss(4)
    for member in scene['members']:
        ia, a = nodes[member['node_a']]; ib, b = nodes[member['node_b']]
        length = np.linalg.norm(b-a); c, s = (b-a)/length
        transform = np.array([[c,s,0,0,0,0],[-s,c,0,0,0,0],[0,0,1,0,0,0],
                              [0,0,0,c,s,0],[0,0,0,-s,c,0],[0,0,0,0,0,1.]])
        section = sections[member['section']]; mat = materials[member['material']]
        area = section['width_m']*section['height_m']; inertia = area*section['height_m']**2/12
        kl, ml = np.zeros((6,6)), np.zeros((6,6))
        axial = np.array([-1,0,0,1,0,0])/length
        for point, weight in zip(points, weights):
            x = (point+1)/2; w = weight*length/2
            curvature = np.array([0,(-6+12*x)/length**2,(-4+6*x)/length,
                                  0,(6-12*x)/length**2,(-2+6*x)/length])
            nx = np.array([1-x,0,0,x,0,0])
            ny = np.array([0,1-3*x*x+2*x**3,length*(x-2*x*x+x**3),0,3*x*x-2*x**3,length*(-x*x+x**3)])
            kl += w*mat['youngs_modulus_pa']*(area*np.outer(axial,axial)+inertia*np.outer(curvature,curvature))
            ml += w*mat['density_kg_m3']*area*(np.outer(nx,nx)+np.outer(ny,ny))
        ix = np.array([3*ia+j for j in range(3)]+[3*ib+j for j in range(3)])
        k[np.ix_(ix,ix)] += transform.T@kl@transform
        mass[np.ix_(ix,ix)] += transform.T@ml@transform
        elements[member['id']] = (ix, transform, kl)
    for load in scene['loads']:
        i = nodes[load['target']][0]*3
        force[i:i+3] += load['components'][:3]
    fixed = {nodes[s['node']][0]*3+j for s in scene['supports'] for j in range(3) if s['dof_mask'] & (1<<j)}
    free = np.array([i for i in range(n) if i not in fixed])
    u = np.zeros(n); u[free] = np.linalg.solve(k[np.ix_(free,free)], force[free])
    reactions = k@u-force
    kr, mr = k[np.ix_(free,free)], mass[np.ix_(free,free)]
    chol = np.linalg.cholesky(mr); inv = np.linalg.solve(chol.T, np.eye(len(free)))
    eigen, vectors = np.linalg.eigh(inv.T@kr@inv)
    phi = inv@vectors
    return dict(k=k, mass=mass, force=force, u=u, reactions=reactions, free=free,
                kr=kr, mr=mr, eigen=eigen, phi=phi, frequencies=np.sqrt(eigen)/(2*math.pi),
                end_forces={key: kl@t@u[ix] for key,(ix,t,kl) in elements.items()})


def exact_pulse(reference, times, alpha=1.):
    """Exact full-modal solution of each quintic pulse leg, then ringdown."""
    lam, phi = reference['eigen'], reference['phi']
    modal_force = phi.T@reference['force'][reference['free']]
    omega = np.sqrt(lam-alpha*alpha/4)
    q, v = np.zeros(len(lam)), np.zeros(len(lam))
    out = []
    start, end, direction, leg = 0., .12, 1., 0

    def coefficients(direction, initial):
        p = np.array([initial,0,0,10/.12**3,-15/.12**4,6/.12**5])*direction
        # Second leg starts at 1 and decreases by the same smooth polynomial.
        if direction < 0:
            p[0] = 1.
        co = np.zeros((8,len(lam)))
        for r in range(5,-1,-1):
            co[r] = (modal_force*p[r]-alpha*(r+1)*co[r+1]-(r+2)*(r+1)*co[r+2])/lam
        return co

    co = coefficients(1.,0.)
    def propagate(t, initial_q, initial_v, co):
        particular = sum(co[r]*t**r for r in range(6))
        velocity = sum(r*co[r]*t**(r-1) for r in range(1,6))
        a = initial_q-co[0]; b = (initial_v-co[1]+alpha*a/2)/omega
        oscillation = a*np.cos(omega*t)+b*np.sin(omega*t)
        return (particular+np.exp(-alpha*t/2)*oscillation,
                velocity+np.exp(-alpha*t/2)*(-alpha*oscillation/2+omega*(-a*np.sin(omega*t)+b*np.cos(omega*t))))

    for time in times:
        while time > end and leg < 2:
            q,v = propagate(end-start,q,v,co); start=end; leg+=1
            if leg == 1:
                end=.24; co=coefficients(-1.,0.)
            else:
                end=float('inf'); co=np.zeros_like(co)
        current,_ = propagate(time-start,q,v,co)
        out.append(phi@current)
    return np.array(out)
