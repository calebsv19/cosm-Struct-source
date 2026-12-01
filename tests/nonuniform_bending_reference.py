"""Independent statically determinate beam integration and section histories.

Reuses the prior independently written scalar uniaxial/rectangular-section
reference, never production operators. Nodal fields follow integrals of the
linear curvature through the two Gauss points; the continuous beam uses analytic
section integration and independently refined spatial Simpson integration.
"""
import math
import frame_resolution_reference as section

L, B, D, E, Y, H = .5, .05, .02, 2e11, 2.5e8, 2e10
I = B*D**3/12
FACTORS = [0., .65, .85, 1., .5, 0.]
SAMPLE_X = [L*i/16 for i in range(17)]
PEAKS = {'elastic': 1000., 'plastic': 2200.}
assert (L, B, D, E, Y, H) == (section.L, section.B, section.DEPTH, section.E, section.Y, section.H)


def discrete(n, fibers, case):
    h = L/n
    ys = [D*((i+.5)/fibers-.5) for i in range(fibers)]
    area = B*D/fibers
    stations = [h*(e+.5+s/math.sqrt(12)) for e in range(n) for s in [-1, 1]]
    p = [[0.]*fibers for _ in stations]
    q = [[0.]*fibers for _ in stations]
    frames = []
    for factor in FACTORS:
        sections, energies = [], dict(elastic_j=0., hardening_j=0., dissipation_j=0.)
        for g, x in enumerate(stations):
            M = PEAKS[case]*factor*(L-x)

            def trial(k):
                points = [section.point_trial(k, y, a, b) for y, a, b in zip(ys, p[g], q[g])]
                return -sum(area*y*z[3] for y, z in zip(ys, points)), points

            lo, hi = -1., 1.
            for _ in range(75):
                mid = (lo+hi)/2
                if trial(mid)[0] < M:
                    lo = mid
                else:
                    hi = mid
            k = (lo+hi)/2
            _, points = trial(k)
            p[g] = [z[1] for z in points]
            q[g] = [z[2] for z in points]
            sections.append(dict(x_m=x, moment_nm=M, curvature_per_m=k, points=points,
                                 yielded=any(z[2] > 1e-12 for z in points)))
            energies['elastic_j'] += h/2*sum(area*z[3]**2/(2*E) for z in points)
            energies['hardening_j'] += h/2*sum(area*H*z[2]**2/2 for z in points)
            energies['dissipation_j'] += h/2*sum(area*Y*z[2] for z in points)
        energies['internal_work_j'] = sum(energies.values())
        # Integrate k(s)=a+b*s independently of the Hermite implementation.
        nodes = [[0., 0., 0.]]
        coefficients = []
        for e in range(n):
            k0, k1 = [sections[2*e+j]['curvature_per_m'] for j in range(2)]
            slope = (k1-k0)/(h/math.sqrt(3))
            intercept = (k0+k1)/2-slope*h/2
            coefficients.append((intercept, slope))
            v, theta = nodes[-1][1:]
            nodes.append([0., v+theta*h+intercept*h*h/2+slope*h**3/6,
                          theta+intercept*h+slope*h*h/2])
        samples = []
        for x in SAMPLE_X:
            e = min(n-1, int(x/h))
            s = x-e*h
            a, b = coefficients[e]
            v, theta = nodes[e][1:]
            samples.append([0., v+theta*s+a*s*s/2+b*s**3/6,
                            theta+a*s+b*s*s/2, a+b*s])
        frames.append(dict(factor=factor, sections=sections, nodes=nodes, samples=samples, **energies))
    return frames


def continuum_section(k, peak):
    """Closed integrals through the entire rectangle, per unit beam length."""
    c = D/2
    a = min(c, Y/(E*peak)) if peak else c
    aa = E*k-E*E*peak/(E+H)
    cc = E*Y/(E+H)
    elastic = B/E*((E*k)**2*a**3/3+aa*aa*(c**3-a**3)/3
                   +aa*cc*(c*c-a*a)+cc*cc*(c-a))
    plastic_integral = (E*peak*(c*c-a*a)/2-Y*(c-a))/(E+H)
    square_integral = ((E*peak)**2*(c**3-a**3)/3-E*peak*Y*(c*c-a*a)
                       +Y*Y*(c-a))/(E+H)**2
    return elastic, B*H*square_integral, 2*B*Y*plastic_integral


def continuous(case, cells):
    h = L/cells
    xs = [i*h for i in range(cells+1)]
    maximum = [0.]*(cells+1)
    frames = []
    for phase, factor in enumerate(FACTORS):
        values, ks = [], []
        for i, x in enumerate(xs):
            M = PEAKS[case]*factor*(L-x)
            if phase <= 3:
                k = section.invert_continuous(M) if M else 0.
                maximum[i] = k
            else:
                k = maximum[i]+(M-PEAKS[case]*(L-x))/(E*I)
            ks.append(k)
            # This path must unload elastically everywhere; check its limiting
            # fiber stresses, including the boundary of the plastic core.
            c = D/2
            a = min(c, Y/(E*maximum[i])) if maximum[i] else c
            for y in [0., a, c]:
                p = max(E*maximum[i]*y-Y, 0)/(E+H)
                assert abs(E*(k*y-p)) <= Y+H*p+1e-6
            values.append(continuum_section(k, maximum[i]))
        theta = weighted_k = 0.
        integrals = [0., 0., 0.]
        samples = [[0., 0., 0., ks[0]]]
        for i in range(2, cells+1, 2):
            theta += h/3*(ks[i-2]+4*ks[i-1]+ks[i])
            weighted_k += h/3*(xs[i-2]*ks[i-2]+4*xs[i-1]*ks[i-1]+xs[i]*ks[i])
            for j in range(3):
                integrals[j] += h/3*(values[i-2][j]+4*values[i-1][j]+values[i][j])
            if i % (cells//16) == 0:
                samples.append([0., xs[i]*theta-weighted_k, theta, ks[i]])
        frames.append(dict(factor=factor, samples=samples, elastic_j=integrals[0],
                           hardening_j=integrals[1], dissipation_j=integrals[2],
                           internal_work_j=sum(integrals)))
    return frames


def onset_moment(fibers=None):
    if fibers is None:
        return Y*I/(D/2)
    ys = [D*((i+.5)/fibers-.5) for i in range(fibers)]
    discrete_i = sum(B*D/fibers*y*y for y in ys)
    return Y*discrete_i/max(abs(y) for y in ys)


def yield_front(force, fibers=None):
    return max(0., L-onset_moment(fibers)/force) if force else 0.
