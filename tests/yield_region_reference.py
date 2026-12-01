"""Independent variable-mesh section inversion; original continuum is unchanged."""
import math
from nonuniform_bending_reference import L,B,D,E,Y,H,FACTORS,SAMPLE_X,PEAKS
import frame_resolution_reference as section

def lobatto():
    # Independently construct each four-point rule analytically and merge
    # shared endpoints; production uses fixed high-precision constants.
    values={}
    boundaries=[-1.,-.75,-.5,.5,.75,1.]
    for a,b in zip(boundaries,boundaries[1:]):
        for t,w in [(-1.,1/6),(-1/math.sqrt(5),5/6),(1/math.sqrt(5),5/6),(1.,1/6)]:
            x=a if t==-1 else b if t==1 else (a+b)/2+(b-a)*t/2
            values[x]=values.get(x,0)+w*(b-a)/2
    xs=sorted(values)
    return xs,[values[x] for x in xs]

def discrete(grid, rule, case, factors=FACTORS, fibers=16):
    n = len(grid)-1
    xs, ws = lobatto() if rule == 'composite_lobatto16' else ([2*(i+.5)/fibers-1 for i in range(fibers)],[2/fibers]*fibers)
    ys, areas = [D*x/2 for x in xs], [B*D*w/2 for w in ws]
    stations = [grid[e]+(grid[e+1]-grid[e])*(.5+s/math.sqrt(12)) for e in range(n) for s in [-1,1]]
    p = [[0.]*fibers for _ in stations]
    q = [[0.]*fibers for _ in stations]
    frames = []
    for factor in factors:
        sections, energies = [], dict(elastic_j=0., hardening_j=0., dissipation_j=0.)
        for g, x in enumerate(stations):
            h=grid[g//2+1]-grid[g//2]
            M = PEAKS[case]*factor*(L-x)

            def trial(k):
                points = [section.point_trial(k, y, a, b) for y, a, b in zip(ys, p[g], q[g])]
                return -sum(area*y*z[3] for area, y, z in zip(areas, ys, points)), points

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
                                 yielded=any(z[2] > 1e-12 for area, z in zip(areas, points))))
            energies['elastic_j'] += h/2*sum(area*z[3]**2/(2*E) for area, z in zip(areas, points))
            energies['hardening_j'] += h/2*sum(area*H*z[2]**2/2 for area, z in zip(areas, points))
            energies['dissipation_j'] += h/2*sum(area*Y*z[2] for area, z in zip(areas, points))
        energies['internal_work_j'] = sum(energies.values())
        # Integrate k(s)=a+b*s independently of the Hermite implementation.
        nodes = [[0., 0., 0.]]
        coefficients = []
        for e in range(n):
            h=grid[e+1]-grid[e]
            k0, k1 = [sections[2*e+j]['curvature_per_m'] for j in range(2)]
            slope = (k1-k0)/(h/math.sqrt(3))
            intercept = (k0+k1)/2-slope*h/2
            coefficients.append((intercept, slope))
            v, theta = nodes[-1][1:]
            nodes.append([0., v+theta*h+intercept*h*h/2+slope*h**3/6,
                          theta+intercept*h+slope*h*h/2])
        samples = []
        for x in SAMPLE_X:
            e = min(n-1, next((i for i in range(n) if x < grid[i+1]),n-1))
            s = x-grid[e]
            a, b = coefficients[e]
            v, theta = nodes[e][1:]
            samples.append([0., v+theta*s+a*s*s/2+b*s**3/6,
                            theta+a*s+b*s*s/2, a+b*s])
        frames.append(dict(factor=factor, sections=sections, nodes=nodes, samples=samples, **energies))
    return frames

