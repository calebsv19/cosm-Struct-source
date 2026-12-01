"""Independent elastic energy second variation and beam-column references.

No native operators, tangent, spectrum or solver are imported. The straight-state
energy uses the reference bending length and the axially shortened chord length.
Positive definiteness uses unscaled Cholesky; critical loads use scalar bisection.
"""
import math

L, B, D, E, Q = 2., .05, .02, 2e11, .01
A = B * D
I = B * D**3 / 12


def inertia(fibers):
    return sum(B * D / fibers * (D * ((f + .5) / fibers - .5))**2
               for f in range(fibers))


def euler(support):
    return math.pi**2 * E * I / L**2 * (.25 if support == 'cantilever' else 1)


def matrix(n, fibers, support, compression):
    """Hessian of EA*extension²/(2h) + local bending energy at straight state.

    For dv=v_b-v_a, phi=dv/l, the quadratic bending energy is
    2EI/h*(theta_a²+theta_a*theta_b+theta_b²-3phi*(theta_a+theta_b)+3phi²).
    Axial prestress adds -P*dv²/(2l). This is derived independently from
    the energy, not from production derivative assembly.
    """
    h = L/n
    length = h * (1-compression/(E*A))
    ei = E * inertia(fibers)
    K = [[0.] * (3*(n+1)) for _ in range(3*(n+1))]
    for e in range(n):
        a, b = 3*e, 3*(e+1)
        for i, si in [(a, -1), (b, 1)]:
            for j, sj in [(a, -1), (b, 1)]:
                K[i][j] += si*sj*E*A/h
        for i, si in [(a+1, -1), (b+1, 1)]:
            for j, sj in [(a+1, -1), (b+1, 1)]:
                K[i][j] += si*sj*(12*ei/(h*length**2)-compression/length)
            for j in [a+2, b+2]:
                K[i][j] += -si*6*ei/(h*length)
                K[j][i] += -si*6*ei/(h*length)
        for i in [a+2, b+2]:
            for j in [a+2, b+2]:
                K[i][j] += (4 if i == j else 2)*ei/h
    return K


def free_indices(n, support):
    fixed = {0, 1, 2} if support == 'cantilever' else {0, 1, 3*n+1}
    return [i for i in range(3*(n+1)) if i not in fixed]


def reduced(K, indices):
    return [[K[i][j] for j in indices] for i in indices]


def positive(K):
    a = [r.copy() for r in K]
    for i in range(len(a)):
        for j in range(i+1):
            v = a[i][j] - sum(a[i][k]*a[j][k] for k in range(j))
            if i == j:
                if v <= 0:
                    return False
                a[i][i] = math.sqrt(v)
            else:
                a[i][j] = v/a[j][j]
    return True


def critical(n, fibers, support):
    free = free_indices(n, support)
    lo, hi = 0., 2*euler(support)
    for _ in range(60):
        p = (lo+hi)/2
        if positive(reduced(matrix(n, fibers, support, p), free)):
            lo = p
        else:
            hi = p
    return (lo+hi)/2


def solve(K, rhs):
    # Partial-pivot Gaussian elimination, distinct from native scaled Cholesky.
    a = [row.copy()+[v] for row, v in zip(K, rhs)]
    for j in range(len(a)):
        pivot = max(range(j, len(a)), key=lambda i: abs(a[i][j]))
        a[j], a[pivot] = a[pivot], a[j]
        assert abs(a[j][j]) > 1e-15
        for i in range(j+1, len(a)):
            ratio = a[i][j]/a[j][j]
            for k in range(j+1, len(a)+1):
                a[i][k] -= ratio*a[j][k]
            a[i][j] = 0.
    x = [0.]*len(a)
    for i in reversed(range(len(a))):
        x[i] = (a[i][-1]-sum(a[i][j]*x[j] for j in range(i+1, len(a))))/a[i][i]
    return x


def response(n, fibers, support, P):
    K = matrix(n, fibers, support, P)
    indices = free_indices(n, support)
    loaded = 3*(n if support == 'cantilever' else n//2)+1
    rhs = [Q if i == loaded else 0. for i in indices]
    values = solve(reduced(K, indices), rhs)
    u = [0.] * (3*(n+1))
    for i, value in zip(indices, values):
        u[i] = value if i % 3 else -P*(L*i/(3*n))/(E*A)
    return u


def continuum(support, P):
    """Loaded-point displacement and governing rotation, inextensible EB limit.

    Tension is the analytic hyperbolic continuation of the compression formula.
    """
    length = L if support == 'cantilever' else L/2
    force = Q if support == 'cantilever' else Q/2
    if P == 0:
        return force*length**3/(3*E*I), force*length**2/(2*E*I)
    k = math.sqrt(abs(P)/(E*I))
    if P > 0:
        return force/P*(math.tan(k*length)/k-length), force/P*(1/math.cos(k*length)-1)
    return force/(-P)*(length-math.tanh(k*length)/k), force/(-P)*(1-1/math.cosh(k*length))


def mode_shape(n, support):
    return [(1-math.cos(math.pi*i/(2*n))) if support == 'cantilever'
            else math.sin(math.pi*i/n) for i in range(n+1)]
