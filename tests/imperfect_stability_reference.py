"""First-order imperfection response, derived from elastic energy.

This is a perturbation about a shortened perfect column, not an independent
nonlinear solver or a prediction of the imperfect member's ultimate strength.
"""
import frame_stability_reference as ref


def response(n, support, amplitude, P):
    K = ref.matrix(n, 16, support, P)
    y0 = [0.] * len(K)
    for i, shape in enumerate(ref.mode_shape(n, support)):
        y0[3*i+1] = amplitude * shape
    # Axial shortening rotates each initially crooked chord by eta*y0'/
    # (1-eta). Bending therefore sees w+eta*y0; prestress sees w+y0.
    # With eta=P/EA and shortened h*(1-eta), the first-order residual
    # reduces to K*w = P/h*G*y0 - eta*K*y0.
    rhs = [-P/(ref.E*ref.A)*sum(k*y for k, y in zip(row, y0))
           for row in K]
    for e in range(n):
        a, b = 3*e+1, 3*(e+1)+1
        force = P/(ref.L/n)*(y0[b]-y0[a])
        rhs[a] -= force
        rhs[b] += force
    free = ref.free_indices(n, support)
    values = ref.solve(ref.reduced(K, free), [rhs[i] for i in free])
    result = [0.] * len(K)
    for i, value in zip(free, values):
        result[i] = value if i % 3 else -P*(ref.L*i/(3*n))/(ref.E*ref.A)
    return result
