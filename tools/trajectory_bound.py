"""Numerical lower bounds for rest-to-rest paths with piecewise scalar limits.

Run python -B tools/trajectory_bound.py after preparing the direct_splines
fixtures. Coupled geometric limits are relaxed. The grid constrains necessary
conditions on continuous motion, without imposing a trajectory interpolant.
"""
import numpy as np
from scipy.optimize import linprog
from scipy.sparse import diags, eye, vstack

from direct_splines import load
from straight_line_optimality import A, J, V, PROFILES, minimum_time


def bound(length, speed, acc, jerk, divisions):
    # Resolve the endpoint jerk ramps separately from the uniform grid.
    mesh = []
    for i, distance in enumerate(length):
        ramp = acc[i]**3/(6*jerk[i]**2)
        left = min(ramp, distance/3) if i == 0 else 0.
        right = min(ramp, distance/3) if i == len(length)-1 else 0.
        mesh.append(np.diff(np.unique(np.r_[0., np.linspace(left, distance-right, divisions+1), distance])))
    d = np.concatenate(mesh)
    v, a, j = (np.repeat(x, list(map(len, mesh))) for x in (speed, acc, jerk))
    n = len(d)
    # Variables are squared speed x, acceleration b at nodes, and cell time t.
    def caps(y):
        return np.r_[0., np.minimum(y[:-1], y[1:]), 0.]

    xmax = caps(v)**2
    bmax = caps(a)
    tmin = d/v
    for cell, node in [(0, 1), (-1, -2)]:
        # From rest, s <= J t^3/6. Also b <= sqrt(2 J v) whenever
        # accelerating (integrate backward until b=0). Integrating
        # d(v^1.5)/ds <= 1.5 sqrt(2 J) gives the endpoint speed bound.
        ramp_time = np.cbrt(6*d[cell]/j[cell])
        tmin[cell] = max(tmin[cell], ramp_time)
        xmax[node] = min(xmax[node], (.5*j[cell]*ramp_time**2)**2)

    low = np.r_[np.zeros(n+1), -bmax, tmin]
    high = np.r_[xmax, bmax, np.full(n, np.inf)]
    cost = np.r_[np.zeros(2*n+2), np.ones(n)]
    ident = eye(3*n+2, format="csr")
    x, b, t = ident[:n+1], ident[n+1:2*n+2], ident[2*n+2:]
    mean = diags(.5/d) @ (x[1:]-x[:-1])
    budget = diags(j) @ t
    # dx/ds = 2b. Total variation of b is at most J t. The sum of
    # distances from its spatial mean to both endpoints is bounded by
    # that same variation, equivalent to the four signed inequalities.
    rows = [mean, -mean]
    for delta in (b[1:]-b[:-1], 2*mean-b[1:]-b[:-1]):
        rows.extend([delta-budget, -delta-budget])
    rhs = [a, a, np.zeros(4*n)]

    # Mean x exceeds its endpoint average by at most J t d/4:
    # integrate b(s)*(1-2s/d), whose positive weight integrates to d/4.
    # Jensen gives t >= d/sqrt(mean x). Add supporting lines adaptively.
    upper = .5*(x[1:]+x[:-1]) + diags(j*d/4) @ t
    ref = xmax.copy()
    for i in range(n):
        ref[i+1] = min(ref[i+1], ref[i]+2*a[i]*d[i])
    for i in reversed(range(n)):
        ref[i] = min(ref[i], ref[i+1]+2*a[i]*d[i])
    point = .5*(ref[1:]+ref[:-1])
    # Rest at both ends gives integral(j dt) = integral(t j dt) = 0.
    # Thus distance = integral(j (t-T/4)(t-3T/4)/2 dt) <= max(J) T^3/32.
    best = np.cbrt(32*d.sum()/j.max())
    for _ in range(6):
        rows.append(-upper-diags(2*point**1.5/d) @ t)
        rhs.append(-3*point)
        matrix, limits = vstack(rows, format="csr"), np.concatenate(rhs)
        sol = linprog(cost, A_ub=matrix, b_ub=limits, bounds=np.column_stack((low, high)),
                      method="highs", options={"dual_feasibility_tolerance": 1e-9,
                                               "primal_feasibility_tolerance": 1e-9})
        if not sol.success:
            raise RuntimeError(sol.message)
        # Evaluate a dual lower bound, not the approximate primal minimum.
        # Rescale nonnegative multipliers so unbounded times have positive
        # reduced costs, then minimize the Lagrangian on the remaining box.
        weights = np.maximum(0., -sol.ineqlin.marginals)
        reduced = matrix.T @ weights
        factor = (1-1e-10)/max(1., -reduced[-n:].min())
        reduced = cost + factor*reduced
        assert reduced[-n:].min() >= 0
        dual = reduced @ np.where(reduced < 0, high, low) - factor*(weights @ limits)
        best = max(best, dual)
        if sol.fun-dual < 1e-7 and np.max(d/np.sqrt(upper @ sol.x)-sol.x[-n:]) < 1e-8:
            break
        point = upper @ sol.x
    return best


if __name__ == "__main__":
    for name, length in PROFILES.items():
        exact = minimum_time(length)
        lb = bound([length], [V], [A], [J], 1024)
        assert 0 < lb <= exact+1e-9
        print(f"{name:20} bound {lb:.7f}  exact {exact:.7f}")
    for shape in ("spline", "uneven"):
        for feed in ("constant", "variable"):
            name = f"{shape}-{feed}-16"
            ids, length, v, a, j, h, *_ = load(name)
            starts = np.searchsorted(ids, np.arange(len(length)))
            lb = bound(length, v[starts], a[starts], j[starts], 160)
            assert 0 < lb <= h.sum()+1e-9
            print(f"{name:20} bound {lb:.7f}  spatial {h.sum():.7f}  "
                  f"max saving {100*(1-lb/h.sum()):.3f}%")
