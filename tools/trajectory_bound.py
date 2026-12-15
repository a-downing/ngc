"""Numerical lower bounds for rest-to-rest paths with piecewise scalar limits.

Run python -B tools/trajectory_bound.py after preparing the direct_splines
fixtures. Geometry is optional. The grid constrains necessary
conditions on continuous motion, without imposing a trajectory interpolant.
"""
import numpy as np
from scipy.optimize import linprog
from scipy.sparse import csr_matrix, diags, eye, vstack


def geometric_cuts(solution, stations, nodes, x, b, t, acc, jerk, axes):
    """Separate violated acceleration balls and integrated jerk cones."""
    # Keep both one-sided values at joins. No interpolation across knots.
    left, right = stations[:, :-1], stations[:, 1:]
    start, end = nodes[:-1], nodes[1:]
    count = len(start)
    elapsed = csr_matrix((np.ones(t.shape[0]), np.arange(t.shape[0]), nodes),
                         shape=(count, t.shape[0])) @ t

    def acceleration(samples, index):
        tangent, curvature = samples.reshape(count, 2, -1).transpose(1, 0, 2)
        return [diags(k) @ x[index] + diags(u) @ b[index]
                for u, k in zip(tangent.T, curvature.T)]

    first = acceleration(left, start)
    last = acceleration(right, end)
    delta = [y - z for y, z in zip(last, first)]
    for maps, limit, axis, time in ((first, acc, axes[:, 0], None),
                                    (last, acc, axes[:, 0], None),
                                    (delta, jerk, axes[:, 1], elapsed)):
        values = np.column_stack([m @ solution for m in maps])
        budget = np.ones(count) if time is None else time @ solution
        norms = np.linalg.norm(values, axis=1)
        # Each projection along a fixed unit vector is a necessary inequality.
        bad = norms > limit * budget + 1e-8
        if bad.any():
            direction = values[bad] / norms[bad, None]
            projected = sum(diags(w) @ m[bad] for w, m in zip(direction.T, maps))
            if time is None:
                yield projected, limit[bad]
            else:
                yield projected - diags(limit[bad]) @ time[bad], np.zeros(bad.sum())
        for m, value, cap in zip(maps, values.T, axis):
            if not np.isfinite(cap):
                continue
            bad = np.abs(value) > cap * budget + 1e-8
            if bad.any():
                projected = diags(np.sign(value[bad])) @ m[bad]
                if time is None:
                    yield projected, np.full(bad.sum(), cap)
                else:
                    yield projected - cap * time[bad], np.zeros(bad.sum())


ADAPTIVE_DIVISIONS = 8


def adaptive_grid(geometry, gap):
    """Spend extra cells where whole-chain timing exceeds the coarse LP time."""
    size = len(gap)
    if geometry.shape[:2] != (size, ADAPTIVE_DIVISIONS + 1):
        raise ValueError("adaptive grid requires eight subdivisions per input piece")
    # The local time gap only ranks splits. It never constrains the LP.
    gap = np.maximum(0., gap)
    # Prioritize estimated time recovered per added cell, assuming O(h^2)
    # error. Doubling subdivisions quarters error and doubles the cost.
    levels = 2 ** np.arange(ADAPTIVE_DIVISIONS.bit_length() - 1)
    score = gap[:, None] / levels**3
    order = np.argsort(-score.ravel())
    owners, level = np.unravel_index(order, score.shape)
    cost = np.cumsum(levels[level])
    chosen = owners[(cost <= max(1, size//3)) & (score.ravel()[order] > 1e-9)]
    splits = 1 << np.bincount(chosen, minlength=size)
    piece = np.repeat(np.arange(size), splits)
    local = np.arange(len(piece)) - np.repeat(np.cumsum(splits)-splits, splits)
    indices = (local[:, None] + [0, 1]) * (ADAPTIVE_DIVISIONS // splits[piece, None])
    return splits, geometry[piece[:, None], indices]


def adaptive_bound(length, speed, acc, jerk, geometry, axes, gap):
    splits, stations = adaptive_grid(geometry, gap)
    refined = bound(np.repeat(np.asarray(length)/splits, splits),
                    *(np.repeat(values, splits) for values in (speed, acc, jerk)), 1, stations, axes)
    return refined, len(stations)


def acceleration_cut(solution, x, t, d, v, a):
    """Support the exact acceleration-only time envelope in squared endpoint speeds."""
    # At distance s, speed squared cannot exceed min(v^2, x0+2as, x1+2a(d-s)).
    # Integrating the reciprocal speed gives a convex function of x0, x1.
    # Stay off zero for finite derivatives, including at fixed rest endpoints.
    u = np.sqrt(np.maximum(x @ solution, 1e-10))
    left, right = u[:-1], u[1:]
    meet = np.clip((right**2 - left**2)/(4*a) + d/2, 0., d)
    peak = np.minimum(v, np.sqrt(left**2 + 2*a*meet))
    peak = np.minimum(peak, np.sqrt(right**2 + 2*a*(d-meet)))
    # If a trial endpoint lies above the opposite ramp, its ramp has zero length.
    low, high = np.minimum(left, peak), np.minimum(right, peak)
    cruise = np.maximum(0., d - (2*peak**2 - low**2 - high**2)/(2*a))
    time = (2*peak - low - high)/a + cruise/peak
    dl = (1/peak - 1/low)/(2*a)
    dr = (1/peak - 1/high)/(2*a)
    rhs = dl*left**2 + dr*right**2 - time
    bad = time > t @ solution + 1e-8
    if bad.any():
        yield (diags(dl[bad]) @ x[:-1][bad] + diags(dr[bad]) @ x[1:][bad] - t[bad],
               rhs[bad])


def jerk_cut(solution, x, b, t, d, v, a, j, tmin):
    """Support the distance lost to finite jerk at both ends of a cell."""
    # In time measured inward from either end, acceleration cannot exceed
    # min(A, B + J*s). Reverse B at the exit. Choose window lengths from
    # trial ramps to V with and without unwinding acceleration. Only cut selection
    # uses this trial. The inequality holds for any admissible lengths.
    speed = np.sqrt(np.maximum(x @ solution, 1e-10))
    u = np.stack((speed[:-1], speed[1:]))
    acc = b @ solution
    start = np.clip(np.stack((acc[:-1], -acc[1:])), -a, a)
    dv = np.maximum(0., v-u)
    ramp = (a-start)/j
    reach = (np.sqrt(start**2 + 2*j*dv)-start)/j
    reach = np.where(reach <= ramp, reach, (dv + 0.5*j*ramp**2)/a)
    peak = np.minimum(a, np.sqrt(j*dv + start**2/2))
    hold = np.maximum(0., dv - (a**2-start**2/2)/j)/a
    full = np.maximum(0., peak-start)/j + hold + peak/j
    # Use both supports. Each has fixed non-overlapping windows for
    # every feasible trajectory. The trial LP time is not a cell minimum.
    for duration, tail in ((reach, 0.), (full, peak/j)):
        h = duration * np.minimum(1., tmin/np.maximum(duration.sum(axis=0), 1e-15))
        r = np.minimum(h, tail)
        yield from ramp_cut(solution, x, b, t, d, v, a, j, u, ramp, h, r)


def ramp_cut(solution, x, b, t, d, v, a, j, u, ramp, h, r):
    # Add r/2 * (V - speed(h)) >= 0 to the distance integral. The
    # acceleration weight becomes w-s. Over the last r seconds it has
    # zero mean, so integrating by parts with jerk >= -J gives J*r³/12.
    # Earlier, use B+J*s until p and A afterwards. Tangent sqrt(x) from
    # above at u². The middle of the cell can cruise at V.
    w = h-r/2
    p = np.minimum(h-r, ramp)
    weight = p*(w-p/2)
    constant = (w*u/2 + j*p**2*(w/2-p/3)
                + a*((w-p)**2-(r/2)**2)/2 + j*r**3/12)
    slope = w/(2*u*v)
    rhs = ((constant-v*w).sum(axis=0)-d)/v
    row = (-t - diags(slope[0]) @ x[:-1] - diags(slope[1]) @ x[1:]
           - diags(weight[0]/v) @ b[:-1] + diags(weight[1]/v) @ b[1:])
    bad = row @ solution > rhs + 1e-8
    if bad.any():
        yield row[bad], rhs[bad]


def headroom_cuts(solution, x, b, v, a, j, tmin):
    """Reserve speed for acceleration that cannot unwind before the cap."""
    for speed2, inward in ((x[:-1], b[:-1]), (x[1:], -b[1:])):
        h = np.clip((inward @ solution)/j, 0., tmin)
        # For fixed h <= T, sqrt(x) + G <= V with G = B*h - J*h²/2.
        # When G > 0, V² - x >= (2V-G)*G. Use a constant lower bound
        # on the first factor. For G <= 0 the inequality is redundant.
        factor = 2*v - np.clip(a*h-j*h*h/2, 0., v)
        row = speed2 + diags(factor*h) @ inward
        rhs = v*v + factor*j*h*h/2
        bad = row @ solution > rhs + 1e-8
        if bad.any():
            yield row[bad], rhs[bad]


def bound(length, speed, acc, jerk, divisions, geometry=None, axes=None, *,
          return_times=False, path_limits=None, envelope=False, jerk_envelope=False,
          return_profile=False, reachability=False):
    # Resolve the endpoint jerk ramps separately from the uniform grid.
    mesh = []
    nodes = [0]
    for i, distance in enumerate(length):
        ramp = acc[i]**3/(6*jerk[i]**2)
        left = min(ramp, distance/3) if i == 0 else 0.
        right = min(ramp, distance/3) if i == len(length)-1 else 0.
        uniform = np.linspace(0., distance, divisions+1)
        # Avoid near-duplicate cells when an endpoint ramp lands on a grid node.
        extra = [s for s in (left, distance-right) if min(abs(uniform-s)) > 1e-12*distance]
        grid = np.sort(np.r_[uniform, extra])
        nodes.extend(nodes[-1] + np.searchsorted(grid, uniform[1:]))
        mesh.append(np.diff(grid))
    d = np.concatenate(mesh)
    v, a, j = (np.repeat(np.asarray(x, dtype=float), list(map(len, mesh))) for x in (speed, acc, jerk))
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
    if reachability:
        # b(s) <= (b0+b1+JT)/2 - J*abs(time - peak_time).
        # The spatial mean weights time by speed/d <= V/d, so the
        # smallest possible mean absolute offset is d/(4V). Apply
        # the same argument to -b. Tighten the last two mean rows.
        rhs[-1][2*n:] = np.tile(-j*d/(2*v), 2)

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
    active = np.ones(n, dtype=bool)
    if geometry is not None:
        # Frozen scalar planner caps do not reduce the machine's vector limits.
        vector_limits = (a[nodes[:-1]], j[nodes[:-1]])
        if path_limits is not None:
            vector_limits = tuple(np.full(len(nodes)-1, value) for value in path_limits)
    rounds = 8 if geometry is not None else 6
    if jerk_envelope and geometry is None:
        rounds = 16
    for _ in range(rounds):
        if active.any():
            slope = 2*point[active]**1.5/d[active]
            rows.append(-upper[active] - diags(slope) @ t[active])
            rhs.append(-3*point[active])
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
        cuts = 0
        if reachability:
            for row, limits in headroom_cuts(sol.x, x, b, v, a, j, tmin):
                rows.append(row)
                rhs.append(limits)
                cuts += len(limits)
        if envelope or jerk_envelope:
            for row, limits in acceleration_cut(sol.x, x, t, d, v, a):
                rows.append(row)
                rhs.append(limits)
                cuts += len(limits)
        if jerk_envelope:
            for row, limits in jerk_cut(sol.x, x, b, t, d, v, a, j, tmin):
                rows.append(row)
                rhs.append(limits)
                cuts += len(limits)
        if geometry is not None:
            for row, limits in geometric_cuts(sol.x, geometry, np.asarray(nodes), x, b, t,
                                               *vector_limits, axes):
                rows.append(row)
                rhs.append(limits)
                cuts += len(limits)
        point = upper @ sol.x
        active = d/np.sqrt(point) - sol.x[-n:] > 1e-9
        if not cuts and not active.any():
            break
    if return_profile:
        # Keep the extra endpoint cells and the final primal separate from
        # the best dual. The final iteration can still have pending cuts.
        return best, dict(distance=d, speed_limit=v, acceleration_limit=a,
                          jerk_limit=j, nodes=np.asarray(nodes), time=t @ sol.x,
                          squared_speed=x @ sol.x, acceleration=b @ sol.x)
    if return_times:
        return best, np.add.reduceat(sol.x[-n:], nodes[:-1:divisions])
    return best


if __name__ == "__main__":
    from direct_splines import load
    from straight_line_optimality import A, J, V, PROFILES, minimum_time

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
