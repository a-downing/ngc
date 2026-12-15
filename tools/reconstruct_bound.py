"""Offline reconstruction of the continuous geometric LP's final primal."""
import csv
from itertools import groupby

import numpy as np
from scipy.interpolate import CubicSpline

from trajectory_bound import adaptive_grid, bound


def necessary(d, t, v0, v1, a0, a1, vmax, acc, j):
    """Necessary scalar tests independent of the interpolating polynomial."""
    dv, da = v1-v0, a1-a0
    # For z = 1-time/T, f = (1+jerk/J)/2 lies in [0,1]. The three
    # moments integral(z^k f dz) are fixed by acceleration, speed and distance.
    m = (1+da/(j*t))/2
    first = .25 + (dv-a0*t)/(2*j*t**2)
    second = 1/6 + (d-v0*t-a0*t**2/2)/(j*t**3)
    # For mass m the leftmost and rightmost unit-density blocks minimize
    # and maximize the first moment. At fixed first moment the minimum
    # second moment fills the interval centered at the centroid. Apply
    # the same inequality to 1-f for the maximum.
    def excess(mass, moment, square):
        # A quadratic (z-c)^2 is cheapest on the central interval of
        # length mass, even if we allow it to extend outside [0,1].
        c = np.clip(moment/np.maximum(mass, 1e-15), 0., 1.)
        return mass**3/12 - (square-2*c*moment+c*c*mass)

    bad_acc = abs(da) > j*t+1e-7
    bad_speed = (abs(dv-(a0+a1)*t/2) >
                 j*t**2/4-da**2/(4*j)+1e-8)
    error = np.maximum(excess(m, first, second), excess(1-m, .5-first, 1/3-second))
    bad_distance = error*j*t**3 > 1e-9

    # A lower bound on duration at fixed states. Skip forbidden open
    # intervals of the two quadratic velocity inequalities above.
    lower = np.maximum.reduce([d/vmax, abs(da)/j, abs(dv)/acc])
    for sign in (1, -1, 1):
        linear = sign*(a0+a1)
        residual = sign*dv-linear*lower/2-j*lower**2/4+da**2/(4*j)
        root = (np.sqrt(np.maximum(0., linear**2+da**2+4*j*sign*dv))-linear)/j
        lower = np.where(residual > 1e-8, root, lower)

    # Even maximum braking cannot prevent certain overshoots or avoid
    # covering a minimum distance. Use disjoint prefixes from both ends
    # inside the guaranteed duration. Longer durations cannot undo travel.
    cap_failure = np.zeros_like(t, dtype=bool)
    reversal = np.zeros_like(t, dtype=bool)
    travel = 0.
    for v, a in ((v0, a0), (v1, -a1)):
        h = np.clip(a/j, 0., lower)
        cap_failure |= v+a*h-j*h**2/2 > vmax+1e-8
        h = np.clip(-a/j, 0., lower)
        reversal |= v+a*h+j*h**2/2 < -1e-8
        h = np.minimum(lower/2, (a+np.sqrt(a*a+2*j*v))/j)
        travel += v*h+a*h**2/2-j*h**3/6
    return bad_acc, bad_speed, bad_distance, lower, cap_failure, reversal, travel > d+1e-9


def quintic(d, t, v0, v1, a0, a1, u):
    """Distance and time derivatives at normalized time u."""
    c1, c2 = v0*t, a0*t*t/2
    s, v, a = d-c1-c2, (v1-v0)*t-2*c2, (a1-a0)*t*t
    c3, c4, c5 = 10*s-4*v+a/2, -15*s+7*v-a, 6*s-3*v+a/2
    return (u*(c1+u*(c2+u*(c3+u*(c4+u*c5)))),
            (c1+u*(2*c2+u*(3*c3+u*(4*c4+u*5*c5))))/t,
            (2*c2+u*(6*c3+u*(12*c4+u*20*c5)))/t**2,
            (6*c3+u*(24*c4+u*60*c5))/t**3)


def audit(chain, splits, profile, axes, samples=129):
    d, t, x, b, nodes, cap, acc, jerk = (profile[k] for k in (
        "distance", "time", "squared_speed", "acceleration", "nodes",
        "speed_limit", "acceleration_limit", "jerk_limit"))
    v = np.sqrt(np.maximum(0., x))
    state = d, t, v[:-1], v[1:], b[:-1], b[1:]
    ba, bv, bd, lower, over, reverse, travel = necessary(*state, cap, acc, jerk)
    impossible = over | reverse | travel
    owner = np.repeat(np.arange(len(chain)), np.diff(nodes[np.r_[0, splits.cumsum()]]))
    length = np.array([float(p["length"]) for p in chain])
    if not np.allclose(np.bincount(owner, weights=d), length, rtol=1e-10, atol=1e-12):
        raise ValueError("LP grid does not match the prepared path")
    offset = np.r_[0., np.cumsum(d)[:-1]]
    offset -= offset[np.r_[0, np.flatnonzero(np.diff(owner))+1]][owner]
    # Interpolate within one timing piece only. Never smooth a one-sided
    # third derivative across the join between knot intervals.
    grid = np.linspace(0., 1., len(chain[0]["third"]))
    fields = np.stack([np.concatenate((p["stations"], p["third"][:, None]), axis=1)
                       for p in chain])
    coeff = CubicSpline(grid, fields, axis=1).c
    u = np.linspace(0., 1., samples)

    def sample(sl, duration):
        ids = owner[sl]
        s, speed, a, j = quintic(d[sl, None], duration[:, None],
                                 *(arg[sl, None] for arg in state[2:]), u)
        pos = np.clip((offset[sl, None]+s)/length[ids, None], 0., 1.)
        k = np.minimum((pos*(len(grid)-1)).astype(int), len(grid)-2)
        z = (pos-grid[k])[..., None, None]
        q = coeff[0, k, ids[:, None]]
        for part in coeff[1:]:
            q = q*z + part[k, ids[:, None]]
        tangent, curvature, third = np.moveaxis(q, 2, 0)
        w, f = speed[..., None], a[..., None]
        velocity = tangent*w
        acceleration = tangent*f + curvature*w**2
        coupled = tangent*j[..., None] + 3*curvature*w*f + third*w**3
        ratios = dict(speed=speed/cap[sl, None], acceleration=abs(a)/acc[sl, None],
                      jerk=abs(j)/jerk[sl, None],
                      coupled_acceleration=np.linalg.norm(acceleration, axis=2)/acc[sl, None],
                      coupled_jerk=np.linalg.norm(coupled, axis=2)/jerk[sl, None],
                      axis_speed=np.max(abs(velocity)/chain[0]["axis_speed"], axis=2),
                      axis_acceleration=np.max(abs(acceleration)/axes[:, 0], axis=2),
                      axis_jerk=np.max(abs(coupled)/axes[:, 1], axis=2))
        maxima = {key: value.max(axis=1) for key, value in ratios.items()}
        return speed.min(axis=1), maxima, u[ratios["coupled_jerk"].argmax(axis=1)]

    # Search only for examples of longer feasible quintics. Feasibility
    # need not be monotone in time with fixed nonzero boundary states.
    for start in range(0, len(d), 128):
        sl = np.arange(start, min(start+128, len(d)))
        ids = owner[sl]
        minimum, maxima, peak_time = sample(sl, t[sl])
        candidate = np.full(len(sl), np.nan)
        pending = np.flatnonzero(~impossible[sl])
        for delta in np.r_[0., np.geomspace(1e-6, 1., 49)]:
            if not len(pending):
                break
            ix = sl[pending]
            duration = t[ix]*(1+delta)
            # Avoid evaluating geometry for trials already excluded by
            # the scalar tests. Keep the original samples for diagnostics.
            if delta == 0:
                valid = ~(ba[ix] | bv[ix] | bd[ix])
                valid &= (minimum[pending] >= -1e-8)
                valid &= np.maximum.reduce(list(maxima.values()))[pending] <= 1.00001
            else:
                tests = necessary(d[ix], duration, *(arg[ix] for arg in state[2:]),
                                  cap[ix], acc[ix], jerk[ix])
                valid = ~np.logical_or.reduce(tests[:3])
                if valid.any():
                    low, peaks, _ = sample(ix[valid], duration[valid])
                    valid[valid] = (low >= -1e-8) & (np.maximum.reduce(list(peaks.values())) <= 1.00001)
            candidate[pending[valid]] = duration[valid]
            pending = pending[~valid]
        for r, idx in enumerate(ids):
            i, p = start+r, chain[idx]
            row = dict(plan=p["plan"], cell=i, piece_index=idx, prepared_piece=p["prepared_piece"],
                       kind=p["prepared_kind"], line=p["line"], offset=offset[i], distance=d[i],
                       seconds=t[i], entry_v=v[i], exit_v=v[i+1], entry_a=b[i], exit_a=b[i+1],
                       speed_limit=cap[i], acceleration_limit=acc[i], jerk_limit=jerk[i],
                       minimum_time_bound=lower[i], impossible=bool(impossible[i]),
                       forced_overspeed=bool(over[i]), forced_reversal=bool(reverse[i]),
                       forced_overtravel=bool(travel[i]),
                       fixed_time_failure=("acceleration" if ba[i] else "velocity" if bv[i]
                                           else "distance" if bd[i] else ""),
                       reverse=bool(minimum[r] < -1e-8),
                       coupled_jerk_peak_fraction=peak_time[r],
                       sampled_seconds=candidate[r] if np.isfinite(candidate[r]) else "")
            row.update({key+"_ratio": values[r] for key, values in maxima.items()})
            yield row


def summarize(rows, chain):
    times = np.bincount([r["piece_index"] for r in rows], [r["seconds"] for r in rows])
    spatial = np.array([float(p["duration"]) for p in chain])
    failed = [r for r in rows if r["fixed_time_failure"]]
    print(f"  {len(rows)} cells, {len(failed)} fixed-time jerk failures, "
          f"{sum(r['impossible'] for r in rows)} excluded at every duration")
    for key in ("forced_overtravel", "forced_overspeed", "forced_reversal", "reverse"):
        print(f"  {key}: {sum(r[key] for r in rows)}")
    for key in rows[0]:
        if key.endswith("_ratio"):
            print(f"  {key}: {sum(r[key] > 1.00001 for r in rows)} sampled violations")
    repaired = [r["sampled_seconds"]-r["seconds"] for r in rows
                if r["sampled_seconds"] and r["sampled_seconds"] > r["seconds"]]
    print(f"  {len(repaired)} longer sampled quintics, total extra {sum(repaired):.6f} s")
    kinds = np.array([p["prepared_kind"] for p in chain])
    for kind in np.unique(kinds):
        mask = kinds == kind
        print(f"  {kind}: Spatial {spatial[mask].sum():.6f} s, "
              f"LP {times[mask].sum():.6f} s, difference {(spatial-times)[mask].sum():+.6f} s")
    for i in np.argsort(times-spatial)[:3]:
        print(f"  line {chain[i]['line']} piece {chain[i]['prepared_piece']}, "
              f"timing piece {i}: {spatial[i]-times[i]:+.6f} s")
    for row in rows:
        i = row["piece_index"]
        row["piece_spatial_seconds"] = spatial[i]
        row["piece_lp_seconds"] = times[i]
        row["piece_spatial_entry_v"] = chain[i]["entry_velocity"]
        row["piece_spatial_exit_v"] = chain[i]["exit_velocity"]


def report(pieces, singles, acc, jerk, axes, output):
    """Replay each rest-to-rest chain on the same mesh as --diagnose-gap."""
    if not pieces:
        raise ValueError("no continuous motion to reconstruct")
    with open(output, "x", newline="") as file:
        writer = None
        for plan, group in groupby(pieces, lambda p: p["plan"]):
            chain = list(group)
            if any(abs(float(p[f"{end}_{field}"])) > 1e-8
                   for p, end in [(chain[0], "entry"), (chain[-1], "exit")]
                   for field in ("velocity", "acceleration")):
                raise ValueError("expected rest-to-rest whole-chain timing")

            def field(name):
                return np.array([float(p[name]) for p in chain])

            length = field("length")
            cap = np.minimum(field("programmed_velocity_limit"), field("static_velocity_limit"))
            a, j = np.full_like(length, acc), np.full_like(length, jerk)
            _, coarse = bound(length, cap, a, j, 1, return_times=True)
            geometry = np.stack([p["stations"] for p in chain])
            splits, stations = adaptive_grid(geometry[:, ::2], field("duration")-coarse)
            print(f"G64 plan {plan}, whole Spatial {field('duration').sum():.6f} s", flush=True)
            for mode in ("jerk", "reachability"):
                dual, profile = bound(np.repeat(length/splits, splits),
                                      *(np.repeat(x, splits) for x in (cap, a, j)),
                                      1, stations, axes, jerk_envelope=True,
                                      reachability=mode == "reachability", return_profile=True)
                print(f"{mode}: dual {dual:.9f} s, primal {profile['time'].sum():.9f} s")
                rows = list(audit(chain, splits, profile, axes))
                summarize(rows, chain)
                if writer is None:
                    writer = csv.DictWriter(file, fieldnames=["mode", *rows[0]])
                    writer.writeheader()
                writer.writerows(dict(mode=mode, **row) for row in rows)
                file.flush()
