"""Offline shortest path over sampled (velocity, acceleration) states."""
import argparse
import csv
import json
import shutil
import tempfile
from dataclasses import dataclass
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.interpolate import CubicSpline

from blend_probe import geometry_evaluator
from direct_splines import A, J, optimize
from program_benchmark import cruise_phases, run

SPLITS = (.2, .35, .5, .65, .8)


def state(p, end):
    return tuple(float(p[end+"_"+key]) for key in ("velocity", "acceleration"))


def cap(p):
    return min(float(p["programmed_velocity_limit"]), float(p["static_velocity_limit"]))


def grid(left, right, size):
    # Nested grids for size 2^k+1. Retain Spatial on both coordinate axes
    # and concentrate additional speeds around it on short pieces.
    v, a = state(left, "exit")
    if not np.allclose([v, a], state(right, "entry"), rtol=0., atol=1e-8):
        raise ValueError("discontinuous input")
    limit = min(cap(left), cap(right))
    speeds = np.unique(np.r_[np.linspace(0., limit, size), v,
                             np.clip(v+limit*np.linspace(-.125, .125, size), 0., limit)])
    accelerations = np.unique(np.r_[np.linspace(-A, A, size), a])
    return np.array([(v, a)] + [(u, b) for u in speeds for b in accelerations
                              if (u, b) != (v, a)])


def two_phase(length, limit, left, right):
    # For switch fraction f, the speed integral determines the middle
    # acceleration m. Substituting in distance gives D = B*T + C*T^2.
    # Keep both positive roots, including the longer braking solution.
    src, dst = np.indices((len(left), len(right))).reshape(2, -1)
    v, a = left[src].T
    w, b = right[dst].T
    for f in SPLITS:
        linear = ((1+f)*v+(2-f)*w)/3
        quad = (f*a-(1-f)*b)/6
        disc = linear**2+4*length*quad
        root = np.sqrt(np.maximum(0., disc))
        for sign in (1, -1):
            denom = linear+sign*root
            use = (disc >= 0) & (denom > 0)
            if sign < 0:
                use &= (quad < 0) & (disc > 0)
            k = np.flatnonzero(use)
            t = 2*length/denom[k]
            m = 2*(w[k]-v[k])/t-f*a[k]-(1-f)*b[k]
            ok = ((abs(m) <= A+1e-9) & (abs(m-a[k]) <= J*f*t+1e-9)
                  & (abs(b[k]-m) <= J*(1-f)*t+1e-9))
            k, t, m = k[ok], t[ok], m[ok]
            mid = v[k]+f*t*(a[k]+m)/2
            good = (mid >= -1e-10) & (mid <= limit+1e-10)
            # Check interior speed extrema of both quadratic velocities.
            for start, end, speed, dt in ((a[k], m, v[k], f*t), (m, b[k], mid, (1-f)*t)):
                flip = start*end < 0
                peak = speed[flip] + dt[flip]*start[flip]**2/(2*(start[flip]-end[flip]))
                good[flip] &= (peak >= -1e-10) & (peak <= limit+1e-10)
            yield src[k[good]], dst[k[good]], t[good], f


def phases(v, a, w, b, t, f):
    m = 2*(w-v)/t-f*a-(1-f)*b
    h = f*t
    return np.array([[h, v, a, (m-a)/h],
                     [t-h, v+h*(a+m)/2, m, (b-m)/(t-h)]])


def line_edge(p, start, end):
    speed = cap(p)
    length = float(p["length"])
    if not any((*start, *end)):
        # Rest-to-rest S-curve, including triangular and no-cruise cases.
        ramp = A/J
        peak = ((length**2*J/4)**(1/3) if length < 2*A*ramp**2 else
                A*(np.sqrt(ramp**2+4*length/A)-ramp)/2)
        speed = min(speed, peak)
    request = dict(length=length, velocity_limit=speed, acceleration_limit=A, jerk_limit=J,
                   entry_velocity=start[0], entry_acceleration=start[1],
                   exit_velocity=end[0], exit_acceleration=end[1])
    seq = cruise_phases(request)
    if seq is None:
        # Roundoff at a zero-duration cruise.
        request["length"] += 1e-13
        seq = cruise_phases(request)
    if not seq:
        return None
    h, v, a = np.array(seq).T
    return np.column_stack((h, v, a, np.diff(np.r_[a, end[1]])/h))


def curve(p):
    fields = np.concatenate((p["stations"], p["third"][:, None]), axis=1)
    return CubicSpline(np.linspace(0., 1., len(fields)), fields)


def valid(p, spline, axes, start, end, edge, samples=2049):
    """Analytical scalar extrema and sampled one-sided physical limits."""
    h, v, a, j = edge.T
    if not np.isfinite(edge).all() or np.any(h <= 0):
        return False
    w = v+h*(a+h*j/2)
    b = a+h*j
    ds = h*(v+h*(a/2+h*j/6))
    length = float(p["length"])
    if (abs(ds.sum()-length) > 1e-8 or max(abs(edge[0, 1:3]-start)) > 1e-8
            or max(abs(w-np.r_[v[1:], end[0]])) > 1e-8
            or max(abs(b-np.r_[a[1:], end[1]])) > 1e-7):
        return False
    extrema = np.clip(np.divide(-a, j, out=np.zeros_like(a), where=j != 0), 0., h)
    speeds = np.r_[v, w, v+extrema*(a+extrema*j/2)]
    if (min(speeds) < -1e-9 or max(speeds) > cap(p)+1e-8
            or max(abs(np.r_[a, b])) > A+1e-7 or max(abs(j)) > J+1e-6):
        return False
    t = h[:, None]*np.linspace(0., 1., samples)
    v, a, j = v[:, None], a[:, None], j[:, None]
    s = (ds.cumsum()-ds)[:, None]+t*(v+t*(a/2+t*j/6))
    tangent, curvature, third = np.moveaxis(spline(np.clip(s/length, 0., 1.)), 2, 0)
    u = (v+t*(a+t*j/2))[..., None]
    f = (a+t*j)[..., None]
    return np.all(physical(tangent, curvature, third, u, f, j[..., None], axes, p))


@dataclass
class Layer:
    left: np.ndarray
    right: np.ndarray
    src: np.ndarray
    dst: np.ndarray
    time: np.ndarray
    split: np.ndarray
    special: list

    def edge(self, k):
        f = self.split[k]
        if f <= 0:
            return self.special[int(-f)]
        return phases(*self.left[self.src[k]], *self.right[self.dst[k]], self.time[k], f)


def physical(tangent, curvature, third, v, a, j, axes, piece):
    acceleration = tangent*a + curvature*v**2
    geometric = third*v**3
    coupled = tangent*j + 3*curvature*v*a + geometric
    geometric_ok = (not piece.get("geometric_cap")
                    or np.linalg.norm(geometric, axis=-1) <= J*(1+1e-7))
    return ((np.linalg.norm(acceleration, axis=-1) <= A*(1+1e-7))
            & (np.linalg.norm(coupled, axis=-1) <= J*(1+1e-7))
            & geometric_ok
            & np.all(abs(tangent*v) <= piece["axis_speed"]*(1+1e-7), axis=-1)
            & np.all(abs(acceleration) <= axes[:, 0]*(1+1e-7), axis=-1)
            & np.all(abs(coupled) <= axes[:, 1]*(1+1e-7), axis=-1))


def screen(p, spline, axes, left, right, t, f):
    # A subset of the final samples, including both sides of the switch.
    v, a = left.T
    w, b = right.T
    mid = 2*(w-v)/t-f*a-(1-f)*b
    length = float(p["length"])
    keep = np.ones(len(t), dtype=bool)
    for u, acc, dt, origin in ((v, a, f*t, 0.), (w, b, (f-1)*t, length)):
        jerk = (mid-acc)/dt
        for fraction in (0., 1., .5):
            i = np.flatnonzero(keep)
            if not len(i):
                return keep
            h = dt[i]*fraction
            s = origin+h*(u[i]+h*(acc[i]/2+h*jerk[i]/6))
            speed = u[i]+h*(acc[i]+h*jerk[i]/2)
            fields = np.moveaxis(spline(np.clip(s/length, 0., 1.)), 1, 0)
            keep[i] = physical(*fields, speed[:, None], (acc[i]+h*jerk[i])[:, None],
                               jerk[i, None], axes, p)
    return keep


def layer(p, left, right, axes, spline):
    # Index zero at each station is the original Spatial state.
    special = [p["phases"]]
    src, dst = [0], [0]
    if p["prepared_kind"] == "retained_line":
        for i, start in enumerate(left):
            for k, end in enumerate(right):
                edge = line_edge(p, start, end)
                if edge is not None:
                    special.append(edge)
                    src.append(i)
                    dst.append(k)
    parts = [(src, dst, [sum(e[:, 0]) for e in special], -np.arange(len(src)))]
    for i, k, duration, f in two_phase(float(p["length"]), cap(p), left, right):
        if len(i):
            use = screen(p, spline, axes, left[i], right[k], duration, f)
            parts.append((i[use], k[use], duration[use], np.full(use.sum(), f)))
    return Layer(left, right, *(np.concatenate(column) for column in zip(*parts)), special)


def shortest(layers):
    # Backward Bellman recursion. Parallel edges can have different jerk
    # switches. Keep the cheapest surviving choice for each source state.
    cost = np.zeros(1)
    choices = []
    for layer in reversed(layers):
        trial = layer.time + cost[layer.dst]
        cost = np.full(len(layer.left), np.inf)
        np.minimum.at(cost, layer.src, trial)
        index = np.flatnonzero(trial == cost[layer.src])
        choice = np.full(len(cost), -1, dtype=int)
        choice[layer.src[index]] = index
        choices.append(choice)
    if not np.isfinite(cost[0]):
        return None
    path = []
    node = 0
    for layer, choice in zip(layers, reversed(choices)):
        k = choice[node]
        path.append(k)
        node = layer.dst[k]
    return path


def solve(pieces, axes, size):
    nodes = [np.array([state(pieces[0], "entry")])]
    nodes.extend(grid(l, r, size) for l, r in zip(pieces, pieces[1:]))
    nodes.append(np.array([state(pieces[-1], "exit")]))
    curves = list(map(curve, pieces))
    layers = [layer(p, nodes[i], nodes[i+1], axes, curves[i]) for i, p in enumerate(pieces)]
    checked = {}
    # Lazy edge validation is exact on this finite graph. Removing invalid
    # edges cannot lower its minimum, so stop at the first valid shortest path.
    def verify(i, k):
        if (i, k) not in checked:
            l = layers[i]
            edge = l.edge(k)
            args = pieces[i], curves[i], axes, l.left[l.src[k]], l.right[l.dst[k]], edge
            checked[i, k] = valid(*args, samples=17) and valid(*args)
            if not checked[i, k]:
                l.time[k] = np.inf
        return checked[i, k]

    original = [verify(i, 0) for i in range(len(layers))]
    stats = dict(states=sum(map(len, nodes)), edges=sum(len(l.time) for l in layers),
                 spatial_rejected=original.count(False))
    while True:
        path = shortest(layers)
        if path is None:
            return None, stats
        accepted = [verify(i, k) for i, k in enumerate(path)]
        if all(accepted):
            return [l.edge(k) for l, k in zip(layers, path)], stats


def refine(pieces, axes, edges):
    ids = np.repeat(np.arange(len(pieces)), list(map(len, edges)))
    length = np.array([float(p["length"]) for p in pieces])
    h, v, a, _ = np.concatenate(edges).T
    data = (ids, length, np.array(list(map(cap, pieces)))[ids],
            np.full_like(h, A), np.full_like(h, J), h, v, a)
    end = state(pieces[-1], "exit")
    mode = "varying" if pieces[0].get("geometric_cap") else "coupled"
    _, (dt, u, b), _ = optimize(data, geometry_evaluator(pieces, mode), end)
    phases = np.column_stack((dt, u[:-1], b[:-1], np.diff(b)/dt))
    out = []
    start = state(pieces[0], "entry")
    for i, piece in enumerate(pieces):
        edge = phases[ids == i]
        last = np.count_nonzero(ids <= i)
        stop = (u[last], b[last])
        if not valid(piece, curve(piece), axes, start, stop, edge):
            raise ValueError("refined trajectory failed independent checks")
        start = stop
        out.append(edge)
    return out


def attach(pieces, path):
    phases = {}
    with open(path, newline="") as file:
        for row in csv.DictReader(file):
            key = (row["plan"], row["timing_piece"])
            phases.setdefault(key, []).append([float(row[f]) for f in
                                                ("duration", "velocity", "acceleration", "jerk")])
    for p in pieces:
        seq = np.array(phases[p["plan"], p["timing_piece"]])
        if abs(seq[:, 0].sum()-float(p["duration"])) > 1e-8:
            raise ValueError("Spatial phase duration mismatch")
        p["phases"] = seq


def duration(edges):
    return sum(e[:, 0].sum() for e in edges)


def benchmark(pieces, axes, sizes=(5, 9, 17)):
    results = []
    for size in sizes:
        start = perf_counter()
        edges, stats = solve(pieces, axes, size)
        elapsed = perf_counter()-start
        print(f"grid {size}: {stats}, search {elapsed:.3f} s", flush=True)
        row = dict(size=size, **stats, search_seconds=elapsed)
        results.append(row)
        if edges is None:
            print("  disconnected")
            continue
        row["graph_seconds"] = duration(edges)
        print(f"  graph {duration(edges):.9f} s", flush=True)
        try:
            candidate = refine(pieces, axes, edges)
            print(f"  refined {duration(candidate):.9f} s", flush=True)
            row["refined_seconds"] = duration(candidate)
            if duration(candidate) < duration(edges):
                edges = candidate
        except (AssertionError, RuntimeError, ValueError) as error:
            print(f"  refinement rejected: {error}", flush=True)
            row["refinement_error"] = str(error) or "failed consistency check"
        row["best_seconds"] = duration(edges)
        row["phases"] = [edge.tolist() for edge in edges]
    return results


def replay(pieces, axes, result):
    edges = [np.asarray(edge) for edge in result["phases"]]
    if len(edges) != len(pieces) or abs(duration(edges)-result["best_seconds"]) > 1e-8:
        raise ValueError("inconsistent saved trajectory")
    states = ([state(pieces[0], "entry")] + [edge[0, 1:3] for edge in edges[1:]]
              + [state(pieces[-1], "exit")])
    for i, (p, edge) in enumerate(zip(pieces, edges)):
        if not valid(p, curve(p), axes, states[i], states[i+1], edge, samples=8193):
            raise ValueError(f"dense replay failed at local piece {i}, grid {result['size']}")
    print(f"  grid {result['size']} replay passed, {duration(edges):.9f} s")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("program", type=Path)
    parser.add_argument("regions", nargs="*", help="zero-based timing piece ranges START:STOP")
    parser.add_argument("--sizes", type=int, nargs="+", default=[5, 9, 17])
    parser.add_argument("--build", type=Path, default=Path("build"))
    files = parser.add_mutually_exclusive_group()
    files.add_argument("--output", type=Path)
    files.add_argument("--replay", type=Path, help="check all saved candidates with denser sampling")
    parser.add_argument("--geometric-cap", action="store_true",
                        help="also limit the isolated geometric jerk term at each sample")
    args = parser.parse_args()
    if any(size < 3 for size in args.sizes):
        parser.error("use at least three grid points")
    if args.replay:
        if args.regions or args.geometric_cap:
            parser.error("replay reads regions and geometric caps from the file")
        saved = json.loads(args.replay.read_text())
        args.regions = list(saved)
    if not args.regions:
        parser.error("specify at least one region or a replay file")
    if args.output and args.output.exists():
        parser.error("use a new output filename")
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        for name in ("machine.toml", "tool_table.txt"):
            shutil.copy(name, work)
        shutil.copytree("autoload", work / "autoload")
        exe = args.build.resolve() / "ngc_simulation_diagnostic"
        pieces, _, acc, jerk, axes = run(exe, args.program.resolve(strict=True), work,
                                       "spatial", 128 if args.replay else 64)
        if (acc, jerk) != (A, J) or axes is None:
            raise ValueError("continuous motion with fixture limits A=10 and J=500 required")
        attach(pieces, work / "whole_phases.csv")
    report = {}
    for region in args.regions:
        first, stop = map(int, region.split(":"))
        if not 0 <= first < stop <= len(pieces) or pieces[first]["plan"] != pieces[stop-1]["plan"]:
            parser.error(f"{region} must lie in one continuous plan")
        part = pieces[first:stop]
        for p in part:
            p["geometric_cap"] = saved[region]["geometric_cap"] if args.replay else args.geometric_cap
        baseline = sum(float(p["duration"]) for p in part)
        print(f"Region {region}, whole-chain Spatial {baseline:.9f} s", flush=True)
        if args.replay:
            if abs(baseline-saved[region]["spatial_seconds"]) > 1e-8:
                raise ValueError("different Spatial baseline")
            for result in saved[region]["results"]:
                if "phases" in result:
                    replay(part, axes, result)
            continue
        report[region] = dict(spatial_seconds=baseline, geometric_cap=args.geometric_cap,
                              results=benchmark(part, axes, args.sizes))
    if args.output:
        with args.output.open("x") as file:
            json.dump(report, file, indent=2, allow_nan=False)


if __name__ == "__main__":
    main()
