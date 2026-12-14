"""Run after building the timing probe and generating --active --extra fixtures.
Use OPENBLAS_NUM_THREADS=1 for these small dense optimization problems.
"""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from scipy.integrate import cumulative_simpson
from scipy.optimize import minimize
from time import perf_counter
from direct_phases import A, J


def load(name):
    root = Path(__file__).resolve().parents[1] / "build/path_tempo"
    probe = root / "timing" / ("probe.exe" if os.name == "nt" else "probe")
    with tempfile.TemporaryDirectory() as folder:
        run = subprocess.run([probe, "-m", "optimized", "-u", "inch", "-a", str(A),
                              "-j", str(J), "-v", "1", root / "active" / (name+".txt")],
                             cwd=folder, env=dict(os.environ, PROBE_MODE="39", PIECE_TRACE="1"),
                             capture_output=True, text=True, check=True)
        rows = (Path(folder) / "trajectory.txt").read_text().splitlines()
    pieces = [line.split()[2:7] for line in run.stdout.splitlines() if line.startswith("piece ")]
    index, length, speed, acc, jerk = np.array(pieces, float).T
    ids, h, _, v, half, _ = np.array([
        [int(row.split()[0])-1, *map(float.fromhex, row.split()[1:])] for row in rows]).T
    ids = ids.astype(int)
    assert np.array_equal(index, np.unique(ids))
    return ids, length, speed[ids], acc[ids], jerk[ids], h, v, 2*half


def geometry(length, uneven):
    def derivatives(x):
        if not uneven:
            return 6*(x-.5)**2, 12*(x-.5), 12+0*x
        p, q, r = 12*x*x-3*x, 24*x-3, 24+0*x
        for knot, c in [(.25,-8),(.5,8),(.75,-8)]:
            d = np.where(x.real>knot, x-knot, 0)
            p += 3*c*d*d
            q += 6*c*d
            r += 6*c*(x.real>knot)
        return p, q, r

    grid = np.linspace(0,1,65537)
    arc = cumulative_simpson(np.sqrt(1+derivatives(grid)[0]**2+grid**2/4), x=grid, initial=0)
    assert abs(arc[-1]-length.sum()) < 1e-8

    def evaluate(s, u, b, j):
        x = np.interp(s.real, arc, grid)
        if np.iscomplexobj(s):
            x = x + 1j*s.imag/np.sqrt(1+derivatives(x)[0]**2+x*x/4)
        p, q, r = derivatives(x)
        g = np.sqrt(1+p*p+x*x/4)
        dg = (p*q+x/4)/g
        ddg = (q*q+p*r+.25-dg*dg)/g
        dx = u/g
        ddx = (b-dg*dx**2)/g
        dddx = (j-3*dg*dx*ddx-ddg*dx**3)/g
        peak_a = np.sqrt(ddx**2+(p*ddx+q*dx**2)**2+((x*ddx+dx**2)/2)**2)
        peak_j = np.sqrt(dddx**2+(p*dddx+3*q*dx*ddx+r*dx**3)**2+((x*dddx+3*dx*ddx)/2)**2)
        return peak_a/A, peak_j/J

    return evaluate


def interior(s, ids, length):
    # At a knot evaluate the one-sided jerk belonging to this piece.
    edges = np.r_[0., length.cumsum()]
    return np.clip(s.real, edges[ids,None]+1e-10, edges[ids+1,None]-1e-10) + (s-s.real)


def optimize(data, evaluate, end=(0., 0.), *, fixed=()):
    ids, length, speed, acc, jerk, h, v, a = data
    n = len(h)
    scale = np.maximum(h, A/J)
    starts = np.r_[0, np.flatnonzero(np.diff(ids))+1]
    x = np.r_[h/scale, v[1:], a[1:]/A]
    bounds = [(1e-8/t, None) for t in scale]
    bounds += [(0, cap) for cap in np.minimum(speed[1:], speed[:-1])]
    bounds += [(-cap/A, cap/A) for cap in np.minimum(acc[1:], acc[:-1])]

    for piece in fixed:
        phase = starts[piece]
        for index in (n + phase - 1, 2*n + phase - 2):
            bounds[index] = (x[index], x[index])

    def unpack(z):
        one = np.ones_like(z[:1])
        u = np.vstack((v[0]*one, z[n:2*n-1], end[0]*one))
        b = np.vstack((a[0]*one, z[2*n-1:]*A, end[1]*one))
        return z[:n]*scale[:, None], u, b

    # Omit only fixed endpoint controls.
    free = slice(int(abs(a[0]) < 1e-10), n-int(abs(end[1]) < 1e-10))

    def values(z):
        dt, u, b = unpack(z)
        da = np.diff(b, axis=0)
        ds = dt*((u[1:]+u[:-1])/2 - dt*da/12)
        control = (u[:-1] + dt*b[:-1]/2)[free]
        limits = [] if jerk is None else [(dt*jerk[:,None]+da)/A, (dt*jerk[:,None]-da)/A]
        if sites:
            i, f = zip(*sorted(sites))
            k = list(i)
            t = dt[k]*np.array(f)[:,None]
            j = da[k]/dt[k]
            pos = (ds.cumsum(0)-ds)[k]+t*(u[k]+t*(b[k]/2+j*t/6))
            ratios = evaluate(interior(pos, ids[k], length), u[k]+t*(b[k]+j*t/2), b[k]+j*t, j)
            limits.extend([0.9999-ratios[0], (0.9999-ratios[1])*dt[k]*J/A])
            limits.extend(1-ratio for ratio in ratios[2:])
        return np.vstack((np.diff(u, axis=0)-dt*(b[1:]+b[:-1])/2,
                          np.add.reduceat(ds, starts)/length[:, None]-1,
                          control, speed[free,None]-control, *limits))

    def block(kind, rows):
        return dict(type=kind, fun=lambda z: values(z[:,None])[rows,0],
                    jac=lambda z: values(z[:,None]+1e-24j*np.eye(len(z)))[rows].imag/1e-24)

    grad = np.r_[scale, np.zeros(2*n-2)] * A
    split = n+len(length)
    sites = {(i, f) for i in range(n) for f in (0., 1.)} if jerk is None else set()
    steps = 0
    for _ in range(15):
        result = minimize(lambda z: grad@z, x, jac=lambda z: grad, bounds=bounds, method="SLSQP",
                          constraints=[block("eq", slice(split)), block("ineq", slice(split,None))],
                          options=dict(ftol=1e-8 if jerk is None else 1e-9, maxiter=300))
        if not result.success:
            raise RuntimeError(result.message)
        steps += result.nit
        x = result.x
        phases = tuple(t[:,0] for t in unpack(x[:,None]))
        peak, violations = check(data, phases, evaluate)
        if not violations:
            return steps, phases, peak
        sites.update(violations)
    raise RuntimeError("Path constraints did not converge")


def check(data, phases, evaluate, samples=513):
    # Evaluate the exact cubic fixture derivatives from adaptive_mesh.spline_cases.
    ids, length, speed, acc, jerk = data[:5]
    h, v, a = phases
    j = np.diff(a)/h
    t = h[:,None]*np.linspace(0, 1, samples)
    b = a[:-1,None]+j[:,None]*t
    u = v[:-1,None]+(a[:-1,None]+b)*t/2
    s = t*(v[:-1,None]+t*(a[:-1,None]/2+j[:,None]*t/6))
    assert np.max(abs(u[:,-1]-v[1:])) < 1e-8
    assert np.max(abs(np.bincount(ids,s[:,-1])-length)) < 1e-8
    assert u.min() >= -1e-8 and np.max(u-speed[:,None]) < 1e-8
    assert np.max(abs(b)-acc[:,None]) < 1e-7
    assert jerk is None or np.max(abs(j)/jerk) <= 1+1e-7
    s += (s[:,-1].cumsum()-s[:,-1])[:,None]

    ratios = evaluate(interior(s, ids, length), u, b, j[:,None])
    sites = set()
    for field in ratios:
        for i in np.where(field.max(axis=1)>1+1e-7)[0]:
            sites.add((i, field[i].argmax()/(samples-1)))
    return max(field.max() for field in ratios), sites


def selective(data, evaluate, radius):
    ids, length, speed, acc, jerk, h, v, a = data
    phases = h.copy(), np.r_[v, 0], np.r_[a, 0]
    starts = np.searchsorted(ids, np.arange(len(length)+1))
    transitions = np.flatnonzero(abs(np.diff(speed[starts[:-1]])) > 1e-9)+1
    steps = 0
    for k in transitions:
        # Braking and acceleration need more distance on the faster side.
        if radius == "biased":
            before, after = (2, 1) if speed[starts[k]-1] > speed[starts[k]] else (1, 2)
        else:
            before = after = radius
        left, right = max(0, k-before), min(len(length), k+after)
        i, j = starts[left], starts[right]
        offset = length[:left].sum()
        local = (ids[i:j]-left, length[left:right],
                 *(x[i:j] for x in (speed, acc, jerk, *phases)))

        def shifted(s, u, b, q):
            return evaluate(s+offset, u, b, q)

        try:
            count, candidate, _ = optimize(local, shifted, (phases[1][j], phases[2][j]))
        except RuntimeError as error:
            print(f"Retaining original transition {k} ({error})")
            continue
        steps += count
        if candidate[0].sum() < phases[0][i:j].sum():
            for target, source in zip(phases, candidate):
                target[i:j] = source[:j-i]
    return steps, phases


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--physical", action="store_true", help="Compare scalar caps with coupled constraints alone")
    args = parser.parse_args()
    for shape in ("spline", "uneven"):
        for feed in ("constant", "variable"):
            name = f"{shape}-{feed}-16"
            data = load(name)
            h, v, a = data[-3:]
            evaluate = geometry(data[1], shape=="uneven")
            baseline = (h, np.r_[v,0], np.r_[a,0])
            assert not check(data, baseline, evaluate)[1]
            for radius in ((0, "physical") if args.physical else (0, 1, 2, "biased")):
                if radius == "physical":
                    # Tangential acceleration cannot exceed A, but scalar jerk
                    # may exceed J when curvature cancels part of it.
                    data = (*data[:3], np.full_like(h, A), None, phases[0], phases[1][:-1], phases[2][:-1])
                start = perf_counter()
                if radius and radius != "physical":
                    steps, phases = selective(data, evaluate, radius)
                else:
                    steps, phases, _ = optimize(data, evaluate)
                ms = 1000*(perf_counter()-start)
                peak, violations = check(data, phases, evaluate, samples=8193)
                if violations:
                    raise RuntimeError(f"Dense validation failed at {peak}")
                duration = phases[0].sum()
                print(f"{name:20} {radius or 'full'}  {100*(1-duration/h.sum()):.4f}% saved  "
                      f"peak {peak:.8f}  {steps} steps  {ms:.1f} ms")
