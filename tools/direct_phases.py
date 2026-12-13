"""Direct jerk-phase research prototype. Run with python -B tools/direct_phases.py."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
from dataclasses import dataclass
from time import perf_counter

import numpy as np
from numpy.polynomial import Polynomial
from scipy.optimize import minimize

from straight_line_optimality import A, J, V, PROFILES, minimum_time


@dataclass(frozen=True)
class Case:
    length: float
    speed: float = V
    curvature: float = 0.
    sharpness: float = 0.  # Signed d(curvature)/ds for a planar Euler spiral.


def initial(case):
    # Feasible scalar seed with intentionally suboptimal ramp lengths.
    t = min((case.length / (24*A))**0.5, (case.speed / (6*J))**0.5, A/J)
    hold = max(0., min((case.length / (0.6*J*t))**0.5, case.speed/(0.6*J*t)) - 2*t)
    acc = min(0.6*J*t, case.length / ((2*t+hold)*(t+hold)), case.speed/(t+hold))
    cruise = max(0., case.length / (acc*(t+hold)) - 2*t - hold)
    return np.array([t, hold, t, cruise, t, hold, t]), acc*np.array([1, 1, 0, 0, -1, -1])


def constraints(case, h, a, v, r):
    # Each row is one phase. Extra columns batch derivative evaluations.
    zero = np.zeros_like(h[:1])
    a, b = np.vstack((zero, a)), np.vstack((a, zero))
    v, w = np.vstack((zero, v)), np.vstack((v, zero))
    distance = h*(v+w)/2 + h*h*(a-b)/12
    speed_scale = min(case.speed, np.sqrt(case.length*A))
    eq = [(w-v-h*(a+b)/2)/speed_scale, (distance.sum(0, keepdims=True)-case.length)/case.length]
    # The inner Bezier control bounds velocity throughout a quadratic.
    # Endpoint controls are already fixed at zero by the rest conditions.
    control = (v + h*a/2)[1:-1]
    inequalities = [control/speed_scale, (case.speed-control)/speed_scale,
                    h*J/A + (a-b)/A, h*J/A - (a-b)/A]
    if case.curvature or case.sharpness:
        s = distance.cumsum(0) - distance
        for f in r:
            u = v + h*f*(a + f*(b-a)/2)
            acc = a + f*(b-a)
            pos = s + h*f*(v + h*f*(a/2 + f*(b-a)/6))
            k = case.curvature + case.sharpness*pos
            tangent = b-a - h*k*k*u**3
            normal = h*(3*k*u*acc + case.sharpness*u**3)
            inequalities.extend([1 - (acc**2 + (k*u*u)**2)/A**2,
                                 (h*J - np.sqrt(tangent**2 + normal**2 + 1e-24))/A])
    return np.vstack(eq + inequalities)


def extrema(case, h, inner):
    """Independently integrate and check stationary points over complete phases."""
    a = np.r_[0., inner, 0.]
    s = v = 0.
    worst = 0.
    sites = []
    for i, dt in enumerate(h):
        acc = Polynomial([a[i], a[i+1]-a[i]])
        jerk = (a[i+1]-a[i])/dt
        vel = v + acc.integ()*dt
        pos = s + vel.integ()*dt
        k = case.curvature + case.sharpness*pos
        accel2 = acc**2 + (k*vel**2)**2
        jerk2 = (jerk-k**2*vel**3)**2 + (3*k*vel*acc + case.sharpness*vel**3)**2
        worst = max(worst, abs(jerk)/J)
        for poly in [vel/case.speed, -vel/case.speed+1, accel2/A**2, jerk2/J**2]:
            for f in [0., 1., *poly.deriv().roots()]:
                if abs(f.imag) < 1e-8 and 0 <= f.real <= 1:
                    ratio = poly(f.real)
                    worst = max(worst, ratio)
                    if ratio > 1+1e-7:
                        sites.append(f.real)
        s, v = pos(1.), vel(1.)
    return worst, sites, abs(s-case.length), abs(v)


def solve(case, seed):
    h, a = seed
    n = len(h)
    speeds = np.cumsum(h*(np.r_[0., a]+np.r_[a, 0.])/2)[:-1]
    scale = np.maximum(h, A/J)
    speed_scale = min(case.speed, np.sqrt(case.length*A))
    x = np.r_[h/scale, a/A, speeds/speed_scale]
    bounds = [(1e-8/t, None) for t in scale] + [(-1., 1.)]*(n-1) + [(0., case.speed/speed_scale)]*(n-1)
    grad = np.r_[scale, np.zeros(2*n-2)]/speed_scale*A
    nodes = {0., .5, 1.}
    iterations = 0
    for _ in range(6):
        def values(z):
            return constraints(case, z[:n]*scale[:, None], z[n:2*n-1]*A, z[2*n-1:]*speed_scale, nodes)

        def block(kind, idx):
            return dict(type=kind, fun=lambda z: values(z[:, None])[idx, 0],
                        jac=lambda z: values(z[:, None]+1e-24j*np.eye(len(z)))[idx].imag/1e-24)

        result = minimize(lambda z: grad @ z, x, jac=lambda z: grad, method="SLSQP",
                          bounds=bounds, options=dict(ftol=1e-9, maxiter=200),
                          constraints=[block("eq", slice(n+1)), block("ineq", slice(n+1, None))])
        iterations += result.nit
        x = result.x
        h, a = x[:n]*scale, x[n:2*n-1]*A
        worst, sites, distance_error, speed_error = extrema(case, h, a)
        if not sites:
            if result.success and worst <= 1+1e-7 and max(distance_error, speed_error) < 1e-8:
                return h.sum(), iterations
            break
        nodes.update(sites)
    raise RuntimeError((result.message, iterations, h.sum(), worst, distance_error, speed_error))


def spatial_seed():
    """Run the existing selective probe on its 32 quarter-circle fixture."""
    root = Path(__file__).resolve().parents[1] / "build/path_tempo/active"
    probe = root / ("probe.exe" if os.name == "nt" else "probe")
    with tempfile.TemporaryDirectory() as folder:
        subprocess.run([probe, "-m", "optimized", "-u", "inch", "-a", str(A),
                        "-j", str(J), "-v", "1", root / "circle.txt"],
                       cwd=folder, env=dict(os.environ, PROBE_MODE="39"),
                       check=True, capture_output=True)
        rows = (Path(folder) / "trajectory.txt").read_text().splitlines()
    # Merge the cruise split at source boundaries into one phase.
    dt, _, _, half_acc, cubic = np.array([
        list(map(float.fromhex, row.split()[1:])) for row in rows
    ]).T
    if len(dt) < 7 or np.any(cubic[3:-3]) or np.any(half_acc[3:-3]):
        raise ValueError("Expected three ramps at each end and constant cruise")
    return np.r_[dt[:3], dt[3:-3].sum(), dt[-3:]], 2*np.r_[half_acc[1:4], half_acc[-3:]]


def report(name, case, seed):
    start = perf_counter()
    duration, steps = solve(case, seed)
    elapsed = 1000*(perf_counter()-start)
    print(f"{name:12} {duration:.10f} s  {steps:3} iterations  {elapsed:.2f} ms")
    return duration


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spatial", action="store_true",
                        help="Also seed from path_tempo_experiment.py --active --extra probe")
    args = parser.parse_args()
    cases = {name: Case(length) for name, length in PROFILES.items()}
    cases.update(circle=Case(8*np.pi, 1.5, 2), spiral=Case(2., 1.5, -3, 3))
    for name, case in cases.items():
        duration = report(name, case, initial(case))
        if name in PROFILES and abs(duration-minimum_time(case.length)) > 1e-8:
            raise RuntimeError(f"{name} missed straight-line optimum")
    if args.spatial:
        seed = spatial_seed()
        print(f"Spatial circle seed {seed[0].sum():.10f} s (probe time excluded)")
        report("circle warm", cases["circle"], seed)
