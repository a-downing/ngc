"""Offline fixed-boundary jerk-phase experiment on exported junction blends."""
from concurrent.futures import ProcessPoolExecutor
import csv
from itertools import groupby
import os

import numpy as np
from scipy.interpolate import CubicSpline

from direct_splines import A, J, check, optimize


MODES = ("frozen", "varying", "coupled")


def probe(pieces, phases=4, mode="coupled"):
    length = np.array([float(p["length"]) for p in pieces])
    ids = np.repeat(np.arange(len(length)), phases)
    offsets = np.r_[0., length.cumsum()]
    curves = []
    for p in pieces:
        samples = np.concatenate((p["stations"], p["third"][:, None]), axis=1)
        curves.append(CubicSpline(np.linspace(0., 1., len(samples)), samples))

    def evaluate(s, u, b, j):
        # Evaluate each knot interval independently, retaining one-sided q'''.
        fields = np.empty((*s.shape, 3, 6), dtype=s.dtype)
        owner = np.searchsorted(offsets[1:-1], s.real)
        for i, curve in enumerate(curves):
            z = (s[owner == i] - offsets[i])/length[i]
            values = curve(z.real)
            if np.iscomplexobj(z):
                values = values + (1j*z.imag)[..., None, None]*curve(z.real, 1)
            fields[owner == i] = values
        tangent, curvature, third = np.moveaxis(fields, -2, 0)
        v, a, jerk = (x[..., None] for x in (u, b, j))
        acceleration = tangent*a + curvature*v**2
        coupled = tangent*jerk + 3*curvature*v*a + third*v**3

        # Preserve complex-step derivatives in the optimization.
        def norm(x):
            return np.sqrt((x*x).sum(-1))

        ratios = norm(acceleration)/A, norm(coupled)/J
        if mode == "varying":
            # Normal acceleration already lies within the acceleration ball.
            # Keep the geometric jerk cap pointwise instead of per interval.
            return (*ratios, norm(third)*u**3/J)
        return ratios

    def field(name):
        return np.array([float(p[name]) for p in pieces])

    cap = field("velocity_limit") if mode == "frozen" else np.minimum(
        field("programmed_velocity_limit"), field("static_velocity_limit"))
    h = field("duration")[ids]/phases
    v = field("entry_velocity")[ids]
    a = field("entry_acceleration")[ids]
    data = ids, length, cap[ids], np.full_like(h, A), np.full_like(h, J), h, v, a
    end = tuple(float(pieces[-1]["exit_" + k]) for k in ("velocity", "acceleration"))
    _, result, _ = optimize(data, evaluate, end)
    peak, violations = check(data, result, evaluate, samples=2049)
    if violations:
        raise ValueError("dense check failed")
    return h.sum(), result[0].sum(), peak


def measure(blend):
    row = dict(plan=blend[0]["plan"], piece=blend[0]["prepared_piece"],
               line=blend[0]["line"], spatial=sum(float(p["duration"]) for p in blend))
    for mode in MODES:
        # A smaller nonlinear problem can converge when the full one stalls.
        for phases in (4, 2, 3):
            try:
                _, duration, peak = probe(blend, phases, mode)
                if not np.isfinite([duration, peak]).all():
                    raise ValueError("nonfinite solution")
                row[mode] = duration
                row[mode + "_status"] = f"ok-{phases}"
                break
            except (RuntimeError, ValueError, AssertionError) as error:
                row[mode] = None
                row[mode + "_status"] = str(error) or "failed validation"
    return row


def report(pieces, singles, acc, jerk, axes, line=None, output=None):
    if (acc, jerk) != (A, J) or axes is None or np.any(axes < [A, J]):
        raise ValueError("probe requires the fixture path limits and nonbinding axis dynamics")
    blends = []
    for _, group in groupby(pieces, lambda p: (p["plan"], p["prepared_piece"])):
        blend = list(group)
        if blend[0]["prepared_kind"] != "junction_blend":
            continue
        if line is not None and int(blend[0]["line"]) != line:
            continue
        if max(float(p["programmed_velocity_limit"]) for p in blend) > min(blend[0]["axis_speed"]):
            raise ValueError("axis velocity may bind")
        blends.append(blend)
    if not blends:
        raise ValueError("no matching junction blends")
    if output is None:
        for blend in blends:
            row = measure(blend)
            print(f"Line {line}, prepared piece {row['piece']}, Spatial {row['spatial']*1000:.5f} ms")
            for mode in MODES:
                status = row[mode + "_status"]
                timing = "" if row[mode] is None else f"{row[mode]*1000:.5f} ms "
                print(f"{mode}: {timing}({status})")
        return

    workers = min(10, os.cpu_count() or 1, len(blends))
    with open(output, "x", newline="") as file, ProcessPoolExecutor(workers) as pool:
        rows = []
        for row in pool.map(measure, blends):
            if not rows:
                writer = csv.DictWriter(file, fieldnames=row)
                writer.writeheader()
            writer.writerow(row)
            file.flush()
            rows.append(row)
    summarize(rows)


def summarize(rows):
    print(f"{len(rows)} blends, {sum(r['spatial'] for r in rows):.6f} s Spatial")
    for mode in MODES:
        ok = [r for r in rows if r[mode] is not None]
        gains = [r["spatial"] - r[mode] for r in ok]
        print(f"{mode}: {len(ok)} solved, {sum(x > 1e-8 for x in gains)} faster, "
              f"{sum(max(x, 0.) for x in gains):.6f} s positive savings")
    paired = [r for r in rows if all(r[m] is not None for m in MODES)]
    print(f"{len(paired)} matched blends")
    for mode in ("spatial", *MODES):
        print(f"{mode}: {sum(r[mode] for r in paired):.6f} s")
