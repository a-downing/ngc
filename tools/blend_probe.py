"""Offline jerk-phase experiments on blends and adjacent retained sections."""
from bisect import bisect_right
from concurrent.futures import ProcessPoolExecutor
import csv
from itertools import groupby
import os

import numpy as np
from scipy.interpolate import CubicSpline

from direct_splines import A, J, check, optimize


MODES = ("frozen", "varying", "coupled")


def seed(piece, phases):
    if piece["prepared_kind"] == "retained_line":
        from program_benchmark import cruise_phases
        ramps = cruise_phases(piece)
        if ramps and min(h for h, _, _ in ramps) > 1e-8:
            return ramps
    return [(float(piece["duration"])/phases, float(piece["entry_velocity"]),
             float(piece["entry_acceleration"]))] * phases


def geometry_evaluator(pieces, mode):
    length = np.array([float(p["length"]) for p in pieces])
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

    return evaluate


def probe(pieces, phases=4, mode="coupled", *, fixed=()):
    length = np.array([float(p["length"]) for p in pieces])
    seeds = [seed(p, phases) for p in pieces]
    ids = np.repeat(np.arange(len(length)), list(map(len, seeds)))
    evaluate = geometry_evaluator(pieces, mode)

    def field(name):
        return np.array([float(p[name]) for p in pieces])

    cap = field("velocity_limit") if mode == "frozen" else np.minimum(
        field("programmed_velocity_limit"), field("static_velocity_limit"))
    h, v, a = np.concatenate(seeds).T
    original = field("duration").sum()
    data = ids, length, cap[ids], np.full_like(h, A), np.full_like(h, J), h, v, a
    end = tuple(float(pieces[-1]["exit_" + k]) for k in ("velocity", "acceleration"))
    _, result, _ = optimize(data, evaluate, end, fixed=fixed)
    # Verify the requested handoffs independently of the optimizer's indexing.
    for i in (0, *fixed):
        k = np.searchsorted(ids, i)
        if abs(result[1][k]-v[k]) > 1e-8 or abs(result[2][k]-a[k]) > 1e-8:
            raise ValueError("boundary state changed")
    peak, violations = check(data, result, evaluate, samples=2049)
    if violations:
        raise ValueError("dense check failed")
    return original, result[0].sum(), peak


REGION_MODES = ("fixed_frozen", "free_frozen", "fixed_coupled", "free_coupled", "free_varying")


def measure(blend, start=None):
    region = start is not None
    anchor = blend[1] if region else blend[0]
    row = dict(plan=anchor["plan"], piece=anchor["prepared_piece"], line=anchor["line"])
    if region:
        row.update(start=start, stop=start + len(blend))
    row["spatial"] = sum(float(p["duration"]) for p in blend)
    for name in REGION_MODES if region else MODES:
        boundary, _, mode = name.rpartition("_")
        fixed = (1, len(blend)-1) if boundary == "fixed" else ()
        # Compare regions with identical phase layouts in every mode.
        for phases in (2,) if region else (4, 2, 3):
            try:
                _, duration, peak = probe(blend, phases, mode, fixed=fixed)
                if not np.isfinite([duration, peak]).all():
                    raise ValueError("nonfinite solution")
                row[name] = duration
                row[name + "_status"] = "ok" if region else f"ok-{phases}"
                break
            except (RuntimeError, ValueError, AssertionError) as error:
                row[name] = None
                row[name + "_status"] = str(error) or "failed validation"
    return row


def measure_region(case):
    start, pieces = case
    return measure(pieces, start)


def regions_for(pieces):
    retained = {"retained_line", "retained_arc"}
    index = 0
    for (plan, _), group in groupby(pieces, lambda p: (p["plan"], p["prepared_piece"])):
        blend = list(group)
        left = index - 1
        index += len(blend)
        if blend[0]["prepared_kind"] != "junction_blend" or left < 0 or index == len(pieces):
            continue
        if all(p["plan"] == plan and p["prepared_kind"] in retained
               for p in (pieces[left], pieces[index])):
            yield left, pieces[left:index+1]


def report(pieces, singles, acc, jerk, axes, line=None, output=None, *, regions=False):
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

    cases = list(regions_for(pieces)) if regions else blends
    if regions:
        print(f"{len(cases)} eligible regions for {len(blends)} blends", flush=True)
        if not cases:
            raise ValueError("no junction blends between retained sections")
        for _, region in cases:
            if any(float(p["programmed_velocity_limit"]) > min(p["axis_speed"]) for p in region):
                raise ValueError("axis velocity may bind")
    workers = min(10, os.cpu_count() or 1, len(cases))
    with open(output, "x", newline="") as file, ProcessPoolExecutor(workers) as pool:
        rows = []
        for row in pool.map(measure_region if regions else measure, cases):
            if not rows:
                writer = csv.DictWriter(file, fieldnames=row)
                writer.writeheader()
            writer.writerow(row)
            file.flush()
            rows.append(row)
    if regions:
        summarize_regions(rows)
    else:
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


def disjoint(rows, mode="free_coupled"):
    # Weighted interval scheduling on half-open ranges of whole-run piece indices.
    ordered = sorted(rows, key=lambda r: r["stop"])
    ends = [r["stop"] for r in ordered]
    best = [0.]
    previous = []
    for i, row in enumerate(ordered):
        j = bisect_right(ends, row["start"], 0, i)
        gain = best[j] + row["spatial"] - row[mode]
        previous.append(j)
        best.append(max(best[-1], gain))
    selected = []
    i = len(ordered)
    while i:
        if best[i] > best[i-1]:
            selected.append(ordered[i-1])
            i = previous[i-1]
        else:
            i -= 1
    return selected[::-1]


def summarize_regions(rows):
    for mode in REGION_MODES:
        solved = [r for r in rows if r[mode] is not None]
        selected = disjoint(solved, mode)
        gain = sum(r["spatial"] - r[mode] for r in selected)
        print(f"{mode}: {len(solved)}/{len(rows)} solved, {len(selected)} disjoint, "
              f"{gain:.6f} s candidate savings")
    matched = [r for r in rows if all(r[m] is not None for m in REGION_MODES)]
    # For head-to-head comparisons select by geometry, independent of gains.
    selected = []
    for row in sorted(matched, key=lambda r: r["stop"]):
        if not selected or selected[-1]["stop"] <= row["start"]:
            selected.append(row)
    print(f"{len(matched)} matched, {len(selected)} disjoint by earliest finish")
    for mode in ("spatial", *REGION_MODES):
        gain = sum(max(0., r["spatial"] - r[mode]) for r in selected)
        print(f"{mode}: {sum(r[mode] for r in selected):.6f} s, {gain:.6f} s positive savings")
    faster = sum(r["free_coupled"] < r["fixed_coupled"] - 1e-8 for r in selected)
    print(f"Free boundary states improved {faster}/{len(selected)} coupled solves")
