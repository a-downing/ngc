"""Compare rolling Simulation with whole-chain Spatial and a scalar time bound."""
import argparse
import csv
from itertools import groupby
import math
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
from time import perf_counter

import numpy as np

from trajectory_bound import ADAPTIVE_DIVISIONS, adaptive_bound, adaptive_grid, bound


def rest_time(distance, speed, acc, jerk):
    """Minimum rest-to-rest scalar S-curve time, including any cruise."""
    ramp = (2 * math.sqrt(speed / jerk) if speed * jerk <= acc**2
            else speed / acc + acc / jerk)
    if distance >= speed * ramp:
        return distance / speed + ramp
    if distance * jerk**2 <= 2 * acc**3:
        return (32 * distance / jerk)**(1/3)
    return acc / jerk + math.sqrt((acc / jerk)**2 + 4 * distance / acc)


def initial_velocity(samples, velocity, axes, acc, jerk):
    """Reconstruct PathTempo's initial station caps before correction passes."""
    tangent, curvature, third = np.moveaxis(samples, 2, 0)
    with np.errstate(divide="ignore"):
        return np.minimum.reduce([
            (velocity / np.where(abs(tangent) > 1e-15, abs(tangent), 0.)).min((1, 2)),
            np.sqrt((axes[:, 0] / abs(curvature)).min((1, 2))),
            np.cbrt((axes[:, 1] / abs(third)).min((1, 2))),
            np.sqrt(acc / np.linalg.norm(curvature, axis=2).max(1)),
            np.cbrt(jerk / np.linalg.norm(third, axis=2).max(1))])


def run(exe, program, work, mode, divisions=0):
    prefix = "whole" if divisions else "rolling"
    args = [exe, program, "86400", "50", "--smoother=velocity-targeted",
            f"--mode={mode}", f"--time-law-distribution={prefix}"]
    if divisions:
        args.extend(["--whole-chains", f"--geometry-divisions={divisions}"])
    result = subprocess.run(args, cwd=work, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, errors="replace")
    log = result.stdout
    final = re.search(r"^final status=Completed .*? planned=([\d.]+)s", log, re.M)
    if result.returncode or not final:
        raise RuntimeError(f"{prefix} simulation incomplete\n{log[-1600:]}")
    total = float(final[1])
    limits = re.search(r"^scalar_limits (\S+) (\S+)", log, re.M)
    if not limits:
        raise RuntimeError("rebuild ngc_simulation_diagnostic with benchmark support")
    acc, jerk = map(float, limits.groups())
    singles = [(kind, float(d), float(v), float(t)) for kind, d, v, t in
               re.findall(r"^single (\w+) (\S+) (\S+) (\S+)", log, re.M)]
    for kind, _, _, seconds in singles:
        if kind not in ("exact", "rapid", "fixed", "probe") or (kind == "probe" and seconds):
            raise ValueError(f"unsupported command {kind}")
    with (work / f"{prefix}_pieces.csv").open(newline="", errors="replace") as file:
        pieces = list(csv.DictReader(file))
    accounted = sum(float(p["duration"]) for p in pieces) + sum(s[-1] for s in singles)
    if not math.isclose(accounted, total, abs_tol=1e-6):
        raise ValueError(f"{prefix} duration mismatch {accounted} vs {total}")
    axes = None
    if divisions and pieces:
        axes = np.array(re.findall(r"^axis_limits (\S+) (\S+)", log, re.M), dtype=float)
        geometry = np.loadtxt(work / "whole_geometry.txt", ndmin=2)
        if axes.shape != (6, 2) or geometry.shape != (len(pieces)*(divisions+1), 18):
            raise ValueError("incomplete geometry export")
        geometry = geometry.reshape(len(pieces), divisions+1, 3, 6)
        if divisions % 16 == 0:
            velocity = np.array(re.findall(r"^axis_velocity (\S+)", log, re.M), dtype=float)
            caps = initial_velocity(geometry[:, ::divisions//16], velocity, axes, acc, jerk)
            for piece, cap in zip(pieces, caps):
                piece["initial_speed"] = cap
                piece["axis_speed"] = velocity
        for piece, samples in zip(pieces, geometry):
            piece["stations"] = samples[:, :2]
            piece["third"] = samples[:, 2]
    return pieces, singles, acc, jerk, axes


def profile(pieces):
    # A rolling cut can split a prepared piece. Compare the original feed profile.
    def key(p):
        return (p["prepared_piece"], p["prepared_kind"], p["programmed_velocity_limit"],
                p["static_velocity_limit"])
    return [(k, sum(float(p["length"]) for p in group))
            for k, group in groupby(pieces, key)]


def cruise_phases(piece):
    """Return (time, initial speed, initial acceleration) for a cruising line."""
    cap, acc, jerk = (float(piece[k + "_limit"]) for k in ("velocity", "acceleration", "jerk"))
    distance = float(piece["length"])
    ramps = [[], []]
    for end, sign in (("entry", 1), ("exit", -1)):
        v = float(piece[end + "_velocity"])
        a = sign * float(piece[end + "_acceleration"])
        # Maximize speed up to the cap. Ramp to peak acceleration, hold if
        # saturated, then use -J to reach zero acceleration at the cap.
        budget = jerk*(cap - v) + a*a/2
        peak = min(acc, math.sqrt(max(0., budget)))
        if peak < abs(a) - 1e-9 or v < min(0., a)**2/(2*jerk) - 1e-9:
            return None
        hold = max(0., (budget - acc**2)/(jerk*acc))
        for dt, j in (((peak-a)/jerk, jerk), (hold, 0.), (peak/jerk, -jerk)):
            if dt <= 0:
                continue
            if sign > 0:
                ramps[0].append((dt, v, a))
            distance -= dt*(v + dt*(a/2 + j*dt/6))
            v += dt*(a + j*dt/2)
            a += dt*j
            if sign < 0:
                ramps[1].append((dt, v, -a))
    if distance < 0:
        return None
    cruise = [(distance/cap, cap, 0.)] if distance else []
    return ramps[0] + cruise + ramps[1][::-1]


def cruise_time(piece):
    phases = cruise_phases(piece)
    return sum(h for h, _, _ in phases) if phases else None


def diagnose(chain, length, feed, acc, jerk, geometry, axes, gap):
    """Change one assumption at a time on the same adaptive mesh."""
    splits, stations = adaptive_grid(geometry[:, ::2], gap)
    distances = np.repeat(np.asarray(length)/splits, splits)
    starts = np.cumsum(splits) - splits
    initial = np.minimum(feed, [p["initial_speed"] for p in chain])
    velocity, acceleration, scalar_jerk = (
        np.array([float(p[field + "_limit"]) for p in chain])
        for field in ("velocity", "acceleration", "jerk"))
    if np.any(velocity > initial + 1e-7):
        raise ValueError("reconstructed initial cap below final speed limit")
    geometric = 0.
    print(f"G64 chain starting at line {chain[0]['line']}")
    print(f"Speed cuts: {sum(initial + 1e-8 < feed)} initial, "
          f"{sum(velocity < initial - 1e-8)} corrected")
    # Keep the best dual before any planner-specific limits are imposed.
    for stage, *limits in (
            ("original", feed, acc, jerk),
            ("acceleration envelope", feed, acc, jerk),
            ("jerk envelope", feed, acc, jerk),
            ("initial velocity", initial, acc, jerk),
            ("Spatial velocity", velocity, acc, jerk),
            ("Spatial acceleration", velocity, acceleration, jerk),
            ("Spatial jerk", velocity, acceleration, scalar_jerk)):
        value, times = bound(distances, *(np.repeat(x, splits) for x in limits),
                             1, stations, axes, return_times=True, path_limits=(acc[0], jerk[0]),
                             envelope=stage != "original",
                             jerk_envelope=stage not in ("original", "acceleration envelope"))
        if stage in ("original", "acceleration envelope", "jerk envelope"):
            geometric = max(geometric, value)
        if stage == "original":
            original = np.add.reduceat(times, starts)
        print(f"  {stage:24} {value:11.6f} s", flush=True)

    spatial = np.array([float(p["duration"]) for p in chain])
    print(f"  Whole Spatial            {spatial.sum():11.6f} s")
    # Local primal differences can be negative. Only global dual values are bounds.
    residual = spatial - original
    kinds = np.array([p["prepared_kind"] for p in chain])
    for kind in np.unique(kinds):
        print(f"  {kind:24} {residual[kinds == kind].sum():+11.6f} s original gap")
    for i in np.argsort(-residual)[:3]:
        print(f"  line {chain[i]['line']} piece {chain[i]['prepared_piece']} "
              f"{kinds[i]} {residual[i]:+.6f} s")
    checked = [(i, cruise_time(p)) for i, p in enumerate(chain) if kinds[i] == "retained_line"]
    checked = [(i, optimum) for i, optimum in checked if optimum is not None]
    if checked:
        losses = [spatial[i] - optimum for i, optimum in checked]
        print(f"  {len(checked)} cruising lines: original gap "
              f"{sum(residual[i] for i, _ in checked):.6f} s, "
              f"max absolute fixed-boundary error {max(map(abs, losses)):.3g} s")
    return geometric, len(stations)


def compare(rolling, whole, divisions, adaptive=False, diagnose_gap=False):
    pieces, singles, acc, jerk, axes = whole
    actual, commands, rolling_acc, rolling_jerk, _ = rolling
    if (rolling_acc, rolling_jerk) != (acc, jerk) or len(commands) != len(singles):
        raise ValueError("different limits or command counts")
    for x, y in zip(commands, singles):
        if x[:3] != y[:3] or not math.isclose(x[3], y[3], abs_tol=1e-8):
            raise ValueError(f"single command differs {x} vs {y}")
    for (k, d), (key, length) in zip(profile(actual), profile(pieces), strict=True):
        if k != key or not math.isclose(d, length, abs_tol=1e-10):
            raise ValueError(f"prepared path differs at {key}")

    lower = geometric = 0.
    chains = cells = 0
    geometric_seconds = 0.
    for _, group in groupby(pieces, lambda p: p["plan"]):
        chain = list(group)
        if any(abs(float(p[f"{end}_{field}"])) > 1e-8
               for p, end in [(chain[0], "entry"), (chain[-1], "exit")]
               for field in ("velocity", "acceleration")):
            raise ValueError("whole-chain plan has a moving boundary")
        d = [float(p["length"]) for p in chain]
        v = [min(float(p["programmed_velocity_limit"]), float(p["static_velocity_limit"]))
             for p in chain]
        args = d, v, [acc]*len(d), [jerk]*len(d), divisions
        scalar, times = bound(*args, return_times=True)
        scalar = max(rest_time(sum(d), max(v), acc, jerk), scalar)
        lower += scalar
        if axes is not None:
            stations = np.stack([p["stations"] for p in chain])
            start = perf_counter()
            if adaptive or diagnose_gap:
                reference = [float(p["duration"]) for p in chain]
                if diagnose_gap:
                    result, count = diagnose(chain, *args[:4], stations, axes, reference - times)
                else:
                    result, count = adaptive_bound(*args[:4], stations, axes, reference - times)
            else:
                result = bound(*args, stations, axes)
                count = len(chain)*divisions
            geometric_seconds += perf_counter() - start
            cells += count
            geometric += max(scalar, result)
        chains += 1

    def duration(rows):
        return sum(float(p["duration"]) for p in rows)

    rows = {"G64": (lower, duration(pieces), duration(actual))}
    for kind in ("rapid", "exact", "fixed"):
        moves = [(d, v, t) for k, d, v, t in singles if k == kind]
        seconds = sum(t for _, _, t in moves)
        minimum = seconds if kind == "fixed" else sum(rest_time(d, v, acc, jerk) for d, v, _ in moves)
        rows[kind] = minimum, seconds, seconds
    rows["total"] = tuple(map(sum, zip(*rows.values())))
    print(f"{chains} continuous chains, {sum(k == 'probe' for k, *_ in singles)} probes excluded")
    print("seconds       lower    whole Spatial     rolling")
    for kind, (lb, ref, production) in rows.items():
        if not 0 <= lb <= min(ref, production) + 1e-6:
            raise ValueError(f"inconsistent {kind} bound {lb} vs {ref}, {production}")
        print(f"{kind:8} {lb:11.6f} {ref:15.6f} {production:11.6f}")
    lb, _, production = rows["total"]
    if axes is not None:
        print(f"Continuous geometric lower bound: {geometric:.6f} s G64, "
              f"{lb - lower + geometric:.6f} s total")
        print(f"Geometric solve: {cells} final intervals, {geometric_seconds:.2f} s")
    if production:
        print(f"Scalar model savings ceiling: {100*max(0, 1-lb/production):.2f}%")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("program", type=Path)
    parser.add_argument("--build", type=Path, default=Path("build"))
    parser.add_argument("--mode", choices=["zero", "optimized", "spatial"], default="spatial")
    grid = parser.add_mutually_exclusive_group()
    grid.add_argument("--divisions", type=int, default=1)
    grid.add_argument("--adaptive", action="store_true", help="refine high-gap intervals selectively")
    grid.add_argument("--diagnose-gap", action="store_true",
                      help="compare successive relaxations on one adaptive grid")
    grid.add_argument("--reconstruct", type=Path, metavar="CSV",
                      help="audit G64 LP states before and after reachability cuts")
    grid.add_argument("--probe-line", type=int, help="optimize junction blends on this source line")
    grid.add_argument("--probe-blends", type=Path, metavar="CSV",
                      help="compare all junction blends and write a new results file")
    grid.add_argument("--probe-regions", type=Path, metavar="CSV",
                      help="optimize blends with adjacent retained lines and arcs")
    args = parser.parse_args()
    if not 1 <= args.divisions <= 1024:
        parser.error("divisions must be between 1 and 1024")
    exe = args.build.resolve() / "ngc_simulation_diagnostic"
    program = args.program.resolve(strict=True)
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        for name in ("machine.toml", "tool_table.txt"):
            shutil.copy(name, work)
        shutil.copytree("autoload", work / "autoload")
        if args.reconstruct:
            from reconstruct_bound import report
            whole = run(exe, program, work, "spatial", divisions=16)
            report(*whole, args.reconstruct)
            return
        if args.probe_line is not None or args.probe_blends or args.probe_regions:
            from blend_probe import report
            whole = run(exe, program, work, "spatial", divisions=64)
            report(*whole, args.probe_line, args.probe_blends or args.probe_regions,
                   regions=bool(args.probe_regions))
            return
        rolling = run(exe, program, work, args.mode)
        samples = ADAPTIVE_DIVISIONS if args.adaptive else args.divisions
        if args.diagnose_gap:
            samples = 16
        whole = run(exe, program, work, "spatial", divisions=samples)
        compare(rolling, whole, args.divisions, args.adaptive, args.diagnose_gap)


if __name__ == "__main__":
    main()
