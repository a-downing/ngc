"""Straight-line optimality oracle for path_tempo_experiment.py --optimality."""
import csv
from math import cbrt, isclose, sqrt
from random import Random
from statistics import median

V, A, J = 2., 10., 500.
PROFILES = {"short": 0.001, "medium": 0.12, "long": 1.}
MODES = ("zero", "original", "selective")


def minimum_time(length):
    """Rest to rest at the fixed limits above, where V > A?/J."""
    ramp = A / J
    if length < 2 * A * ramp**2:
        ramp = cbrt(length / (2 * J))
        hold = cruise = 0.
    else:
        # L = peak_speed * acceleration_time until the velocity cap binds.
        peak = min(V, (sqrt((A * ramp)**2 + 4 * A * length) - A * ramp) / 2)
        hold = peak / A - ramp
        cruise = max(0., length / peak - (hold + 2 * ramp))

    # Independently integrate each constant-jerk phase, including its extrema.
    x = v = a = 0.
    phases = [(ramp, J), (hold, 0.), (ramp, -J)]
    for t, j in phases + [(cruise, 0.)] + [(t, -j) for t, j in phases]:
        assert t >= 0 and a * (a + j*t) >= -1e-12
        x += t * (v + t * (a / 2 + j*t / 6))
        v += t * (a + j*t / 2)
        a += j*t
        assert abs(a) <= A + 1e-12 and -1e-12 <= v <= V + 1e-12
    assert abs(x - length) < 1e-12 and abs(v) + abs(a) < 1e-12
    return 4 * ramp + 2 * hold + cruise


def write_line(path, length, count, randomized):
    # Identical normalized geometry for each profile and every solver.
    rng = Random(20261212 + count)
    weights = [rng.randint(1, 9) if randomized else 1 for _ in range(count)]
    total = sum(weights)
    ends = []
    with path.open("w") as f:
        f.write(f"ngc_g64_geometry 1\nunits inch\ncurve_count {count}\n")
        offset = 0
        left = 0.
        for weight in weights:
            offset += weight
            right = length * (offset / total)
            f.write(f"curve_interval 0 {right-left}\nfeed_count 1\nfeed {V}\n"
                    f"curve line\nfrom {left} 0 0\nto {right} 0 0\nend_curve\n")
            ends.append(right)
            left = right
        f.write("end_geometry\n")
    return ends


def benchmark(work, run, check_cubics, mesh=False, active=False):
    modes = (*MODES, "mesh") if mesh else MODES
    if active:
        modes = ("mesh", "active", "polished")
    if not __debug__:
        raise RuntimeError("Run without -O to enable the numerical checks")
    limits = (A, J, 1)
    path = work / "line.txt"
    output = work / "optimality.csv"
    with output.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow("profile length pieces spacing planner optimum_s duration_s gap_pct "
                        "planning_ms peak_speed passes status".split())
        for profile, length in PROFILES.items():
            optimum = minimum_time(length)
            for count in (1, 10, 100, 1000, 10000):
                for randomize in (False, True):
                    spacing = "random" if randomize else "uniform"
                    ends = write_line(path, length, count, randomize)
                    trials = {name: [] for name in modes}
                    # Rotate launch order. Planner timing excludes input and dump I/O.
                    for start in range(3):
                        for name in modes[start:] + modes[:start]:
                            mode = {"selective": 39, "mesh": 41, "active": 43, "polished": 45}.get(name, 0)
                            trials[name].append(run(mode, limits, zero=name == "zero",
                                                    path=path, single=count == 1))
                    for name, runs in trials.items():
                        _, reported, _, _, _, data, passes, *_ = runs[0]
                        assert all(r[5] == data and r[6] == passes for r in runs)
                        actual, duration, peak = check_cubics(data, limits, V, name == "zero")
                        assert len(actual) == count
                        assert all(abs(x-y) < 1e-9 for x, y in zip(actual.values(), ends))
                        assert abs(duration - reported) < 5.1e-7
                        assert duration >= optimum - 1e-9
                        if count == 1 or name in ("mesh", "active", "polished"):
                            assert isclose(duration, optimum, abs_tol=1e-9)
                        gap = 100 * (duration / optimum - 1)
                        ms = 1000 * median(r[0] for r in runs)
                        writer.writerow([profile, length, count, spacing, name, optimum, duration,
                                         gap, round(ms, 3), peak, passes, "single" if count == 1 else "ok"])
                        print(f"{profile} {count} {spacing} {name} {duration:.9f}s "
                              f"{gap:+.4f}% {ms:.3f}ms passes {passes}", flush=True)
    print(output)
