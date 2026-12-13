"""Fixed-speed boundary checks for path_tempo_experiment.py --moving."""
import re
from collections import Counter
from math import sqrt
from statistics import mean

from straight_line_optimality import A, J, V, write_line


def line_time(length, endpoints):
    # Long enough to reach V. A symmetric jerk-limited ramp covers its
    # duration times the mean of its endpoint speeds.
    cruise = length
    duration = 0.
    for v in endpoints:
        dv = V-v
        t = 2*sqrt(dv/J) if dv <= A*A/J else dv/A+A/J
        cruise -= (V+v)*t/2
        duration += t
    assert cruise >= 0
    return duration+cruise/V


def benchmark(run, check, work, path, solver):
    case = (A, J, 1)
    line = work / "line.txt"
    for count in (16, 256):
        write_line(line, 1., count, False)
        for endpoints in [(0., 1.), (1., 0.), (.5, 1.5), (1.5, .5), (V, V)]:
            result = run(solver, case, path=line, endpoints=endpoints)
            ends, duration, _ = check(result[5], case, V, endpoints=endpoints)
            assert abs(ends[str(count)]-1.) < 1e-8
            error = duration-line_time(1., endpoints)
            assert -1e-8 <= error < 5e-5, (count, endpoints, error)
            print(f"{count} pieces {endpoints}  excess {1e6*error:.3f} us  grouped {result[-2]}")

    for speed in (0.1, A*A/J, 1., V):
        t = 2*sqrt(speed/J) if speed <= A*A/J else speed/A+A/J
        assert abs(ramp_speed(speed*t/2)-speed) < 1e-12
    curves = path.read_text().split("end_geometry")[0].split("curve_interval ")[1:]
    for scale in (0.5, 1., 1.5):
        compare_windows(run, check, work, path, curves, scale, solver)


def ramp_speed(distance):
    # Distance to accelerate from rest with zero acceleration at both ends.
    # D = v sqrt(v/J) below the acceleration cap, else v (v/A + A/J)/2.
    if distance <= A**3/J**2:
        return (J*distance**2)**(1/3)
    b = A*A/J
    return 4*A*distance/(sqrt(b*b+8*A*distance)+b)


def split_lines(curves, scale, horizon=5.):
    # Use geometry alone. Prefer a full-feed midpoint with enough straight
    # line on either side to ramp from or to rest. If none appears within
    # one extra second, choose the fastest reachable midpoint.
    candidates = []
    elapsed = 0.
    for i, curve in enumerate(curves):
        interval, body = curve.split("\n", 1)
        left, right = map(float, interval.split())
        feeds = [float(line.split()[1])*scale for line in body.splitlines() if line.startswith("feed ")]
        duration = (right-left)*mean(1/f for f in feeds)
        if "curve line\n" in body:
            cap = ramp_speed((right-left)/2)
            candidates.append((elapsed+duration/2, i, min(feeds[0], cap), cap >= feeds[0]))
        elapsed += duration

    selected = {}
    earliest = horizon
    j = 0
    while j < len(candidates):
        t, i, v, full = candidates[j]
        j += 1
        if t < earliest or elapsed-t < horizon:
            continue
        while not full and j < len(candidates):
            other, index, speed, reaches = candidates[j]
            if other > earliest+1. or elapsed-other < horizon:
                break
            if reaches or speed > v:
                t, i, v, full = other, index, speed, reaches
            j += 1
        selected[i] = v, t
        earliest = t+horizon

    pieces, cuts, times = [], [(0, 0.)], [0.]
    for i, curve in enumerate(curves):
        if i not in selected:
            pieces.append(curve)
            continue
        interval, body = curve.split("\n", 1)
        left, right = map(float, interval.split())
        middle = (left+right)/2
        pieces.append(f"{left} {middle}\n{body}")
        v, t = selected[i]
        cuts.append((len(pieces), v))
        times.append(t)
        pieces.append(f"{middle} {right}\n{body}")
    cuts.append((len(pieces), 0.))
    return pieces, cuts, times+[elapsed]


def compare_windows(run, check, work, path, source, scale, solver):
    case = (A, J, scale)
    curves, cuts, nominal = split_lines(source, scale)
    whole = run(solver, case, path=path)
    # Offline only. A changed cut invalidates both adjacent plans. Account
    # for all native planning work, including rejected and superseded probes.
    costs = Counter()
    windows = [(i, i+width) for width in (1, 2) for i in range(len(cuts)-width)]
    window = work / "window.txt"
    solved = {}
    retries = 0
    original = cuts.copy()
    while len(solved) < len(windows):
        i, k = next(pair for pair in windows if pair not in solved)
        start, v = cuts[i]
        end, w = cuts[k]
        window.write_text(f"ngc_g64_geometry 1\nunits inch\ncurve_count {end-start}\n" +
                          "".join("curve_interval "+c for c in curves[start:end])+"end_geometry\n")
        try:
            result = run(solver, case, path=window, endpoints=(v,w), single=True)
        except RuntimeError as error:
            message = str(error)
            timing = re.search(r"planning failed after ([0-9.]+) s", message)
            if not timing:
                raise
            costs[i,k] += float(timing[1])*1000
            if "fixed beginning velocity" in message:
                targets = [i]
            elif "fixed ending velocity" in message:
                targets = [k]
            elif "sampled coupled-path constraint" in message or "fixed boundary" in message:
                targets = [i,k]
            else:
                raise
            if not any(cuts[j][1] for j in targets):
                raise
            for j in targets:
                index, speed = cuts[j]
                if not speed:
                    continue
                if speed <= original[j][1]/32:
                    raise
                cuts[j] = index, speed/2
                solved = {key: value for key, value in solved.items() if j not in key}
            retries += 1
            continue
        ends, seconds, _ = check(result[5], case, endpoints=(v,w))
        distance = sum(float(c.split()[1])-float(c.split()[0]) for c in curves[start:end])
        assert abs(ends[str(len(ends))]-distance) < 1e-7
        costs[i,k] += result[0]*1000
        solved[i,k] = (seconds, result[-2], result[-1] or not result[10])

    print(f"{scale:.0%} feed, {retries} rejected probes, {sum(a!=b for a,b in zip(cuts,original))} reduced cut speeds")
    for width in (1, 2):
        keys = [pair for pair in windows if pair[1]-pair[0] == width]
        durations, grouped, fallback = zip(*(solved[key] for key in keys))
        times = [costs[key] for key in keys]
        lengths = [nominal[k]-nominal[i] for i,k in keys]
        print(f"{len(keys)} windows of {mean(lengths):.2f} nominal seconds on average  "
              f"mean {mean(times):.2f} ms  max {max(times):.2f} ms  "
              f"grouped {sum(grouped)}  spatial fallbacks {sum(fallback)}")
        if width == 1:
            print(f"Joined duration {sum(durations):.6f} s  whole {whole[1]:.6f} s  "
                  f"penalty {100*(sum(durations)/whole[1]-1):.3f}%")
