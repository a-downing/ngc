"""Reduce the NRT observations. All deltas and solve samples in milliseconds."""
from pathlib import Path
import csv, json, sys
from collections import defaultdict

root = Path(sys.argv[1])
rows = []
samples = []
controls = []
with open("docs/atomic_planning_8_coverage.csv") as stream:
    reference = {r["fixture"]:r for r in csv.DictReader(stream)}

if not __debug__:
    raise RuntimeError("Benchmark checks require enabled Python assertions")

for series in sys.argv[2:]:
    if not (root / series).is_dir():
        raise FileNotFoundError(root / series)
    for directory in sorted((root / series).glob("*/meta")):
        trial = directory.parent
        meta = json.loads(directory.read_text())
        index, name, target, rate, action, rep, mode = trial.name.split("-")
        key = dict(series=series, index=index, name=name, target=target, rate=rate, action=action, rep=rep, mode=mode)
        row = dict(key, code=meta["code"], process=meta["end"] - meta["start"], load=meta["load"][0])
        rows.append(row)
        for line in (trial / "log").read_text().splitlines():
            if line.startswith("METRIC "):
                row.update(field.split("=", 1) for field in line.partition(" error=")[0].split()[1:])
        row["mode"] = mode
        if meta["code"]:
            print("nonzero", trial)
            row["error"] = next((line for line in (trial / "log").read_text().splitlines() if line.startswith("ERROR")), "see log")
            continue
        stopped = action.startswith("stop")
        assert row["status"] == ("Stopped" if stopped else "Completed"), trial
        assert row["fence"] == str(int(stopped)), trial
        assert all(float(row[k]) == 0 for k in ("velocity", "acceleration", "queued", "tickets")), trial
        if not stopped:
            assert row["entered"] == row["completed"], trial
            assert row["rests"] == row["alternatives"], trial
            assert int(row["restarts"]) <= int(row["rests"]), trial
            assert int(row["activations"]) + int(row["revocations"]) == int(row["admissions"]), trial
            endpoint = {"exact":0.032, "supply":2, "short":0.15, "mdi":1.3}.get(name)
            if endpoint is not None:
                assert abs(float(row["x"]) - endpoint) < 1e-8, trial
        if name in reference and not stopped:
            ref = reference[name]
            assert all(row[v] == ref[v] for v in ("order", "blocks")), trial
            assert int(row["resumes"]) == int(ref["resumes"]) + action.startswith("hold"), trial
            assert all(abs(float(row[v]) - float(ref[v])) <= 1e-8 for v in "xyzabc"), trial
        if series in ("light", "reject", "poll"):
            continue
        events = []
        for path in trial.glob("*.trace"):
            for line in path.read_text().splitlines():
                t, tag, a, b, c = line.split()
                if tag == "rss":
                    role = "front" if int(path.stem) == meta["pid"] else "peer"
                    row[role + "KiB"] = int(a)
                    row[role + "CPU"] = (int(b) + int(c)) / 1e6
                events.append((int(t), tag, int(a), int(b), int(c)))
        assert "frontKiB" in row and (target != "ipc" or "peerKiB" in row), trial
        events.sort()
        bytag = defaultdict(list)
        latest = {}
        def add(tag, value):
            samples.append(dict(key, metric=tag, ms=value))
        for t, tag, a, b, c in events:
            bytag[tag].append((t, a, b, c))
            latest[tag, a] = t
            if tag == "begin" and bytag["posted"]:
                add("dispatchJob", (t - bytag["posted"][-1][0]) / 1e6)
            if tag == "snapshots":
                row.update(polls=a, snapshotMs=b / 1e6, longestSnapshotMs=c / 1e6)
            if tag == "solve":
                _, phase, last, pieces = bytag["begin"][-1]
                add("solve", a / 1e6)
                add(["initial", "moving", "restartSolve", "epoch", "exact"][phase], a / 1e6)
                if not b:
                    add("miss", a / 1e6)
                if c:
                    add("obsoleteAtCollect", a / 1e6)
            if tag == "discard":
                add("discarded", bytag["solve"][-1][1] / 1e6)
            if tag == "commit":
                add("publication", (t - latest["reserve", a]) / 1e6)
            if tag == "reserved":
                add("reservation", (t - latest["reserve", a]) / 1e6)
            if tag == "activate":
                add("activation", (t - latest["commit", a]) / 1e6)
            if tag == "restart":
                add("restDelay", (t - latest["rest", a]) / 1e6)
        for prev, cur in zip(bytag["delivered"], bytag["delivered"][1:]):
            add("spacing", (cur[0] - prev[0]) / 1e6)
        for t, a, b, c in bytag["delivered"]:
            add("delivery", (t - latest["sent", a]) / 1e6)
        for tag in ("uploads", "routes", "upload", "delivered", "sent", "cancel", "begin", "solve", "commit", "activate", "rest", "restart"):
            row[tag + "N"] = len(bytag[tag])
        for tag in ("uploads", "routes"):
            row[tag + "Peak"] = max((e[1] for e in bytag[tag]), default=0)
        row["chunksPeak"] = max((e[2] for e in bytag["reserve"]), default=0)
        if not action.startswith("stop"):
            for tag, field in [("solve", "solves"), ("commit", "commits"), ("activate", "activations"), ("rest", "rests"), ("restart", "restarts")]:
                assert row[tag + "N"] == int(row[field]), (trial, tag)
            assert row["deliveredN"] == row["sentN"], trial
        if bytag["api"]:
            start, since, phase, speed = bytag["api"][0]
            modeId = 4 if action.startswith("stop") else 3
            publish, gen, _, epoch = next(e for e in bytag["publish"] if e[0] >= start and e[2] == modeId)
            def first(tag):
                return next(t for t, *_ in bytag[tag] if t >= start)
            def matching(tag, held=False):
                return next((t for t, g, m, h in bytag[tag] if g == gen and m == modeId and t >= start and (not held or h)), None)
            end = next(t for t, *_ in bytag["end"] if t >= since)
            assert end >= start and bytag["return"][0][1], trial
            obs = "peer" if target == "ipc" else "frontend"
            forwarded = matching("forward") if target == "ipc" else publish
            ack = matching(obs)
            rest = matching(obs, True)
            queued = first("queued")
            dispatch = first("dispatch")
            def ms(t, u=start):
                return (t - u) / 1e6 if t and u else None
            controls.append(dict(key, phase=phase, speed=speed / 1e6, age=ms(start, since), remaining=ms(end),
                api=ms(first("return")), enqueue=ms(queued), queue=ms(dispatch, queued), dispatch=ms(publish, dispatch),
                publication=ms(publish), wire=ms(forwarded, publish), ack=ms(ack, forwarded), braking=ms(rest, ack),
                stationary=ms(rest), frontend=ms(matching("frontend", True)), visible=ms(first("paused" if modeId == 3 else "visible")),
                solveAfterPublish=ms(end, publish)))

for name, data in [("rows", rows), ("samples", samples), ("controls", controls)]:
    if data:
        with (root / (name + ".csv")).open("w") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for row in data for k in row)))
            writer.writeheader()
            writer.writerows(data)
