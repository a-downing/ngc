"""Summarize the Phase 7.5 latency reducer CSV without pooling variants or targets."""
from collections import Counter, defaultdict
import csv
from statistics import median
import sys

groups = defaultdict(list)
with open(sys.argv[1]) as stream:
    rows = list(csv.DictReader(stream))
print(Counter(r["response"] for r in rows))
for row in rows:
    if row["tickets"] != "0":
        raise ValueError(f"unsettled trial {row['case']}")
    variant, fixture, mode, rate, target, action, repeat = row["case"].split("-")
    batch = "followup" if int(repeat) >= 100 else "main"
    groups[batch, variant, mode].append(row)


def summary(values):
    values = list(values)
    if not values:
        return "-"

    return " / ".join(str(round(v, 3)) for v in (min(values), median(values), max(values)))


print("Ranges give minimum / median / maximum in microseconds unless indicated")
for key, trials in sorted(groups.items()):
    print(*key, Counter(t["response"] for t in trials))
    dispatch, collection = [], []
    for trial in trials:
        jobs = defaultdict(dict)
        for record in filter(None, trial["jobs"].split("|")):
            time, event, epoch, serial, *_ = record.split(":")
            jobs[epoch, serial][event] = float(time)
        for job in jobs.values():
            dispatch.append(job["beginJob"] - job["job"])
            if "receive" in job:
                collection.append(job["receive"] - job["quiet"])
    if dispatch:
        print(" dispatch", len(dispatch), summary(dispatch), "collection", len(collection), summary(collection))
    targets = defaultdict(list)
    for t in trials:
        fixture, _, rate, target = t["case"].split("-")[1:5]
        if t["response"] == "throughput":
            targets[rate + "x"].append(t)
        elif t["publish"]:
            if target in ("outside", "busy"):
                targets[fixture + "-" + target].append(t)
            elif target in ("supply", "obsolete", "recovery"):
                targets[rate + "x-" + target].append(t)
            elif t["solveEnd"]:
                targets["natural"].append(t)
                targets[fixture].append(t)
    for name, samples in sorted(targets.items()):
        if samples[0]["response"] == "throughput":
            print("", name, len(samples), summary(float(t["runToVisibleUs"]) for t in samples),
                  "solver seconds", summary(float(t["solveSeconds"]) for t in samples),
                  "commits/rests/restarts", Counter((t["commits"], t["supplies"], t["restarts"]) for t in samples))
            continue
        print("", name, len(samples), summary(float(t["publish"]) for t in samples),
              "overlap", sum(bool(t["solveEnd"]) for t in samples),
              "published before exit", sum(float(t["publish"]) < float(t["solveEnd"]) for t in samples if t["solveEnd"]),
              "ack before exit", sum(float(t["ack"] or t["peerAck"]) < float(t["solveEnd"]) for t in samples if t["solveEnd"]))
