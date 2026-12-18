"""Summarize Phase 7.4 trials without pooling injected delays with ordinary scheduling."""
import csv
from collections import Counter
from statistics import median
import sys

with open(sys.argv[1]) as stream:
    rows = list(csv.DictReader(stream))

print(Counter(row["response"] for row in rows))
for mode in ("legacy", "shared", "sync", "worker", "peer", "peerworker"):
    trials = [row for row in rows if row["case"].split("-")[1] == mode]
    natural = [row for row in trials if row["publish"] and row["solveEnd"]
               and row["case"].split("-")[3] not in ("single", "alternative", "obsolete", "recovery", "supply")]
    print(mode, len(natural), "overlaps")
    for field in ("api", "queueUs", "publish", "totalUs"):
        values = [float(row[field]) for row in natural]
        if values:
            print(field, "median", round(median(values), 3), "max", max(values))
    for field in ("publish", "peerAck" if mode.startswith("peer") else "ack"):
        print(field, "before solve exit", sum(float(r[field]) < float(r["solveEnd"]) for r in natural))
    for action in ("hold", "stop"):
        moving = [r for r in natural if action in r["case"] and float(r["v"]) > 0]
        if moving:
            print(action, "moving", len(moving), "max publication", max(float(r["publish"]) for r in moving))
    for row in trials:
        if row["response"] == "throughput":
            print(row["case"], "seconds", float(row["runToVisibleUs"]) / 1e6,
                  "commits per solve second", round(int(row["commits"]) / float(row["solveSeconds"]), 1))

handoff, collection = [], []
for row in rows:
    jobs = {}
    for record in filter(None, row["jobs"].split("|")):
        time, event, epoch, serial, *_ = record.split(":")
        jobs.setdefault((epoch, serial), {})[event] = float(time)
    for job in jobs.values():
        handoff.append(job["beginJob"] - job["job"])
        if "receive" in job:
            collection.append(job["receive"] - job["quiet"])

for name, samples in (("dispatch to worker", handoff), ("quiescence to collection", collection)):
    print(name, len(samples), "median", round(median(samples), 3), "max", round(max(samples), 3))
