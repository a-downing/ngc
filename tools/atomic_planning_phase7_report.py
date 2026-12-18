"""Validate a Phase 7 run and join the raw counters with derived durations and log evidence."""
import argparse
import csv
import math
from pathlib import Path
import re
import sys


def summarize(row, directory):
    name = "{fixture}-{rate}-{mode}".format(**row)
    log = (directory / (name + ".log")).read_text()
    data = {k: float(v) for k, v in row.items() if k not in ("fixture", "mode", "status", "shared", "registered", "fingerprint")}

    def check(condition, message):
        if not condition:
            raise ValueError(f"{name}: {message}")

    def equal(left, right):
        check(math.isclose(left, right, rel_tol=1e-9, abs_tol=1e-7), f"{left} != {right}")

    shared = row["mode"] in ("shared", "sync")
    check(row.get("registered", row.get("shared")) == str(shared).lower(), "wrong endpoint")
    check(row["status"] in ("Completed", "Stopped", "Error"), "unknown status")
    if row["status"] == "Stopped":
        check(data["limit"] == 20 and data["executed"] >= 20, "early stop")
    error = next(iter(re.findall(r"^ERROR: (.*)$", log, re.M)), "")
    if row["status"] == "Error":
        print(name, error or "see diagnostic log", file=sys.stderr)
    equal(data["failedCalls"], data["rollingPrefixProbeFailures"] + data["rollingSuffixProbeFailures"])
    equal(data["restarts"], data["window_restartActivations"])
    equal(data["forks"], data["window_successors"] + data["window_alternatives"])
    if shared:
        equal(data["verified"], data["window_verifiedCandidates"])
        equal(data["unsuccessful"], data["window_unsuccessfulSearches"])
        equal(data["window_liveTickets"], 0)
    if row["status"] == "Completed":
        equal(data["polynomial"], data["publishedSeconds"] + data["window_alternativeSeconds"])
        equal(data["spans"] - data["tailSpans"], data["publishedSpans"] + data["window_alternativeSpans"])
        equal(data["window_supplyRests"], data["restarts"] + data["window_exhaustedClosures"])
        equal(data["window_alternatives"], data["window_supplyRests"])
        if shared:
            equal(data["polynomial"], data["singlePlanned"] + data["window_normalSeconds"]
                  + data["window_alternativeSeconds"])
            equal(data["window_activations"], data["window_terminalRests"] + data["forks"])
        else:
            equal(data["publishedMarkers"], data["markers"])
    if "pollMs" in data:
        branches = [dict(pair.split("=") for pair in line.split()[1:])
                    for line in log.splitlines() if line.startswith("BRANCH ")]
        equal(len(branches), data["window_alternatives"])
        row.update(belowTarget=sum(b["ended"] == "false" and int(b["pieces"]) < 2 * int(b["target"])
                                   for b in branches),
                   withCandidate=sum(b["candidate"] == "true" for b in branches),
                   noLaterSlice=sum(b["later"] == "0" for b in branches),
                   growthSample=re.search(r"^GROWTH sample=(\d+)", log, re.M)[1])
    motion = sum(data[k] for k in ("polynomial", "trigger", "braking", "tail"))
    row.update(planner=sum(data[k] for k in ("successfulSeconds", "unsuccessfulSeconds", "singleSeconds")),
               motion=motion, effective=motion / data["wall"],
               restartMean=data["restartSum"] / data["restarts"] if data["restarts"] else "",
               error=error)
    if "pollMs" in data:
        row["growthSeconds"] = re.search(r"^GROWTH .* seconds=(\S+)", log, re.M)[1]
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="+", type=Path)
    args = parser.parse_args()
    rows = []
    manifest = (args.directories[0] / "sha256").read_bytes()
    for directory in args.directories:
        if (directory / "sha256").read_bytes() != manifest:
            raise ValueError(f"Different executable or inputs in {directory}")
        with (directory / "results.csv").open() as stream:
            batch = [summarize(row, directory) for row in csv.DictReader(stream)]
        if not batch or (batch[0]["mode"] != "sync" and len(batch) % 2):
            raise ValueError(f"Incomplete comparison in {directory}")
        rows.extend(batch)
    paired = [r for r in rows if r["mode"] != "sync"]
    for legacy, shared in zip(paired[::2], paired[1::2]):
        key = ("fixture", "rate", "limit")
        if (legacy["mode"], shared["mode"]) != ("legacy", "shared") or any(legacy[k] != shared[k] for k in key):
            raise ValueError("Mismatched pair")
        if legacy["status"] == shared["status"] == "Completed":
            if legacy["markers"] != shared["markers"] or any(
                    abs(float(legacy[k]) - float(shared[k])) > 1e-8 for k in "xyzabc"):
                print(legacy["fixture"], legacy["rate"], "endpoint or marker count differs", file=sys.stderr)
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0].keys(), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)


if __name__ == "__main__":
    main()
