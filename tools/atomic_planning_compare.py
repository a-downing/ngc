"""Compare Simulation diagnostic logs from two isolated benchmark directories.

Usage: python tools/atomic_planning_compare.py before after
Only complete, ordered samples can establish trajectory fingerprint equality.
"""
import csv
from pathlib import Path
import re
import sys


def read_run(path):
    log = path.read_text(errors="replace")
    summary = re.search(r"^final status=(\w+).* planned=([\d.]+)s .*planner_processing=([\d.]+)s .*"
                        r"worst_window=([\d.]+)s ", log, re.M)
    published = re.search(r"^compile published calls=(\d+)", log, re.M)
    if not summary or not published:
        raise ValueError(f"Missing final statistics in {path}")
    status, motion, planning, worst = summary.groups()
    if status not in {"Completed", "Stopped"}:
        raise ValueError(f"Unexpected outcome {status} in {path}")
    fingerprints = re.findall(r"^PLAN .*?fingerprint=([0-9a-f]+)", log, re.M)
    if len(fingerprints) != int(published[1]) or not fingerprints:
        raise ValueError(f"Sampled {len(fingerprints)} of {published[1]} plans in {path}. Repeat the run.")
    return status, motion, planning, worst, fingerprints


def compare(before, after):
    status, motion, old, old_worst, hashes = read_run(before)
    result, planned, new, new_worst, actual = read_run(after)
    if (status, motion, hashes) != (result, planned, actual):
        raise ValueError(f"Different outcome, planned duration or ordered trajectory fingerprints in {after}")
    return [before.stem, status, motion, len(hashes), old, new, old_worst, new_worst]


if __name__ == "__main__":
    before, after = map(Path, sys.argv[1:])
    rows = [compare(path, after / path.name) for path in sorted(before.glob("*.log"))]
    if not rows:
        raise ValueError(f"No logs in {before}")
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(["run", "status", "planned_s", "matching_plans", "before_planner_s", "after_planner_s",
                     "before_worst_window_s", "after_worst_window_s"])
    writer.writerows(rows)
