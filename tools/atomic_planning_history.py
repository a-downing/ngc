"""Check isolated Phase 7 history runs against retained Legacy execution and report owner peaks."""
import argparse
import csv
from pathlib import Path
import sys

from atomic_planning_phase7_report import summarize


def records(lines, tag):
    for line in lines:
        if line.startswith(tag + " "):
            yield {k: int(v) if v.isdigit() else v for k, v in
                   (pair.split("=") for pair in line.split()[1:])}


def history(directory, raw, baseline):
    row = summarize(raw, directory)
    name = "{fixture}-{rate}-{mode}".format(**row)
    legacy = baseline[row["fixture"], row["rate"], "legacy"]
    shared = row["mode"] in ("sync", "shared")
    if row["status"] != legacy["status"]:
        raise ValueError(f"{name} unexpected outcome")
    if row["status"] == "Completed":
        if row["markers"] != legacy["markers"] or any(abs(float(row[k]) - float(legacy[k])) > 1e-8 for k in "xyzabc"):
            raise ValueError(f"{name} endpoint or markers changed")
        if int(row["forks"]) == int(row["window_successors"]) and row["fingerprint"] != legacy["fingerprint"]:
            raise ValueError(f"{name} uninterrupted normal fingerprint changed")

    lines = (directory / (name + ".log")).read_text().splitlines()
    samples = list(records(lines, "HISTORY"))
    work = list(records(lines, "WORK"))
    if shared and (not work or not samples):
        raise ValueError(f"{name} missing history evidence")
    for sample in samples:
        entry = sum(sample[k] for k in ("later", "normal", "moving", "stop", "remainder"))
        candidate = sum(sample[k] for k in ("nextNormal", "nextMoving", "nextStop", "nextRemainder"))
        if entry + candidate != sample["commands"] or sample["ids"] > sample["commands"]:
            raise ValueError(f"{name} inconsistent owner charges")
        sample.update(entry=entry, candidate=candidate)
    high = max(samples, key=lambda s: s["commands"], default={})
    if shared and high["commands"] != int(row["window_peakCommands"]):
        raise ValueError(f"{name} command peak was outside sampled states")
    if shared and row["status"] == "Completed":
        if any(int(row[k]) for k in ("window_latchedFailures", "window_capacityRetries", "window_capacityRejections")):
            raise ValueError(f"{name} unexpected failure or capacity retry")
        if row["window_enteredChunks"] != row["window_completedChunks"]:
            raise ValueError(f"{name} incomplete selected chunks")
    keys = """fixture rate mode pollMs status wall motion markers x y z a b c fingerprint verified unsuccessful
        window_commits window_admissions window_activations window_enteredChunks window_completedChunks window_markers
        window_successors window_alternatives window_alternativeSeconds window_supplyRests window_exhaustedClosures restarts window_obsoleteCandidates window_peakMessages
        window_peakTimingPieces window_peakCommands window_peakBytes window_peakTickets window_capacityRejections
        window_capacityRetries window_latchedFailures window_liveTickets forward sources slices peakKiB copies copySeconds""".split()
    result = {k: row[k] for k in keys}
    result["closures"] = max((int(line.split()[1]) for line in lines if line.startswith("CLOSURES ")), default=0)
    for k in ("loaded", "peak", "remaining"):
        result["work_" + k] = max((s[k] for s in work), default=0)
    for k in ("entry", "candidate"):
        result["sampledMax_" + k] = max((s[k] for s in samples), default=0)
    result["over16384"] = sum(s["commands"] > 16384 for s in samples)
    for key in """window recovery messages pieces commands ids bytes presentation curves refs later normal moving
            stop remainder nextNormal nextMoving nextStop nextRemainder entry candidate""".split():
        result["atPeak_" + key] = high.get(key, "")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="+", type=Path)
    args = parser.parse_args()
    with Path("docs/atomic_planning_phase7.csv").open() as stream:
        baseline = {(r["fixture"], r["rate"], r["mode"]): r for r in csv.DictReader(stream)}
    inputs = Path("docs/atomic_planning_phase7.sha256").read_text().splitlines()[1:]
    writer = None
    for directory in args.directories:
        manifest = (directory / "sha256").read_text().splitlines()
        if manifest[1:] != inputs:
            raise ValueError(f"{directory} fixture digest mismatch")
        with (directory / "results.csv").open() as stream:
            for raw in csv.DictReader(stream):
                row = history(directory, raw, baseline)
                row["binary"] = manifest[0].split()[0]
                if writer is None:
                    writer = csv.DictWriter(sys.stdout, fieldnames=row, lineterminator="\n")
                    writer.writeheader()
                writer.writerow(row)


if __name__ == "__main__":
    main()
