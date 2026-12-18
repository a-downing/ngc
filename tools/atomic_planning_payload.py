"""Validate Phase 7.2.2 isolated Simulation logs and report executable high waters."""
import argparse
import csv
from pathlib import Path
import sys

from atomic_planning_history import records
from atomic_planning_phase7_report import summarize


def payload(directory, raw, baseline, layout):
    row = summarize(raw, directory)
    name = "{fixture}-{rate}-{mode}".format(**row)
    legacy = baseline[row["fixture"], row["rate"]]

    def check(condition, message):
        if not condition:
            raise ValueError(f"{name} {message}")

    check(row["status"] == legacy["status"], "unexpected outcome")
    if row["status"] == "Completed":
        check(row["markers"] == legacy["markers"] and all(
            abs(float(row[k]) - float(legacy[k])) <= 1e-8 for k in "xyzabc"), "endpoint or marker mismatch")
        if not int(row["window_alternatives"]):
            check(row["fingerprint"] == legacy["fingerprint"], "uninterrupted normal fingerprint mismatch")
    if row["mode"] not in ("sync", "shared"):
        return None

    lines = (directory / (name + ".log")).read_text().splitlines()
    sizes = {}
    for line in lines:
        if line.startswith("LAYOUT "):
            _, key, size, alignment = line.split()
            sizes[key] = (int(size), int(alignment))
    if not layout:
        layout.update(sizes)
    check(sizes == layout, "different layout")
    chunk = sizes["PlanChunk"][0]
    span = sizes["AxisPolynomialSpan"][0]
    marker = sizes["ExecutionMarker"][0]
    header = chunk - (256 + 16) * span - 256 * marker - 16 * sizes["ScheduledEvent"][0]
    plans = list(records(lines, "PAYLOAD"))
    copies = list(records(lines, "COPY"))
    discarded = {r["window"] for r in records(lines, "OBSOLETE")}
    alternatives = {r["id"] for r in records(lines, "BRANCH")}
    material = list(records(lines, "MATERIAL"))
    check(len(plans) == len(copies) == int(row["verified"]) > 0, "missing solve evidence")
    check(len(discarded) == int(row["window_obsoleteCandidates"]), "missing obsolete evidence")
    check(not any(int(row[k]) for k in ("window_capacityRejections", "window_capacityRetries", "window_latchedFailures")),
          "unexpected pressure")
    if row["status"] == "Completed":
        check(row["window_enteredChunks"] == row["window_completedChunks"], "unfinished chunks")
    for plan, copy in zip(plans, copies):
        check(plan["window"] == copy["window"], "unmatched finalization")
        chunks = plan["normal"] + plan["alternative"]
        markers = plan["markers"] + plan["altMarkers"]
        spans = plan["spans"] + plan["altSpans"]
        tails = plan["tails"] + plan["altTails"]
        check(chunks <= 40 and markers <= 4096 and not plan["outputs"] and tails >= chunks and
              plan["maxTail"] <= 16 and plan["maxSpans"] <= 256 and plan["maxMarkers"] <= 256, "payload violation")
        plan.update(chunks=chunks, combinedMarkers=markers, combinedSpans=spans, combinedTails=tails,
                    occupied=chunks * chunk, used=chunks * header + (spans + tails) * span + markers * marker,
                    pair=plan["arrays"] + plan["active"], copy=copy["bytes"],
                    finalizing=plan["arrays"] + plan["active"] + copy["bytes"])
    stale = [p for p in plans if p["window"] in discarded]
    check(len(stale) == len(discarded), "unmatched obsolete window")
    check(len({p["window"] for p in plans}) == len(plans), "duplicate window ID")
    for source, metric in (("normal", "normalChunks"), ("alternative", "alternativeChunks"),
                           ("markers", "normalMarkers"), ("altMarkers", "alternativeMarkers"),
                           ("spans", "normalSpans"), ("altSpans", "alternativeSpans")):
        check(sum(p[source] for p in plans) == int(row[metric]), f"{metric} mismatch")
    entered = [p for p in plans if p["window"] not in discarded]
    stops = [p for p in entered if p["window"] in alternatives]
    if row["status"] == "Completed":
        check(len(entered) == int(row["window_activations"]) and len(stops) == int(row["window_alternatives"]),
              "unexpected selection history")
        for normal, alternative, metric in (("normal", "alternative", "window_completedChunks"),
                                             ("markers", "altMarkers", "window_markers")):
            check(sum(p[normal] for p in entered) + sum(p[alternative] for p in stops) == int(row[metric]),
                  f"selected {metric} mismatch")
        check(sum(p["spans"] for p in entered) == int(row["window_normalSpans"]) and
              sum(p["altSpans"] for p in stops) == int(row["window_alternativeSpans"]), "selected polynomial mismatch")
    check(max(p["chunks"] for p in plans) == int(row["peakChunks"]) and
          max(p["combinedMarkers"] for p in plans) == int(row["peakMarkers"]), "Phase 7.1 peak mismatch")
    keys = """fixture rate pollMs status wall copies copySeconds markers x y z a b c fingerprint verified window_commits
        window_activations window_enteredChunks window_completedChunks window_markers window_normalSpans
        window_alternativeSpans window_successors window_alternatives restarts window_exhaustedClosures window_obsoleteCandidates
        window_liveTickets window_capacityRejections window_capacityRetries window_latchedFailures""".split()
    result = {k: row[k] for k in keys}
    for key in """chunks combinedMarkers combinedSpans combinedTails maxSpans maxTail maxMarkers outputs occupied
            used arrays pair copy finalizing""".split():
        result["peak_" + key] = max(p[key] for p in plans)
    for key in ("chunks", "combinedMarkers", "used"):
        result["obsolete_" + key] = max((p[key] for p in stale), default="")
    for key in ("chunks", "combinedMarkers", "used"):
        peak = max(plans, key=lambda p: p[key])
        for field in "window normal alternative spans altSpans tails altTails markers altMarkers".split():
            result[f"at_{key}_{field}"] = peak[field]
    result["materializations"] = len(material)
    result["selectedAltMarkers"] = sum(p["altMarkers"] for p in stops) if row["status"] == "Completed" else ""
    result["maxExtraPackets"] = max(r["splits"] for r in material)
    largest = max(material, key=lambda r: r["chunks"] + r["shadow"] + r["emitted"])
    for field in ("chunks", "emitted", "shadow"):
        result["at_material_" + field] = largest[field]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="+", type=Path)
    parser.add_argument("--layout", type=Path)
    args = parser.parse_args()
    with Path("docs/atomic_planning_phase7.csv").open() as stream:
        baseline = {(r["fixture"], r["rate"]): r for r in csv.DictReader(stream) if r["mode"] == "legacy"}
    inputs = Path("docs/atomic_planning_phase7.sha256").read_text().splitlines()[1:]
    layout = {}
    writer = None
    for directory in args.directories:
        manifest = (directory / "sha256").read_text().splitlines()
        if manifest[1:] != inputs:
            raise ValueError(f"{directory} fixture digest mismatch")
        with (directory / "results.csv").open() as stream:
            for raw in csv.DictReader(stream):
                row = payload(directory, raw, baseline, layout)
                if row is None:
                    continue
                row["binary"] = manifest[0].split()[0]
                if writer is None:
                    writer = csv.DictWriter(sys.stdout, fieldnames=row, lineterminator="\n")
                    writer.writeheader()
                writer.writerow(row)
    if args.layout:
        with args.layout.open("w") as stream:
            table = csv.writer(stream, lineterminator="\n")
            table.writerow(("type", "bytes", "alignment"))
            for key, values in layout.items():
                table.writerow((key, *values))


if __name__ == "__main__":
    main()
