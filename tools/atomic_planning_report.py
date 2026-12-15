"""Summarize completed instrumented runs. Pass run directories as arguments."""
import csv
import re
import sys
from pathlib import Path


def summarize(path):
    log = path.with_suffix(".log").read_text(errors="replace").splitlines()

    def fields(label):
        line = next(line for line in log if line.startswith(label))
        return dict(re.findall(r"(\w+)=([\w.]+)", line))

    final = fields("final status=")
    rolling = fields("rolling candidates=")
    suffix = fields("compile suffix ")
    published = fields("compile published ")
    sample = path.with_suffix(".rss").read_bytes()
    peak = sample.decode("utf-16" if sample.startswith(b"\xff\xfe") else "ascii").split()[1]
    rate, name = path.stem.split("-", 1)
    result = dict(rate=rate, fixture=name, status=final["status"], elapsed_s=final["t"], planned_s=final["planned"],
                  planner_s=final["planner_processing"], worst_window_s=final["worst_window"],
                  search_s=rolling["rolling_search"], suffix_ms=suffix["total_ms"],
                  suffix_tail_ms=suffix["stop_tails_ms"], published_tail_ms=published["stop_tails_ms"],
                  failed_ms=fields("compile failed_rolling ")["total_ms"], candidates=rolling["candidates"],
                  suffix_failures=rolling["suffix_failures"], prefix_failures=rolling["prefix_failures"],
                  peak_working_set_bytes=peak)
    high = {}
    windows = moving = proofs = retries = wins = 0
    normal_over_eight = pair_over_eight = 0
    previous = None
    selected = False
    alternative = None

    def observe(**counts):
        for key, value in counts.items():
            high[key] = max(high.get(key, 0), value)

    attempts = 0
    for line in path.read_text(errors="replace").splitlines():
        if not line.startswith("TRACE "):
            continue
        _, kind, *args = line.split()
        if kind == "cut":
            attempts = 0
            alternative = None
            observe(read_pieces=int(args[3]), read_commands=int(args[4]), shallow_bytes=int(args[5]))
        elif kind == "proof":
            attempts += 1
            proofs += 1
            retries += int(attempts == 2)
        elif kind == "suffix":
            alternative = tuple(map(int, args[:7]))
            observe(trial_chunks=alternative[1], trial_markers=alternative[2])
        elif kind == "moving":
            assert alternative and not selected
            selected = True
            moving += 1
            wins += int(attempts == 2)
        elif kind == "normal":
            windows += 1
            normal = tuple(map(int, args[:7]))
            stop = alternative if selected else (0,) * 7
            _, chunks, markers, spans, tails, outputs, _ = (a + b for a, b in zip(normal, stop))
            # Provisional event model in atomic_planning_phase1.md.
            normal_over_eight += int(selected and normal[1] > 8)
            pair_over_eight += int(selected and chunks > 8)
            normal_cost = normal[2] + 3 * normal[1]
            route = markers + 3 * chunks + 1
            observe(normal_chunks=normal[1], stop_chunks=stop[1], chunks=chunks, markers=markers,
                    spans=spans, tails=tails, outputs=outputs, route=route,
                    adjacent=route + (previous or 0), finalize_bytes=normal[6] * 98408 + normal[1] * 98416)
            previous = normal_cost if selected else None
            selected = False
            alternative = None
        elif kind == "tick":
            result.update(zip(("tick_spans", "tick_events", "tick_markers", "tick_branches",
                               "ring_peak", "min_buffer_s", "worst_tick_s", "worst_branch_tick_s"), args, strict=True))
        elif kind == "bytes":
            assert args[:2] == ["98408", "98416"], "update Windows byte model for this ABI"
    assert not selected and "ring_peak" in result
    assert proofs == int(suffix["calls"]) and windows == int(published["calls"])
    result.update(windows=windows, moving=moving, extended=retries, extended_wins=wins,
                  moving_normal_over_8=normal_over_eight, moving_pair_over_8=pair_over_eight, **high)
    return result


rows = [summarize(path) for folder in sys.argv[1:] for path in sorted(Path(folder).glob("*.trace"))
        if path.with_suffix(".rss").exists()]
writer = csv.DictWriter(sys.stdout, fieldnames=rows[0], lineterminator="\n")
writer.writeheader()
writer.writerows(rows)
