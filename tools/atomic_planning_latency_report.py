"""Reduce each trace separately. Times are signed microseconds from API entry."""
from collections import namedtuple
import csv
from pathlib import Path
import sys

Event = namedtuple("Event", "time name epoch generation mode id branch speed acceleration rate")


def read(path):
    lines = path.read_text().splitlines()
    if "OVERFLOW" in lines:
        raise ValueError(f"{path}: truncated trace")
    records = []
    for line in lines:
        if line.startswith("L "):
            _, time, name, *values = line.split()
            records.append(Event(int(time), name, *map(int, values[:5]), *map(float, values[5:])))
    records.sort(key=lambda event: event.time)
    row = dict(case=path.name)
    if not lines or lines[-1] == "timeout" or lines[-1].startswith("exit "):
        return dict(row, outcome=lines[-1] if lines else "empty")
    result, accepted, reads, obsolete, failures, alternatives, supplies, restarts, tickets, fence, *error = lines[-1].split()
    row.update(outcome=result, accepted=accepted, reads=reads, obsolete=obsolete, obsoleteFailures=failures,
               alternatives=alternatives, supplies=supplies, restarts=restarts, tickets=tickets, fence=fence, error=" ".join(error))
    memory = next((e for e in records if e.name == "memory"), None)
    if memory:
        row.update(peakKiB=memory.generation, retainedBytes=memory.mode, solves=memory.id, commits=memory.branch,
                   solveSeconds=memory.speed, normalSeconds=memory.acceleration, alternativeSeconds=memory.rate)
    run = next((e for e in records if e.name == "publish" and e.mode == 2), None)
    visible = next((e for e in records if e.name == "visible"), None)
    if run and visible:
        row["runToVisibleUs"] = round((visible.time - run.time) / 1000, 3)
    entry = next((e for e in records if e.name == "entry"), None)
    jobs = [e for e in records if e.name in ("job", "beginJob", "cancel", "quiet", "receive")]
    if jobs:
        base = entry.time if entry else records[0].time
        slots = {}
        for event in jobs:
            key = event.epoch, event.generation
            slot = slots.setdefault(key, {})
            if event.name in slot:
                raise ValueError(f"{path}: duplicate {event.name} for {key}")
            slot[event.name] = event.time
        previous = None
        for key, slot in slots.items():
            if previous is not None and previous.get("receive", float("inf")) > slot["job"]:
                raise ValueError(f"{path}: multiple jobs in flight")
            if not slot["job"] <= slot["beginJob"] <= slot["quiet"] <= slot.get("receive", float("inf")):
                raise ValueError(f"{path}: incomplete or out-of-order worker handoff for {key}")
            previous = slot
        row["jobs"] = "|".join(f"{(e.time-base)/1000:.3f}:{e.name}:{e.epoch}:{e.generation}:{e.mode}:{e.id}:{e.branch}:{int(e.speed)}:{int(e.acceleration)}" for e in jobs)
        row["workerBytes"] = int(jobs[0].rate)
        cancellations = {e.generation: e.time for e in jobs if e.name == "cancel"}
        row["cancelUs"] = "|".join(f"{e.generation}:{(e.time-cancellations[e.generation])/1000:.3f}"
                                  for e in jobs if e.name == "quiet" and e.generation in cancellations)
    if any(e.name == "closed" for e in records):
        # Keep the last job, including failed short probes before the full compile.
        start = next(e for e in reversed(jobs) if e.name == "job")
        events = [e for e in records if e.time >= start.time]
        base = entry.time if entry else start.time
        row["stageEpoch"], row["stageJob"] = start.epoch, start.generation
        cpu = {"compile", "compileEnd", "tempo", "tempoEnd", "pass", "floor", "baseline", "optimize", "optimizeEnd",
               "repair", "refine", "refineEnd", "callback", "callbackEnd", "proof", "proofEnd", "packets", "packetsEnd",
               "verify", "verifyEnd", "tails", "seen", "caught"}
        terminal = {"end", "cancel", "quiet", "receive", "disposing", "disposed", "joining", "workerJoin", "closed", "fenceSeen", "drained", "visible", "joined"}
        for e in events:
            if e.name in cpu and (e.epoch, e.generation) != (start.epoch, start.generation):
                raise ValueError(f"{path}: mixed job stages")
            if e.name in terminal or e.name in ("seen", "caught"):
                row["stage_" + e.name] = round((e.time - base) / 1000, 3)
        row["stages"] = "|".join(f"{(e.time-base)/1000:.3f}:{e.name}:{e.mode/1000:.3f}" for e in events if e.name in cpu)
        if "stage_seen" in row:
            order = ["seen", "end", "caught", "quiet", "workerJoin", "closed", "drained"]
            times = [row.get("stage_" + name) for name in order]
            if None in times or sorted(times) != times:
                raise ValueError(f"{path}: incomplete or out-of-order cancellation cleanup")
        if "stage_cancel" in row and "stage_seen" in row:
            row["noticeUs"] = round(row["stage_seen"] - row["stage_cancel"], 3)
            row["unwindUs"] = round(row["stage_quiet"] - row["stage_seen"], 3)
    if "-complete-" in path.name:
        if result != "completed" or int(tickets) or fence != ("-1" if "-legacy-" in path.name else "0"):
            raise ValueError(f"{path}: incomplete throughput trial")
        return dict(row, response="throughput")
    if not entry:
        return dict(row, response="miss" if result in ("timeout", "completed") else "unrequested")

    def us(e):
        return round((e.time - entry.time) / 1000, 3)

    row.update(phase=entry.generation, ticks=entry.branch, speed=entry.speed, x=entry.acceleration)
    prior = [e for e in records if e.time <= entry.time]
    solve = next((e for e in reversed(prior) if e.name in ("solve", "end")), None)
    if solve and solve.name == "solve":
        end = next(e for e in records if e.name == "end" and e.time >= entry.time)
        row.update(solveStart=us(solve), solveEnd=us(end), candidate=solve.generation, predecessor=solve.id, pieces=solve.branch)
    for event in prior:
        if event.name == "route":
            row.update(window=event.id, route=event.mode, branch=event.branch)
    row["routes"] = "|".join(f"{us(e)}:{e.id}:{e.mode}:{e.branch}" for e in records if e.name == "route" and e.time > entry.time)
    key = None
    for e in records:
        if e.time < entry.time:
            continue
        if e.name in ("queued", "accepted", "rejected", "visible", "joined", "resume", "paused"):
            row.setdefault(e.name if e.name != "accepted" else "api", us(e))
        if e.name == "accepted":
            row["returnPhase"] = e.generation
        if e.name == "dispatch" and e.mode == entry.mode:
            row.setdefault("dispatch", us(e))
        if e.name == "publish" and e.mode == entry.mode and not key:
            key = e.epoch, e.generation, e.mode
            row.update(epoch=e.epoch, generation=e.generation, mode=e.mode, publish=us(e))
        if e.name == "publish" and e.mode == 2:
            row.update(run=e.generation, runPublish=us(e))
        if not key or (e.epoch, e.generation, e.mode) != key:
            continue
        if e.name in ("forward", "tick", "ack", "brake", "rest", "peerAck", "peerRest", "frontend", "observed", "matched"):
            row.setdefault(e.name, us(e))
        if e.name in ("tick", "peerAck"):
            row.update(chunk=e.id, lastBranch=e.branch, v=e.speed, a=e.acceleration)
            if e.name == "tick":
                row["tickNs"] = int(e.rate)
        if e.name in ("ack", "peerAck"):
            row.update(ackSpeed=e.speed, ackRate=e.rate)
    if "rejected" in row:
        return dict(row, response="rejected")
    if result in ("error", "timeout", "resumeRejected"):
        return dict(row, response=result)
    if not key or "matched" not in row:
        superseded = any(e.name == "publish" and e.time > entry.time and e.mode != entry.mode for e in records)
        return dict(row, response="superseded" if superseded else "unmatched")

    # Do not conflate the later cleanup Stop with a measured Hold.
    peer = "-peer-" in path.name or "-peerworker-" in path.name
    stages = ["queued", "dispatch", "publish"]
    stages += ["forward", "peerAck", "peerRest"] if peer else ["tick", "ack", "rest"]
    stages += ["observed", "matched", "paused" if entry.mode == 3 else "visible", "joined"]
    if any(k not in row for k in stages) or any(row[a] > row[b] for a, b in zip(stages, stages[1:])):
        raise ValueError(f"{path}: incomplete or out-of-order response")
    if int(tickets) or (entry.mode == 4 and (result != "stopped" or fence != ("-1" if "-legacy-" in path.name else "1"))):
        raise ValueError(f"{path}: unfinished Stop or live ticket")
    if "resume" in row and (row["resume"] < row["paused"] or row.get("run", 0) <= row["generation"] or not int(restarts)):
        raise ValueError(f"{path}: incomplete supply restart")
    row["response"] = "peer" if peer else "brake" if "brake" in row else "stationary" if not row["v"] and not row["a"] else "unresolved"
    if "solveEnd" in row:
        row["remainingUs"] = round(max(0, row["solveEnd"] - row["queued"]), 3)
    row["queueUs"] = round(row["dispatch"] - row["queued"], 3)
    row["totalUs"] = row.get("paused", row["visible"])

    return row


rows = [read(path) for folder in sys.argv[1:] for path in sorted(Path(folder).iterdir()) if path.is_file()]
writer = csv.DictWriter(sys.stdout, list(dict.fromkeys(k for row in rows for k in row)), lineterminator="\n")
writer.writeheader()
writer.writerows(rows)
