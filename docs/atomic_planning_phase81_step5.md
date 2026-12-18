# Phase 8.1 step 5 — Reliability, presentation and dense planning

Baseline NGC `04b5ae9`, PathTempo `4bc4b55`, Linux Clang Release, IPC ABI 15.
The physical backend was built only. Machine used the ordinary Linux test
peer. No physical, RT or worst-case timing conclusions follow.

## Reliability

The step 4 failures have no ordering trace. These reproductions establish
two independent defects and plausible explanations for those failures.

* **M0.** All 500 isolated alert/M0/print runs passed. The producer waits
  for synchronization feedback before publishing the pause, then for a
  matching Resume. The host polls the driver and publishes Paused, but
  polling cannot wake a producer sleeping on already queued feedback.
  In the owning SPSC channel, release/acquire allowed the publisher to
  miss the waiter flag while the waiter missed the queue index. The
  one-slot regression stalled with a queued value in 5/5 trials (first at
  item 25). A separate spin-delay variant stalled 10/10 times (wake.log). Paired sequentially consistent fences order registration and
  index publication on both paths. The existing mutex protects entry to
  sleep and cancellation. Ten reruns passed. The alert, blocked print
  and explicit Resume assertions are unchanged.
* **Homing.** Three isolated configured sessions and both original test
  binaries passed. The bridge can publish RequestCompleted before its
  snapshot. Holding back coordinate snapshots reproduced fault 2 in
  Simulation and on the peer. In the IPC replay, move 10 used joint 0
  envelope [0.751837, 12.75] after successful assignment to 13.8515.
  This fails initializeTriggeredJoint's start check, reaching
  faultTriggered from joint initialization. The final move has no
  synthetic trigger. Homing now uses the acknowledged initial coordinates
  for each untouched group and calibrated coordinates for its final move.
  Intermediate moves retain the stopped event state. The corrected peer
  replay used [12.75, 13.8515]. An initial private gate also blocked
  snapshots after jog initialization, failing the later Feed Hold check.
  Restricting the gate to the three calibrations passed the entire fixture.

## Private baseline profile

Extra NRT timestamps in `profile/`, separate from the paired series.
On 100k and full Rosette, respectively, aggregate host snapshot lock wait
was 0.19 and 0.21 ms. Hold time was 1.773 and 5.931 s including 1.763
and 5.909 s copying completed blocks and 5.9 and 20.9 ms copying line
flags. Full copied 109.3 million block records across 203 calls including
the final read. The tracker and snapshots now share immutable pages of
256 blocks. Only the last page and page references copy on read. Tests
retain a nested snapshot across append and reset and check every record.
Line flags remain independent values.

Full retained 1,200,008 blocks (80 bytes each before string storage).
An isolated parse retained 1.52 GB of live allocator blocks plus 109 MB
of mappings including input (`profile/ast.log`). Late playback sampled
2.13 GB live and 2.73 GB mapped via mallinfo2. These include other
allocations and unused capacity. Simulation also retains per-tick jerk
samples and execution positions until consumed. Snapshot sharing cannot
eliminate those costs. No servo instrumentation was added.

Working geometry loads cost 9.78 s over 7,606 calls on full. The session
now counts timing pieces on the selected remainder and later slices
before reconstructing a window below the rolling threshold. Validation
still runs on load before submission, including short ended chains.

On gentle at 50x, 53 loads cost 223 ms outside 658 ms of solves. Inside
solves, 568 short stop attempts cost 359 ms, prefix compilations 9 ms,
prefix and suffix construction 13 ms, terminal compilation 161 ms and
the entire final solve 242 ms. There were 564 prefix cache hits. Staging
through observed commit took another 78 ms. A transiently empty queue
broke up four-slice batches. After an initial miss, a partial batch can
now survive two empty polls. The third tries the available input. First
search, chain end, moving entry and recovery bypass this delay. No failed
suffix proof survives an append. A gap after each slice produced 61
misses before the change. Both supplied and gapped regressions require
at most 16, 33 packets and 2,100 activations, with a separate idle check.

## Matched results

All 236 measured children passed (118 complete alternating pairs, 16
excluded warmups). Same serial [method](atomic_planning_phase81_benchmark.md)
with the unmodified step 4 worker as baseline. Two pairs per performance
row. Wall ranges and mean executed, solve and process CPU seconds in
baseline / current order. Solve and execution overlap.

| Simulation | Wall | Executed | Solve | CPU |
| --- | --- | --- | --- | --- |
| full 50x | 107.817–109.569 / 101.546–101.547 | 4752.84 / 4735.70 | 10.056 / 9.418 | 116.51 / 85.11 |
| 100k 50x | 12.765–12.788 / 12.473–12.479 | 587.35 / 585.83 | 1.104 / 1.009 | 12.59 / 8.91 |
| gentle 1x | 2.885–2.899 / 2.609–2.652 | 1.803 / 1.803 | .670 / .479 | 1.26 / .95 |
| gentle 3x | 1.612–1.655 / 1.442–1.451 | 1.803 / 1.803 | .661 / .498 | 1.38 / 1.12 |
| gentle 50x | 1.098–1.128 / .928–.929 | 1.803 / 1.803 | .656 / .504 | 1.47 / 1.16 |

* Full at 500 ms polling took 5.83–7.61 s inside snapshot calls versus
  10.3–10.4 ms total (202 / 204 calls per run). Maximum fell from
  105.0 to .135 ms. Peak RSS was 4.36–4.37 / 4.25 GiB. Aggregate supply
  rests and restarts were 259 / 0 each and obsolete candidates 39 / 0.
  Route selection changes executed time. The paired measurements combine
  all fixes and cannot isolate each one's wall effect.
* Traced 100k at 10 ms took 1.85–1.86 s / 11.1 ms in snapshots,
  peaked at 534–535 / 518–519 MiB, and saw 24 / 0 rests and restarts
  and 6 / 0 obsolete candidates. Uninstrumented 10 ms pairs took
  12.599–12.830 / 12.479 s with 20 / 0 rests. At 100 ms they took
  12.503–12.544 / 12.512–12.514 s with 1 / 0 rests.
* Gentle 50x misses fell from 44–48 to 27–28. The final solve still
  took 249–251 ms. Light gentle averaged 1.129 / .932 s. Mean traced
  wall changed by at most .020 s for exact, linear, section, 1001,
  1002_3d, both adaptive cases and 3600 at 50x.
* IPC linear averaged 1.092 / 1.091 s normally and 1.150 / 1.148 s
  with a 100 ms reader delay. All six delayed pairs restarted once
  and peaked at 2,116 pieces. Short prefixes passed. Intentionally
  starved supply restarted in both pairs. Mixed MDI with probe took
  1.822 s in both arms, exact 1.431 / 1.430 s.

Median API to visible Hold and Stop in ms, three pairs per request.
All Holds explicitly resumed. All Stops rejected Resume and drained.

| Target and solve | Hold | Stop |
| --- | --- | --- |
| Simulation gentle | 7.70 / 8.57 | 12.62 / 11.99 |
| Simulation moving | 237.65 / 238.32 | 28.29 / 28.34 |
| Simulation restart | 4.32 / 4.33 | 4.66 / 10.17 |
| IPC gentle | 2.43 / 2.15 | 9.26 / 8.30 |
| IPC moving | 56.35 / 55.31 | 14.40 / 15.36 |

Current maximum queue residence was .009 ms. Restart Stop visibility
ranged from 3.72–4.80 / 2.80–11.38 ms, with median demand acknowledgement
3.29 / 9.45 ms and no braking. This small sample includes scheduler
phase. The current gentle Hold left 216–219 ms of planning versus
2–3 ms after Stop. None of these observations bounds control latency.

## Evidence and reproduction

From the NGC root, `b=build/release81-step5-5ZnTcH` and
`d=build/validation81-step5-JldIJe`. Use new paths for reruns.
The baseline passed 8/8 and decision 15. The [step 4 recipe](atomic_planning_phase81_step4.md)
applies with one change. Before editing, build the baseline directly
with `bash tools/atomic_planning_bench81/build.sh "$b"` and
`mv "$b/perf" "$b/base"`. Both arms and the oracle matched the manifest.

Private scripts and logs under `$b` preserve the isolated tests.
`bash "$b/isolate.sh" "$b"` built the original fixtures. Run
`timeout 90 "$b/m0"`, then `timeout 180 "$b/home" "$b/ngc_ipc_test_peer.exe"`
with private TMPDIR. See m0.log, home.log and ordering.log. The
one-slot trials used `clang++ -O3 -std=c++23 -Isrc/include "$b/testwake.cpp" -o "$b/testwake"`
and `timeout 6 "$b/testwake"` (testwake.log, green-wake.log).
See red.log, green.log, forced-red.log, forced-green.log and forced-home.log.
The scoped IPC gate uses `bash "$b/forced.sh" "$b"` then
`timeout 90 "$b/forced" "$b/ngc_ipc_test_peer.exe"`. Extra profiling
used profile.py after instrument.py, profile.sh and analyze.py.
See dense-red.log, dense-green.log, retry.log, history.log and decision-recheck.log.

The worker oracle matched both historical schedules and Legacy where
applicable across 16 cases, 1,374,056 activations, 1,374,202 closures,
seven resumes, 25 rests and 24 restarts. Both Z controls ended
PlanningFailed at rest with empty queues and zero tickets. See
`$d/{hashes,results.csv,negative.log,controls.csv,comparison.log}`.
The retained scripts expand the following commands, including both
comparators, reduce.py and summary.py. Raw child logs, metadata, traces
and CSVs are under `$b/perf`. See also summary.log and report.log.

```bash
scripts=build/release81-step5-5ZnTcH
cmake --build "$b" -j8
t=tools/atomic_planning_bench81
bash "$t/decision.sh" "$b"
bash "$t/build.sh" "$b"
bash "$scripts/oracle.sh" "$d"
bash "$scripts/bench.sh" "$b"
bash "$scripts/final.sh" "$b"
```

After measurement the rebuild and consecutive suites passed 8/8,
21/21 and 21/21 (`after.log`, `release1.log`, `release2.log`).
Both full runs excluded `ngc_mesa_backend_configuration`.
Decision 15 passed separately. Git whitespace checks passed and
PathTempo remained clean.
