# Phase 8.1 step 3 — Linux Release benchmark

NGC `0ed08d9`, PathTempo `4bc4b55`, ABI 15. The configured physical
target was built only. All Machine measurements use the ordinary Linux
test peer. No hardware, RT scheduling, deadline injection, host changes
or optimization. This gives no physical, worst-case or RT guarantee.

## Step 4 priorities

**Fix duplicate activation of N87830 before optimizing recovery.**
The frozen matrix passed, but a serial 1002_3d failure led to a
reproducible correctness case. Keep the accounting rejection intact.
The worker reduced control delay, with mixed results for throughput.
The following priorities reflect the measured costs.

1. **Shorten demand queue residence during planning.** Keep the worker
   as the comparison point for control latency. Sync kept Stop queued for
   over 220 ms during an active solve. Compare a bounded opportunity
   to service commands against worker dispatch, preserving ownership
   and the fence. This is independent of the E-stop path.
2. **Investigate dense IPC delivery and recovery retention together.**
   Try draining a bounded batch of ready ordered effects per service
   pass. Track delivery age, control latency, alternatives and retained
   pieces. Reproduce the four delayed failures without changing limits.
3. **Profile the repeated gentle searches and final proof.** They use
   about .8 s for only 1.8 s of executed time. Measure repeated work on
   unchanged input before changing scheduling or reuse. Keep every proof.
4. **Measure pacing and presentation separately.** Exact commands wait
   much longer for activation than compilation. Full Rosette shows high
   RSS, significant obsolete work and variable supply recovery. Isolate
   polling and refill costs before selecting a default schedule.

## Correctness and outliers

The separate oracle in `build/validation81-bench-U4oprs` matched the
fixture manifest, both 7.9 references and Phase 8 for 32/32 trials.
See hashes, results.csv, comparison.log, comparison8.log and controls.csv.
It checked six coordinates, activation ownership, closure order,
stationary completion, ticket drain and fences. Totals were 2,748,112
activations, 2,748,404 closures, 14 resumes, 1,052 supply rests and
1,050 restarts. Both Z-limit controls produced the expected protected
failure. The focused suite passed 8/8 before and after. Both consecutive
permitted suites passed 21/21, matching step 2. The Mesa backend
configuration launch was excluded throughout.

**Performance 015** stopped at 788.735 executed seconds with
`invalid selected planning window effect` after window 206 activated,
563 entered versus 562 completed chunks, 17,470 of 17,670 closures,
Stopped fence, zero queue, velocity, acceleration and tickets.
It restarted from window 202. Successful sync trial 018 restarted
from 203. Four more full 1002_3d runs linked against the original
libraries and four with private accounting rejection details all
passed, as did 12 section checks at 40x and 50x.

The [controlled section replay](../tools/atomic_planning_bench81/decision.py)
withheld a successor at moving decision 15 and allowed refill after
restart. All three uninterrupted controls completed with the same 2,253
block IDs. All three forced runs rejected a second activation of logical
command 2149, N87830. Window 29 chunk 82 marker 2273 and window 30 chunk
84 marker 2275 both claimed it. See `decision15/{through,rest}{,2,3}/log`
in the Release tree. The restart and next three solves had 822, 703,
441 and 91 timing pieces, matching trial 015. The original trace lacks
per-marker IDs, so the link to that failure is probable.

Inspect [PreparedRollingSplit::suffix](../src/include/machine/TrajectoryPlanner.h)
first. It builds the moving suffix without prior commands, while stop
remainder construction supplies prior commands to suppress activation
already owned on the left. This is a hypothesis about the source of
the duplicate. Early private replay attempts in cam, decision and
decision-final held the simulated clock too long or selected the next
decision. Only decision15 supplies the matched controls.

For exact, section, linear, gentle and 3600, mean wall per schedule
differed by at most 11 ms between the uninstrumented and traced runs.
These were separate series. On 100k with original libraries, 10 ms
polling produced 12, 3, 0 and 2 rests in run order versus zero in all
four 100 ms runs. Wall ranges overlapped (12.48–12.94 vs 12.49–12.55 s).
[Snapshots](../src/include/machine/MachineSessionManager.h) copy completed
blocks under lock. This makes observer load plausible. The existing
maximum Simulation tick elapsed reading was 50–59 ms on 100k and
386–392 ms on full. Those readings include host stalls and Simulation
work. Neither cause nor a servo execution bound was established.

## How to read the measurements

- Ryzen 7 7700X, 30 GiB, Linux 6.18.40-rt6, SCHED_OTHER, inherited CPUs
  0–5 and 8–13, Clang 22.1.8, Ninja Release `-O3 -DNDEBUG`. One-minute load
  at launch ranged from 1.33 to 3.93. Each child has its own directory, frozen configuration, autoload and tool table.
  Spatial planning, velocity-targeted banded fairness, 5 s lookahead,
  1 ms servo period. Simulation wakes every 10 ms for 10, 30 or 500
  ticks with accelerated refill coordination. The peer ticks independently.
  Exact commands compile synchronously in both arms.
- Separate processes run serially without builds, CTest or other trials.
  Each series starts with one excluded pair, as does each new target in
  delivery and control. Each fixture starts sync then worker, reversing
  each pair. Two pairs unless noted. There were 252 measured runs,
  247 successes including intentional Stops,
  121 complete pairs and 18 excluded warmups. Small sample ranges describe these
  observations only. Quantiles use the higher adjacent sample.
- Wall runs from just before start through visible completion including
  pauses and polling, excluding setup and join. Poll every 10 ms, 500 ms
  on full, 250 us for control or while starving. Simulation executed
  seconds sum the core's per-tick program time. Machine has no such
  counter. Solve time sums elapsed attempts including misses, with worker
  time inside the job excluding dispatch and collection. These times
  overlap playback. Process CPU includes all threads and setup.
- The [private probe](../tools/atomic_planning_bench81/instrument.py)
  records steady-clock timestamps outside the servo path. Reservation
  attempt to observed commit includes staging, verification and replies.
  Commit to observed activation includes predecessor travel. Supply rest
  to restart uses matching predecessor IDs at frontend observation, so
  neither measures exact tick timing. IPC delivery pairs the peer's
  successful route push with proxy delivery by sequence. A push timestamp
  can trail actual visibility. Snapshot polling, tracing, CPU contention
  and presentation copying can change route choices.

## Matched Simulation playback

Wall ranges and mean executed and solve seconds for successful children
only. The latter two columns show sync / worker. At 50x there were
two pairs per fixture. Only pair 2 on 1002_3d completed in both arms.

| Fixture | Sync wall s | Worker wall s | Executed s | Solve s |
| --- | ---: | ---: | ---: | ---: |
| 32 exact lines | .654–.655 | .655–.656 | 1.28 / 1.28 | .001 / .001 |
| 1001 | 2.217–2.226 | 2.228–2.238 | 88.26 / 88.26 | .047 / .048 |
| section | 1.848–1.848 | 1.846–1.849 | 74.26 / 74.26 | .225 / .217 |
| 1002_3d | 16.518 | 16.534–16.546 | 789.97 / 789.96 | 1.971 / 1.973 |
| adaptive | 4.707–4.731 | 4.623–4.626 | 211.59 / 211.59 | .357 / .357 |
| adaptive_pockets | 4.019–4.048 | 3.977–3.982 | 177.94 / 177.94 | .352 / .351 |
| linear | .353–.365 | .363–.374 | 1.59 / 1.59 | .163 / .155 |
| gentle | 1.311–1.320 | 1.359–1.443 | 1.80 / 1.80 | .803 / .790 |
| 3600 | 4.725–4.744 | 4.723–4.739 | 215.88 / 215.88 | .316 / .313 |
| 100k | 12.514–12.733 | 12.511–12.672 | 586.26 / 586.35 | 1.057 / 1.043 |
| full | 108.939–112.501 | 107.247–107.822 | 4749.21 / 4751.49 | 10.579 / 10.022 |

The 43 successful 50x trials collected 2,253 / 2,534 attempts and
committed and activated 1,953 / 2,161 windows. The samples differ in mix
because one sync run failed. Median, p95 and maximum solve times were
14.61, 18.24, 249.57 ms sync and 13.57, 16.83, 253.06 ms worker.
Only the four gentle final solves exceeded 40 ms. Each followed 61
unsuccessful searches costing about .55 s combined. The 33-packet
publication then took 79–81 ms. At 1x, 3x and 50x mean gentle wall times
were 3.020 / 3.208, 1.849 / 1.971 and 1.316 / 1.401 s.

Linear had 23 moving successors and zero alternatives at 1x in both arms
(1.099 s mean wall). At 3x mean wall was .530 / .585 s with 5 / 7
alternatives. Each 50x run took 11 alternatives, restarted 10 times
and closed the exhausted chain at rest. Median observed restart delays
were 28.4 / 29.2 ms. Exact motion at 50x still spent a median 8.47 ms
from commit to observed activation per command in both arms, despite
median solves below .03 ms.

### Full Rosette

The worker finished 1.12 and 5.25 s earlier in these pairs. Throughput
was about 10,838 / 11,160 completed blocks per wall second and
58 / 61 commits per elapsed solve second. The 1,225 commits in each arm
all activated. Across two runs each, 1,008 / 982 moving successors and
209 / 235 alternatives were selected. Every supply rest restarted.
For 1,358 / 1,423 solves, p50 and p95 were 15.82 and 18.14 ms /
14.97 and 16.72 ms. Median publication took 2.64 / 2.73 ms and median
commit to activation took 10.83 / 13.03 ms. Rest to restart p50, p95,
max were 9.03, 42.30, 66.72 ms / 27.45, 38.76, 74.58 ms.

Sync discarded 133 candidates after 2.20 s of solves. Worker classified
197 attempts as obsolete at collection, totalling 1.85 s including
cancelled searches. Only 47 produced obsolete candidates. Dropping work
earlier did not eliminate recovery costs. Process CPU ranged from
125.7–134.1 / 112.4–114.0 s. Geometry preparation reported about 26 s
per run. These overlapping totals cannot identify a single critical path.

## Control during solves

Three pairs per row. Values are median milliseconds in sync / worker
order. Queue runs from insertion to dispatch. Ack runs from local demand
publication or peer forwarding to the first matching snapshot. Rest runs
from API entry to the first matching stationary Held observation with
zero active joints, zero velocity and acceleration and, for Stop, no queued motion.
Simulation uses the frontend reader, IPC the peer bridge. Visible ends at
Paused or Stopped. Medians are independent.

| Target and request | Queue | Ack | Rest | Visible |
| --- | ---: | ---: | ---: | ---: |
| Simulation gentle Hold | 219.76 / .005 | 3.44 / 7.46 | 221.33 / 7.47 | 221.94 / 8.59 |
| Simulation gentle Stop | 218.56 / .006 | 7.20 / 5.87 | 225.76 / 5.88 | 229.65 / 13.01 |
| IPC gentle Hold | 218.25 / .006 | .63 / .78 | 218.64 / .93 | 220.65 / 2.16 |
| IPC gentle Stop | 222.05 / .006 | .47 / .49 | 222.56 / .53 | 228.15 / 10.39 |
| Simulation moving Hold | 8.22 / .007 | 7.98 / 6.87 | 407.08 / 236.41 | 407.45 / 237.10 |
| Simulation moving Stop | 8.51 / .008 | 8.36 / 7.21 | 66.97 / 27.31 | 68.95 / 28.39 |
| IPC moving Hold | 8.72 / .006 | .47 / .78 | 325.12 / 54.94 | 326.08 / 56.64 |
| IPC moving Stop | 8.50 / .007 | .78 / .31 | 42.41 / 11.41 | 45.55 / 14.46 |
| Simulation recovery Hold | 14.72 / .005 | .17 / 3.37 | 15.32 / 3.38 | 16.02 / 4.36 |
| Simulation recovery Stop | 14.45 / .016 | .43 / 4.06 | 14.93 / 4.08 | 24.07 / 4.93 |

Each process ran one epoch. Generation and mode link demands and
snapshots. API to enqueue was at most 1.31 us and dispatch to publication
at most .43 us. The longest queue waits were 225.78 / .017 ms.
For 24 IPC requests, publication to peer forwarding took .089 ms
median, .150 ms max. Frontend observation followed peer rest by
.688 ms median, 1.055 ms max. These include mailbox and scheduling
time. The snapshot tests check mode, generation and motion. The
controller independently checks acceptance and epoch.

The stationary gentle request arrived 30 ms into the ended search.
Worker Hold left about 217–221 ms of work after publication, while Stop
ended the solve in a median 2.4–2.8 ms. Moving requests targeted an
active successor solve with positive displayed speed on supply. Both
sets ran at 1x. Braking depends on the state when demand takes effect.
For example IPC moving Hold took 55–81 ms to observed worker rest and
325–342 ms synchronously. The snapshots can skip ticks and cannot date
the start of braking. Recovery requests targeted the restart solve on
linear at 50x. All Holds explicitly resumed to completion. All Stops
sealed Stopped and rejected Resume before join.

## IPC and bounded storage

Ordinary 1x trials, four runs per target in the delivery series. Mean
Simulation / IPC wall was 1.934 / 1.563 s on exact, 1.925 / 1.842 s
on mixed MDI and 2.178 / 2.168 s on supply. The MDI input combines
M3, exact motion, M5, G64, G38.3 and an exact exit to X1.3.
Simulation derives synthetic contact from target and tool offsets.
The peer triggers 0.5 units before target. Differing contact and clock
policies preclude attributing wall differences to IPC alone.

- Exact median publication was .013 / 2.133 ms and subsequent activation
  8.477 / 2.119 ms over 128 windows each. IPC reservation alone took
  1.060 ms median. Supply published 48 windows per target at median
  1.46 / 3.22 ms. All 11 moving decisions per run continued. Separately,
  deferring planning after the first IPC commit until visible supply hold
  produced one rest and restart in each of four trials, with 24–29 ms
  observed restart delay and 2.340 s mean wall. All reached X2.
- Across delivery and pressure, ordinary IPC linear took 2.71–2.74 s
  sync and 2.45–2.48 s worker. Each of 12 runs selected 3–4 alternatives.
  Both schedules averaged 3.83 obsolete candidates and as many rejections
  per run. Publication median / p95 was 7.48 / 18.17 ms for 127 commits.
  Route delivery median / p95 was 67.75 / 86.16 ms over 26,649 events,
  versus .64 / 3.89 ms for 4,280 supply events. Both rings reached
  capacity on linear. The [proxy](../src/WindowFrontendBackend.cpp)
  returns one delivery per service call and the [host](../src/include/machine/MachineSessionManager.h)
  can wait one servo period on no pump progress. Median linear delivery
  spacing of 1.060 ms times 64 gives 67.84 ms, consistent with sustained
  backlog. Transport copy time alone was not isolated.
- A separate stress arm sleeps 100 ms once in the NRT reader at the
  first pending route. This also delays other program service. Linear
  failed on 3/6 sync and 1/6 worker versus 0/12 without delay. All four
  hit 16,611–16,995 charged timing pieces after one rest, zero restarts,
  and ended PlanningFailed at zero velocity, acceleration, queue and
  tickets. See delivery 037,040 and pressure 012,014. The same test on
  a 1,500-line prefix passed 8/8 delayed and 8/8 ordinary, peaking at
  16,324 pieces delayed. This is schedule sensitive. The
  [capacity check](../src/WindowPlanningCoordinator.cpp) charges later
  slices and retained moving and stop geometry for active and prospective
  windows. The limit applies across those representations.

| Resource | Static limit | Observed high water in successful performance, delivery and pressure runs |
| --- | ---: | ---: |
| Live tickets | 2 | 2 |
| Chunks per window including alternative | 40 | 33 |
| Retained timing pieces | 16,384 | 16,324 |
| Retained command records | 32,768 | 17,888 |
| Later messages | 128 | 66 |
| Charged history bytes | 67,108,864 | 44,930,304 |
| IPC uploads / route events | 8 / 64 | 8 / 64 sampled before pop |

Each PlanChunk is 98,408 bytes. The shared region is 1,004,288 bytes,
including 909,312 for window channels. Peak RSS from getrusage includes
allocator and presentation history, snapshots and the probe. Linux can
carry a pre-exec high water from fixture hashing, visible as a roughly
55 MiB floor. The pressure series streams hashes to avoid it. Four
repeats per target there measured exact at 18.6–19.0 MiB Simulation and
19.2–19.3 MiB frontend plus 16.5–16.6 MiB peer. Supply used 32.8–32.9
and 32.2–32.6 plus 16.3–16.8 MiB respectively. Peer CPU was .102–.108 s
for supply versus .205–.215 s frontend. Process peaks need not coincide
and can include shared pages. Full Simulation reached 4.36 GiB with
roughly 30 MiB charged history. No allocation breakdown or locked-memory
claim follows.

## Evidence and replay

Private Release tree `build/release81-bench-2po28Q`. See `host`,
`build.log`, `before.log`, `after.log`, `release1.log`, `release2.log` and
`perf/{rows,samples,controls,paired,trials,distribution,latency,pooled}.csv`.
Each `perf/series/NNN-*/` contains the input, log and meta with PID,
hash, load and process boundaries. PID traces are nanoseconds in a
common monotonic domain. The original 12 smoke exits of 4 came from
requesting power-off after join already powered off. The corrected pilot
had one delayed IPC capacity failure. Neither set enters the tables.
A light runner filename collided with its output directory before any
trial started. The rerun used distinct names. Raw data stays private.

From the NGC root with the original files, Python 3.11+ and pandas for
summary only. Run the [Phase 8 oracle recipe](atomic_planning_phase8.md#reproduction)
through controls comparison in a separate fresh tree between the initial
CTest and benchmark build. The oracle's parallel wall times have no role
in the benchmark. Use both frozen matrices for correctness.

```bash
set -e
b=$(mktemp -d build/release81-bench-XXXXXX)
focus='^ngc_(tests|window_pool_tests|window_transport_tests|production_executor_tests|emergency_stop_tests|ipc_window_tests|ipc_window_manager_tests|ipc_tests)$'
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$b" -j8
ctest --test-dir "$b" -R "$focus" --output-on-failure --output-log "$b/before.log"

# Run the separate oracle here. Its d variable names the validation tree.
t=tools/atomic_planning_bench81
python3 "$t/check8.py" "$d/results.csv"
bash "$t/build.sh" "$b"
series=(delivery control performance pressure light reject poll)
for name in "${series[@]}"; do
    python3 "$t/run.py" "$b/perf" "$name" "$name" > "$b/$name.log"
done
python3 "$t/reduce.py" "$b/perf" "${series[@]}"
python3 "$t/summary.py" "$b/perf"
cmake --build "$b" -j8
set +e
ctest --test-dir "$b" -R "$focus" --output-on-failure --output-log "$b/after.log"
for i in 1 2; do
    ctest --test-dir "$b" -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log "$b/release$i.log"
done
git diff --check
# Separate untimed reproducer. Expect exit 1 on this revision.
bash "$t/decision.sh" "$b"
tail -10 "$b/decision15/rest/log"
```
