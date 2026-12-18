# Phase 8.1 step 4 — Ordinary planning and recovery

Review base NGC `98036e7`, PathTempo `4bc4b55`. Linux Clang Release,
ABI 15. Built both endpoints including the configured physical target.
Only Simulation and the ordinary hardware-free Linux peer ran. No physical
commissioning, configured RT scheduling, deadline experiment or Windows test.

## Review units

1. **Activation ownership.** The fresh baseline passed 8/8. The forced
   decision 15 replay rejected logical 2149 (N87830) on window 30, marker
   2275, after window 29, marker 2273. The normal pool regression failed
   before the fix. The moving suffix now uses the prefix's activation
   stations even when stop feasibility runs first. This removes duplicate
   ownership while retaining the referenced command and its completion.
   Accounting rejection is unchanged. The regression freezes simulated time
   at moving exits until refill except at the forced decision. It checks
   N84270 at rest, one N87830 activation, ordered block histories, the
   stationary endpoint, tickets and Completed fence. The original timed
   015 failure still has no marker trace.
2. **Worker ownership.** One session thread, started on demand, handles exact and G64
   candidates across stationary handoffs. Only the front exact command is
   copied into a job. Activation consumes the original. The session collects
   allocation progress even on obsolete results, publishes, promotes and
   drains. Completion wakes the host with a readiness predicate and the
   existing timed retry. Stop can signal cancellation while compilation is
   pending. The worker never publishes demand or selected effects. Tests
   block both exact and G64 jobs through demand acknowledgement and check
   settlement separately.
3. **IPC and recovery.** The old pressure 014 trace jumps from an
   801-piece moving solve to a 5,760-piece restart. A committed upload
   could outlive the candidate after alternative selection. It blocked
   solving but allowed read-ahead. The coordinator now defers the
   inspected slice until disposition. A regression exercises that interval.
   The driver makes up to 16 delivery passes while consuming IPC routes,
   applying each before rechecking the proxy. The pressure test checks that
   a pass delivers multiple ordered activations within this bound. The
   ring sizes, return path, dependency counters, capacity limits, protected
   failures and fence rules are unchanged.
4. **Repeated searches.** After an unsuccessful initial search, combine
   up to four already available slices. An empty channel, chain end,
   moving entry or restart does not wait for a batch. The dense-history
   test covers the search count with continuous input and verifies the
   same 33 packets and 2,100 activations. Every accepted route still
   requires full proof.

## Validation and evidence

All paths below are under `build/`. The Release tree is
`release81-step4-VonSYH`. See before.log, decision15/{through,rest}/log,
red.log, green.log, forced-worker/log and decision-fixed.log. Both replay
schedules passed after the ownership fix. The private pre-migration oracle
`validation81-step4-fkPgPB` matched 32/32 frozen outcomes and both
protected Z failures. Both validation trees matched the fixture manifest.
The first worker test run exposed a 100-poll assumption in the control
fixture. Waiting for observed motion with a deadline passed the core rerun.
The intermediate IPC suite passed 4/4 and the dense pool rerun passed.

The worker-only oracle `validation81-step4-lYKjFd` ran 16 distinct
fixture/rate combinations, matching both frozen schedules and Legacy
where applicable. See results.csv, controls.csv, negative.log and hashes.
It checked 1,374,056 activations, 1,374,202 closures and seven resumes.
There were 342 supply rests and 341 restarts. Both Z controls failed as
expected with PlanningFailed, rest, no queue and no live tickets.

**Release tests.** The final consecutive suites passed 8/8, 21/21 and
19/21 (after.log, release1.log, release2.log). The last run timed out
waiting for Simulation M0 and reported IPC homing backend fault 2
(`INVALID_EXECUTION_STATE_FAULT`). The M0 fixture contains only alert,
pause and print. The configured IPC fixture homes before ordinary program
execution. Neither failure identifies a planning job. Both tests passed
on immediate rerun (recheck.log). A further full suite passed 21/21
(release3.log). The causes remain unresolved.

## Measurement method

Each pair runs the committed step 3 worker arm and current worker in
alternating order. The baseline compiled exact commands synchronously.
The baseline binaries were copied from `release81-bench-2po28Q/perf`
to the fresh Release tree's base directory. Old source and harness are
available together at `98036e7`. No historical schedule runs in the
current product. Each child has a private directory, input hash and
configuration. Runs are serial with builds, oracle and CTest idle. The
first pair per series (per target in delivery and control) warms up
separately. Rates, polling, trace units and wall boundaries follow the
[step 3 method](atomic_planning_phase81_benchmark.md). Current tracing
also measures post-to-worker dispatch and total time inside snapshot
calls. These include scheduling and lock waits. Uninstrumented polling
trials use both versions' original libraries.

## Paired results

The first worker build uses the prefix command records for ownership.
The later station optimization is evaluated separately below. See
`perf/{rows,samples,controls,paired,trials,distribution,latency,pooled}.csv`
and each series' numbered directories containing log, meta and PID traces.
Of 236 measured children, 235 succeeded, including intentional Stops.
There were 117 complete pairs plus 16 excluded warmups. Delivery 037
reproduced the baseline delayed-reader failure at 17,379 charged pieces,
one rest, no restart and PlanningFailed. All current trials succeeded.

**IPC.** Across delivery and pressure, six ordinary linear trials per
version took 2.429–2.487 s baseline and 1.088–1.099 s current. Median
route delivery fell from 67.72 to 0.58 ms, p95 from 70.00 to 1.33 ms.
Sampled route/upload maxima fell from 64/8 to 9/4. With the one-time
100 ms NRT delay the route ring still filled. All six current runs
restarted once, finished in 1.138–1.149 s and charged at most 2,116
pieces, also the ordinary peak. Five successful delayed controls took
2.558–2.659 s. All short prefixes passed. At 1x, mean IPC wall for
exact, mixed MDI with probe, supply and intentional starvation was
1.560/1.429, 1.847/1.822, 2.174/2.165 and 2.339/2.329 s
(baseline/current). Both starved pairs restarted.

**Simulation.** Two pairs per 50x fixture. Mean seconds below. Solve time
overlaps playback. The 32 exact commands spent a median 0.009 ms waiting
for worker dispatch, 0.020 ms compiling and 9.53 ms from commit to observed
activation. Playback and activation pacing still dominate.

| Fixture | Baseline wall | Current wall | Current executed | Current solve |
| --- | ---: | ---: | ---: | ---: |
| exact | .655 | .655 | 1.28 | .001 |
| 1001 | 2.233 | 2.226 | 88.26 | .048 |
| section | 1.842 | 1.853 | 74.26 | .220 |
| 1002_3d | 16.540 | 16.534 | 789.96 | 1.949 |
| adaptive | 4.624 | 4.627 | 211.59 | .360 |
| adaptive_pockets | 3.991 | 3.977 | 177.94 | .347 |
| linear | .368 | .368 | 1.59 | .154 |
| gentle | 1.370 | 1.365 | 1.80 | .910 |
| 3600 | 4.712 | 4.721 | 215.88 | .305 |
| 100k | 12.741 | 12.529 | 585.95 | 1.025 |
| full | 111.076 | 106.999 | 4749.93 | 9.907 |

Full Rosette wall ranged from 110.80–111.36 to 106.70–107.30 s.
Across the two runs per version, supply rests fell from 329 to 217,
obsolete candidates from 75 to 36 and median observed restart delay
from 28.53 to 23.52 ms. Snapshot calls took 5.74–5.79 s total per
current run, up to 66.1 ms each. Peak RSS remained 4.36 GiB. On
uninstrumented 100k, current runs had zero rests at both 10 and 100 ms
polling while baseline had 13 and 2 at 10 ms and 2 and 1 at 100 ms.
Small samples and different route choices limit attribution.

Current high waters were 2 tickets, 33 chunks, 8,397 timing pieces,
17,930 command records, 66 messages and 32,511,915 charged bytes.
Process RSS includes allocations outside charged history.

**Response.** Three pairs per request. Current medians in milliseconds.
Queue measures insertion to dispatch, ack measures publication or peer
forwarding to matching snapshot, braking measures ack to stationary
observation, and visible starts at API entry. IPC uses peer acknowledgement.
The maximum current queue was .0185 ms. A stationary Hold left a median
222–223 ms of planning after demand publication. Stop cut that to 2–3 ms.
All Holds explicitly resumed. Stops rejected Resume and drained.

| Target and job | Request | Queue | Ack | Braking | Visible |
| --- | --- | ---: | ---: | ---: | ---: |
| Simulation gentle | Hold | .007 | 4.45 | 0 | 5.55 |
| Simulation gentle | Stop | .006 | 5.93 | 0 | 11.06 |
| Simulation moving | Hold | .007 | 6.97 | 229.45 | 237.61 |
| Simulation moving | Stop | .006 | 7.53 | 20.07 | 28.97 |
| Simulation restart | Hold | .006 | 4.09 | 0 | 4.34 |
| Simulation restart | Stop | .005 | 3.55 | 0 | 11.07 |
| IPC gentle | Hold | .007 | .16 | 0 | 1.23 |
| IPC gentle | Stop | .007 | .47 | 0 | 9.20 |
| IPC moving | Hold | .007 | .47 | 65.99 | 68.16 |
| IPC moving | Stop | .008 | .16 | 14.08 | 17.57 |

## Final station optimization

The first fix reduced gentle's 61 misses to 44–46 at 50x but increased
mean solve time from .779 to .910 s. Constructing the prefix to test
suffix ownership copied geometry even on rejected suffix-first attempts.
The final version excludes the preceding pieces' stations, including the
split left piece, directly. The source record still gates eligibility.
The stop remainder uses the same rule. No proof or activation check was
removed.

The fresh final oracle in `validation81-step4-lGWTSm` again matched
all 16 cases against both schedules and Legacy, including full Rosette,
and both negative controls. It observed 381 rests and 380 restarts.
The decision replay and pool test passed again. The final paired subset
is in `stations/perf/refine` with CSVs in `stations/perf`. Four excluded
warmups, 36 measured trials. All 18 current trials succeeded. Both
delayed linear baselines failed protected at 16,611 and 17,379 pieces
(trials 029 and 032). Both current runs restarted at a peak of 2,116.
Section and 1002_3d mean wall differences were at most .011 s. The full
serial Rosette numbers above apply to the first worker build only.

| Gentle | Baseline wall s | Final wall s | Baseline solve s | Final solve s |
| --- | ---: | ---: | ---: | ---: |
| 1x | 3.130 | 2.864 | .779 | .659 |
| 3x | 1.952 | 1.668 | .793 | .673 |
| 50x | 1.401 | 1.108 | .794 | .674 |

Each row averages two pairs with 1.803 executed seconds. At 50x the
final runs took 1.098–1.118 s with 47–49 misses. The final proof still
took about .25 s. The number of available messages at retry varies.

## Remaining costs and reproduction

The session still loads working geometry, measures traversal, charges
history and stages packets. Pool commit verifies executable payloads
and associations synchronously. IPC peer verification, publication
replies and stationary handoffs can delay refill. Presentation updates
and snapshot copies of completed blocks and line flags share the host
mutex. The worker wake is advisory with a timed retry. None of these
measurements bounds control latency or proves physical readiness.

Use the [Phase 8 recipe](atomic_planning_phase8.md#reproduction) with
`for mode in worker` and the current comparator, followed by
`python3 tools/atomic_planning_bench81/check8.py "$d/results.csv"`.
Use fresh directories, the original fixture inputs and the retained
step 3 worker binaries. For the final subset substitute `series=(refine)`.
The private decision scripts for the failing baseline belong to
`98036e7`. The current replay executes the normal regression directly.

```bash
set -e
b=$(mktemp -d build/release81-step4-XXXXXX)
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$b" -j8
t=tools/atomic_planning_bench81
bash "$t/decision.sh" "$b"
old=build/release81-bench-2po28Q/perf
mkdir -p "$b/base/bin"
cp "$old"/bin/ngc_{simulation_diagnostic,ipc_test_peer.exe} "$b/base/bin/"
cp "$old"/*-probe "$b/base/"
bash "$t/build.sh" "$b"
series=(delivery pressure control performance poll light)
for name in "${series[@]}"; do
    python3 "$t/run.py" "$b/perf" "$name" "$name" >"$b/$name.log"
done
python3 "$t/reduce.py" "$b/perf" "${series[@]}"
python3 "$t/summary.py" "$b/perf"
cmake --build "$b" -j8
set +e
focus='^ngc_(tests|window_pool_tests|window_transport_tests|production_executor_tests|emergency_stop_tests|ipc_window_tests|ipc_window_manager_tests|ipc_tests)$'
ctest --test-dir "$b" -R "$focus" --output-on-failure --output-log "$b/after.log"
for i in 1 2; do
    ctest --test-dir "$b" -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log "$b/release$i.log"
done
```
