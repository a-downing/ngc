# Atomic planning windows, Phase 1 review

[Accepted design](atomic_planning_windows.md) ? [Measurements](atomic_planning_phase1.csv) ? [Protocol and test budgets](atomic_planning_protocol.md)

The [Phase 1.5 search results](rolling_proof_search.md) cover the subsequent planner optimization. This report characterizes NGC 27ab648. No slot, restart, branch protocol or new planning behavior is implemented. The legacy executor still requires individual continuations. The [Phase 2 report](atomic_planning_phase2.md) describes how the planner now retains both routes.

## Findings

**The full Rosette run completed 611 windows without a spontaneous fault.** Of 610 moving prefixes, 315 exceeded eight chunks on the normal path alone and 465 exceeded eight when paired with the winning proof. At window 144 the nine-piece probe failed and the 249-piece retry won. Its eight normal chunks and six stopping chunks together carried 3,141 markers. Use this as a future starvation fixture. The provisional adjacent-window event requirement peaked at 5,214 across the run, even though the draining legacy queue peaked at only 433 observed entries.

- A 350 timing-piece target is a poor upper bound on storage. A single terminal plan for 2,100 gently turning lines used **33 chunks** and 2,100 markers. Even without control traffic, the provisional event model requires 2,200 entries through rest. The current core holds 2,104.
- The straight and curved fixtures differ only in their coordinates. The straight case made 23 moving cuts. On the curve, all 1,480 candidate attempts failed on one side or the other. It eventually compiled the ended chain as one terminal plan. This is a successful execution with expensive preparation. It does not demonstrate that any earlier cut is impossible.
- A successful stop proof can belong to a failed prefix. Counting every successful probe as resident would exaggerate required storage and understate temporary work. Keep the two populations separate when sizing.
- Eight accepted packets can run out inside one planned prefix. A later packet can enter ingress after stop selection and still be unusable. Event pressure can also prevent delivery of the fault event itself.
- A feasible on-path stop can coexist with an infeasible independent tail. Keep the current protection and rejection until a separate review.

## Measurement conditions

Windows x64, Clang 22.1.0 Release, Ninja, PathTempo 55547dd, Ruckig 1be60cc. The branch was two commits ahead of origin/main with no tracked diff. The untracked metric Rosette input matched the [documented SHA-256](program_benchmark.md#rosette-short-entity-streaming-benchmark). The isolated Simulation copies used +75 mm Y and -10 mm Z. The prefixes retract to Z-5 mm as documented. The older local window-check copies ended at Z-15 mm, which accounts for a difference in rapid motion. No source program or operator store was changed.

One run per cell. Rolling Spatial, velocity-targeted smoothing, five-second lookahead, 1 ms servo, 10 ms scheduler. The gentle fixture uses the dense fixture's 2,100 steps, G20, G64 P0.00001 and F180. For i = 1 through 2100, t = i / 10000, X = sin(t), Y = 1 - cos(t), rounded to 12 decimal places in inches. This is a one-inch radius tessellated arc, with no G2/G3 shortcut.

The accelerated runs use 50x through program end. The separate 1x runs use a **20 program-second observation limit** to compare startup and refill, completing both short fixtures. The diagnostic then requests Stop. The six truncated rows are marked Stopped. They say nothing about steady-state behavior later in those programs. The sets ran in separate directories with some overlap and concurrent build activity. Trace writes, OS scheduling and diagnostic sampling affect latency. These are observations from a busy development host, unsuitable for deadline certification.

## Results by playback rate

### 50x complete programs

Motion is planned program time. Search is cumulative elapsed time in unsuccessful rolling calls returning without publication. Suffix includes failed and successful probes and overlaps planner time. The two failure columns count individual compilations. The CSV also reports failed compilation time and both published and suffix tail costs.

| Input | Motion s | Planner s | Max window ms | Search s | Suffix ms | Suffix failures | Prefix failures |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 30k 3600 | 215.884 | 0.600 | 33.9 | 0.00000 | 6.19 | 0 | 1 |
| 30k 1828.8 | 215.377 | 0.603 | 35.8 | 0.00000 | 5.17 | 0 | 0 |
| Adaptive | 207.767 | 0.509 | 58.0 | 0.00016 | 18.27 | 14 | 5 |
| Pockets | 174.094 | 0.674 | 42.9 | 0.00007 | 108.54 | 24 | 9 |
| Dense line | 1.044 | 0.540 | 26.7 | 0.00000 | 227.57 | 0 | 0 |
| Gentle curve | 1.803 | 65.452 | 3089.4 | 62.36242 | 59404.18 | 1072 | 408 |
| 100k | 585.834 | 2.221 | 60.3 | 0.00000 | 33.90 | 14 | 1 |
| 1.2M | 4735.706 | 21.969 | 64.1 | 0.00000 | 283.95 | 26 | 1 |

Each high-water column is maximized separately. Combined counts pair only the winning proof with the published prefix, or charge a terminal normal alone. Trial counts in the CSV include successful discarded probes. No continuous chunk in these runs contained a scheduled output. The driver handles spindle commands separately.

| Input | Windows | Normal chunks | Stop chunks | Combined chunks | Combined markers | Route events | Adjacent events | Peak MiB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 30k 3600 | 23 | 6 | 1 | 7 | 1384 | 1406 | 2782 | 230.2 |
| 30k 1828.8 | 23 | 6 | 1 | 7 | 1381 | 1403 | 2782 | 230.2 |
| Adaptive | 14 | 6 | 1 | 7 | 176 | 198 | 332 | 142.9 |
| Pockets | 22 | 3 | 3 | 6 | 503 | 522 | 778 | 116.5 |
| Dense line | 24 | 2 | 2 | 4 | 200 | 213 | 308 | 25.6 |
| Gentle curve | 1 | 33 | 0 | 33 | 2100 | 2200 | 2200 | 153.2 |
| 100k | 75 | 7 | 1 | 8 | 1627 | 1652 | 3196 | 565.6 |
| 1.2M | 611 | 11 | 6 | 14 | 3141 | 3184 | 5214 | 4507.8 |

Route and adjacent event counts apply the [provisional ledger](atomic_planning_protocol.md#local-event-ledger) offline. Include the larger of the two when sizing. Ring peak below samples live legacy occupancy immediately after pushes. A concurrent pop can lower it. Min buffer is the smallest positive committed normal time at a snapshot refresh with a continuation-required active chunk. It includes queued work and excludes terminal-only states. The accelerated clock can wait. These numbers cannot establish supply guarantees.

| Input | Min buffer ms | Ring peak | Spans completed per tick | Markers per tick | Events per tick | Branches per tick | Worst tick us | Worst branch tick us |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 30k 3600 | 1843.21 | 224 | 2 | 1 | 4 | 1 | 352.3 | 11.6 |
| 30k 1828.8 | 1835.57 | 235 | 2 | 1 | 4 | 1 | 182.6 | 11.2 |
| Adaptive | 3859.61 | 25 | 4 | 2 | 8 | 2 | 104.9 | 79.7 |
| Pockets | 3104.29 | 146 | 2 | 2 | 8 | 2 | 162.3 | 160.4 |
| Dense line | 44.27 | 71 | 10 | 3 | 6 | 1 | 43.1 | 24.1 |
| Gentle curve | 302.71 | 70 | 6 | 2 | 5 | 1 | 75.6 | 22.3 |
| 100k | 1293.46 | 438 | 2 | 1 | 4 | 1 | 207.1 | 96.5 |
| 1.2M | 1664.68 | 433 | 2 | 1 | 4 | 1 | 549.0 | 86.6 |

### 1x observations

Elapsed is program time through completion or the requested stop, including braking. Planner time covers work performed during that observation, including read-ahead. Only the dense line and gentle curve support whole-program comparisons with 50x. Spontaneous underruns and discontinuity faults were zero across both sets of observations. The injected faults below are separate.

| Input | Elapsed s | Planner s | Max window ms | Min buffer ms | Ring peak | Worst tick us | Peak MiB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 30k 3600 | 20.010 | 0.131 | 38.0 | 10952.12 | 9 | 61.9 | 83.0 |
| 30k 1828.8 | 20.010 | 0.126 | 32.8 | 10952.12 | 9 | 71.1 | 84.8 |
| Adaptive | 20.041 | 0.158 | 79.5 | 22638.11 | 9 | 89.6 | 28.8 |
| Pockets | 20.021 | 0.142 | 81.1 | 15849.53 | 12 | 77.5 | 31.9 |
| Dense line | 1.044 | 0.649 | 41.6 | 26.31 | 91 | 92.0 | 26.0 |
| Gentle curve | 1.803 | 69.517 | 2374.2 | 72.71 | 32 | 248.2 | 155.2 |
| 100k | 20.030 | 0.134 | 35.3 | 10952.12 | 9 | 65.3 | 174.8 |
| 1.2M | 20.020 | 0.136 | 36.0 | 10952.12 | 9 | 352.3 | 1482.3 |

The full Rosette trace counted 1,200,001 normal markers including the plunge, 637 suffix compilations and 611 published plans. The CSV records timing pieces and commands in the prepared window at attempted cuts. Shallow bytes count vector capacities for command and piece objects only. They exclude nested allocations, shared curves and queued slices. The finalization estimate combines simultaneous chunk vector capacity and reserved execution items at their measured sizes, peaking at 6,495,192 bytes on the curve. Process peak is the maximum Windows peak working set observed at 50 ms polling intervals. It includes interpreter, file, geometry, diagnostics and presentation memory and cannot be attributed solely to planning.

## Why the gentle curve took 65 seconds

The first motion waited for the ended chain. Geometry processing took 83 ms and the final published compilation took 273 ms at 50x. Of 65.452 s of planner work, 59.404 s went to suffix compilation. Most of that was successful work subsequently discarded.

[Candidate selection](../src/include/machine/TrajectoryPlanner.h#L1184) keeps the first four eligible cuts and the last four as more geometry arrives. [Proof sizing](../src/include/machine/TrajectoryPlanner.h#L1236) uses the split velocity limit before trying reduced speeds. At 3 in/s, acceleration 10 and jerk 500, the initial target is 3 / 10 + 10 / 500 = 0.32 s. The entire 0.21-inch fixture has only about 0.07 s of nominal feed time. Even the short proof therefore consumes the entire available suffix. At the first cut that grew from 417 to 8,045 timing pieces. Reducing the trial velocity did not shrink the proof.

All 408 successful suffix solves belonged to four early cut locations at two trial speeds, 0.09375 and 0.046875 in/s. Every matching prefix failed. The sampled prefix diagnostic reported that the fixed ending velocity was not forward reachable. Later slices lengthened the suffix without extending the path before those early cuts. The straight fixture accepted its first cut at 0.1875 in/s and advanced.

Group successful TRACE proof records by the printed boundary XYZ, speed and acceleration magnitude, in arrival order, independently for each run. Excluding the first success per group leaves 400 repeat visits costing **54.181 s at 50x** and **57.561 s at 1x** by the outer probe timer. The groups characterize this monotone fixture only. The suffixes differ, and neither rounded coordinates nor a prior suffix outcome can establish equivalence. These times are costs observed on repeat visits, not guaranteed savings.

For a separately authorized experiment, measure prefix-first rejection against the existing order on the same candidates. It could avoid long proofs for impossible prefixes but also adds prefix work on the 1,072 attempts that currently fail the suffix first. Compare both costs, retain both proof gates and check selected boundaries and emitted motion. Investigate forward reachability independently before concluding that a legal moving cut exists.

## Proof traces

Values use internal inches and seconds. Each cut starts with the prepared geometry still owned by the rolling planner. The temporary compiler starts at epoch 1 with the requested boundary PVA and no end state. The trace records the probe before destruction. A moving record associates the last successful proof with a successful prefix. A normal record is emitted after the prefix verification gates. A normal record without a moving record is terminal. No pairing uses sampled GUI summaries.

**Short proof, Rosette 30k at 3600, first cut.** The collected window had 715 timing pieces and 2,617 commands. Prepared piece index 7, attempt 0, full cut speed. B was (-0.010189152418, 2.87963091632, -0.587851450437), speed 0.279229903348 and acceleration magnitude 1.86569090269. The three-piece stop compiled in 0.339 ms. Its single chunk carried seven normal execution spans, one padding tail execution span and 12 markers. S was (0.026190361649, 2.88343397968, -0.579083738683) at declared rest. The matching 350-piece prefix ended at B with five chunks, 677 normal execution spans, 40 independent tail execution spans and 1,189 markers. Combined payload was six chunks and 1,201 markers.

**Extended proof, Pockets, fourth cut.** The window had 722 timing pieces and 514 commands. At prepared piece index 66, attempt 0, B was (-1.02358830487, 5.37428712234, -2.19125216913), speed 0.858245955214 and acceleration magnitude 9.75402217. The six-piece probe failed in 0.098 ms because PathTempo could not reach the remaining path at the fixed initial velocity. At the same B the 319-piece retry succeeded in 10.648 ms. S was (-1.00675114199, 5.54376240391, -2.18325216913) at declared rest. The suffix had three chunks, 626 normal execution spans, 12 tail execution spans and 223 markers. The 350-piece prefix had three chunks, 651 normal execution spans, 19 tail execution spans and 250 markers. Pockets tried 16 extended proofs, three of which paired with winning prefixes. In contrast, its first cut discarded a successful 314-piece retry and accepted a 13-piece proof at half speed.

The reported rest state is the compiler's branch state after normalization. These traces do not independently certify all polynomial components. In the Phase 1 baseline the Boolean suffix gate discarded the result before prefix compilation. Only the prefix passed the planner's additional continuous-plan and stop-branch checks. The full suffix stayed in the rolling window and the next solve started at B.

## Deterministic tests

[ProductionExecutorCoreTests.cpp](../src/ProductionExecutorCoreTests.cpp) advances the actual core without sleeps. The linear packet helpers isolate protocol ordering with synthetic tails. They do not prove machining dynamics.

- **Ninth packet deadline.** Fill eight slots and observe Full for packet nine. Publish again immediately before advancing tick eight or immediately after. The first order continues to X 9 and holds. The second selects the local tail at X 8, ignores the late continuation and latches PLAN_UNDERRUN_FAULT after the tail. Compare all marker and branch choices. Existing tests cover withheld work, safe outputs, Resume rejection and invalid position, velocity or acceleration.
- **Blocked drain.** Refill one successor per tick, each with 256 coincident endpoint markers. Read snapshots only. Eight packets run, the ninth overflows the 2,104-entry event queue. The fault snapshot reports code 1, executor enable drops and the full ring contains no BackendFault. This injection is independent of benchmark playback.
- **Endpoint precision.** With one 10 microsecond execution span per tick, duration times its reciprocal rounds below one. The legacy seam emits outgoing marker 502 and loses incoming marker 501. This test deliberately records the defect. Replace the expectation with ordered 501 then 502 when correcting endpoint handling.

[test.cpp](../src/test.cpp) compiles a line from B at X 1 with velocity 1 and zero acceleration to rest at X 1.30 under maximum X 1.31, path acceleration 4 and jerk 20. The prefix from zero to B fails specifically on the independent X stop tail. Raising the test limit to 2 admits that same prefix and confirms its tail ends beyond 1.31. The independent generator caps each component by the aggregate limits divided by sqrt(6). The on-path single-axis solve has different braking authority. No limit or proof was relaxed.

## Simulation control response

Separate runs injected one request while the continuous planner was active and a snapshot reported motion. Three accepted requests per row, 1x, first 15 program seconds maximum. The measuring flag was still set at API return in all twelve runs. Each column is an independent observed maximum in milliseconds.

| Fixture and request | API call | API return to mailbox publication | Publication to consumption | Consumption to Held | Call to Held |
| --- | ---: | ---: | ---: | ---: | ---: |
| Dense line Hold | 0.0036 | 14.587 | 8.664 | 209.387 | 232.641 |
| Dense line Stop | 0.0034 | 8.682 | 8.622 | 39.728 | 56.692 |
| Rosette 30k 3600 Hold | 0.0029 | 15.269 | 9.280 | 1390.369 | 1412.259 |
| Rosette 30k 3600 Stop | 0.0034 | 18.599 | 6.931 | 200.089 | 221.410 |

The second column of timings includes command queuing and all NRT work before publication. The last two include motion-dependent braking and Simulation batching. Do not add column maxima or compare braking times as if the initial PVA matched. No obsolete solves or supply rest exist yet. The tests do not bound response during the gentle curve's long stationary search.

To repeat, after the baseline runs apply the optional second patch to the isolated tree and rebuild the diagnostic. Set the process environment variable NGC_PHASE1_CONTROL to hold or stop. Run each case three times from the fixture directory with the diagnostic arguments below. Capture stderr separately from the baseline traces. REQUEST reports call and return times. CONTROL reports the first matching demand publication, consumption, Held tick and initial speed. This host's steady clock counts nanoseconds. Discard a trial without accepted=1, in_solve=1, nonzero speed and the requested mode (3 for Hold and 4 for Stop). The diagnostic ends Hold trials by calling Stop after observing Paused.

~~~powershell
git apply --directory=build/atomic/source tools/atomic_planning_control.patch
cmake --build build/atomic/bin --target ngc_simulation_diagnostic
# From build/atomic/runs, repeat for each control and substitute 3600.nc for linear.nc.
$env:NGC_PHASE1_CONTROL = 'hold'
../bin/ngc_simulation_diagnostic.exe linear.nc 15 1 --smoother=velocity-targeted --mode=spatial
~~~

## Storage and copy measurements

The trace measured 98,408 bytes per PlanChunk, 98,416 per ExecutionItem, 336 per axis polynomial, 24 per marker, 608 per execution event and 128 per legacy ingress record. The current core object occupies 2,115,712 bytes. Each fixed tail array costs 5,384 bytes even when only stationary padding is used. At 40 chunks the payload alone is 3,936,320 bytes per slot or 7,872,640 for two, including 430,720 bytes of tail arrays. An 8,192-entry event ring at the current event size requires 4,981,344 bytes with its sentinel before alignment and indices. Descriptors, future event variants, history, scratch, staging and host memory add to these numbers.

The Windows header layout for IPC ABI 12 gives a 973,888-byte shared region including an 885,824-byte execution ring and a 39,616-byte event ring. These are compile-time layout observations only. There was no Linux peer or memory locking.

The [standalone copy probe](../tools/atomic_planning_copy.cpp) copies preallocated contiguous payloads between the same two buffers 501 times and verifies every byte outside the timer. It measures warm host copies without publication, locking or transport. One four-chunk dense pair took a median 6.7 microseconds. The 40-chunk worst observation approached a servo period even under these favorable conditions.

| Chunks | Payload bytes | Median us | p99 us | Maximum us |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 98,408 | 1.7 | 5.6 | 26.6 |
| 4 | 393,632 | 6.7 | 15.6 | 60.5 |
| 6 | 590,448 | 10.5 | 24.4 | 90.1 |
| 33 | 3,247,464 | 114.0 | 203.5 | 342.5 |
| 40 | 3,936,320 | 138.4 | 267.8 | 971.9 |

~~~powershell
clang++ -std=c++23 -O3 -DNDEBUG -Isrc/include tools/atomic_planning_copy.cpp -o build/atomic/copy.exe
build/atomic/copy.exe
~~~

## Coverage boundary

The normal Windows Release build and all 12 CTest entries passed. No Machine process or physical motion was used. Linux hosted and IPC conformance, locked and prefaulted memory, actual slot and transport descriptors, deep geometry and presentation retention, scratch allocations, obsolete solve latency, blocked IPC progress, supply stop frequency and restart latency remain unmeasured. No inference about restart latency can be drawn from operator Resume or legacy fault cleanup. The two-slot sizes, route credits and tick budgets are review inputs. They must be validated against an actual implementation before enablement.

## Reproduction

From a clean build/atomic directory, run in PowerShell at the repository root. The source helper applies the trace patch only inside the disposable copy. Build only the Simulation diagnostic there. The counters assume one Simulation executor and one planning stream in a process. Never apply this instrumentation to a Machine target.

~~~powershell
python tools/atomic_planning_source.py
cmake -S build/atomic/source -B build/atomic/bin -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ -DCMAKE_TOOLCHAIN_FILE="$env:VCPKG_ROOT\scripts\buildsystems\vcpkg.cmake"
cmake --build build/atomic/bin --target ngc_simulation_diagnostic
python tools/atomic_planning_inputs.py
powershell -NoProfile -File tools/atomic_planning_run.ps1 -Rate 50
powershell -NoProfile -File tools/atomic_planning_run.ps1 -Rate 1 -Seconds 20
python tools/atomic_planning_report.py build/atomic/runs
cmake --build build
ctest --test-dir build --output-on-failure
~~~

Omit the 20-second limit for complete 1x playback in a fresh fixture directory. Each diagnostic runs in its own process. The trace parser cross-checks the number of suffix and published compilations against the diagnostic totals. The checked-in CSV contains the results, with local raw logs under build/atomic/runs and build/atomic/realtime for this experiment.
