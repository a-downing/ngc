# Phase 7 · Planning window validation

[Phase 7.2.1 retained history](#phase-721-retained-geometry-and-planning-history) · [History measurements](atomic_planning_history.csv) · [Phase 7.2.2 executable sizing](#phase-722-executable-window-and-slot-sizing) · [Payload measurements](atomic_planning_payload.csv) · [Phase 7.3 control latency](#phase-73--operator-feed-hold-and-stop-latency) · [Control trials](atomic_planning_latency.csv) · [Phase 7.4 worker](#phase-74--one-cancellable-planning-worker) · [Worker trials](atomic_planning_worker.csv)

## Phase 7.1 · Legacy and Shared Simulation performance

[Accepted design](atomic_planning_windows.md) · [Protocol](atomic_planning_protocol.md) · [Primary data](atomic_planning_phase7.csv) · [Input manifest](atomic_planning_phase7.sha256)

## Phase 7.1 disposition

**Phase 7.1 characterization is complete. Successful playback of every fixture is still blocked.** All 32 primary cases ran through completion, requested Stop or an explicit program error. Legacy completed eight of eight at 50x. Shared completed seven. At both rates Shared rejected the gentle curve before motion on the 65th retained slice. A separate observer-frequency check exposed a command-history failure on Shared 1.2M even though that primary pair completed. Keep Shared opt-in.

For 1.2M at 50x, Shared ran 548 automatic recoveries, took 481.47 s wall versus 411.90 s Legacy and reached the same endpoint with the same marker count. For 100k, Shared reached the same endpoint faster in wall time despite 12 automatic recoveries. At 1x the dense line completed uninterrupted on both paths. None of the six long 1x observations supports a whole-program conclusion.

## Scope and method

Linux x86-64, Ryzen 7 7700X, kernel 6.18.40-rt6-arch2-3-rt-lts, Clang 22.1.8, CMake 4.4.1, Ninja 1.13.2, Release. The process had ordinary scheduling on CPUs 0–5 and 8–13. The base was NGC e480f64, PathTempo 55547dd and Ruckig 1be60cc. Only a disposable source copy contains the measurement hooks. All primary rows use one binary. The [driver](../tools/atomic_planning_phase7.cpp) constructs MachineSessionManager with explicit SimulationWindowMode and clears the external executor option in memory. It powers Simulation, calls start, polls snapshots at approximately 1 ms, resumes ordinary program pauses, then calls Stop and joins as in the existing diagnostic. It never injects starvation, requests Feed Hold or issues Resume for supply hold.

The [fixture generator](../tools/atomic_planning_inputs.py) implements the [Phase 1 recipes](atomic_planning_phase1.md) and [whole-program adjustments](program_benchmark.md#rolling-spatial-window-benchmarks). Each child gets a new working directory with just its program, machine.toml, tool_table.txt and autoload. There are no inherited parameter stores or session tool tables. The original Rosette SHA-256 was `d78be3345fc64e5572c47eda929904b012bbbe26e3ea59b459b45920e0f54464`. This version lacks G64. Insert G64 P0.127 after the metric units line in the copy only. Translate explicit Y by +75 mm and Z by −10 mm. Keep the F300 plunge and F3600 relief except for the second 30k relief feed. The 30k and 100k cuts count relief moves and append G0 Z-5 and M30. Adaptive adds G10 L2 P1 Z-5 after N15 and G49 before N8265. Pockets adds G49 before N25880. Both synthetic inputs use 2,100 G1 moves in inches, F180 and G64 P0.00001. For t = i / 10000, i = 1 through 2100, the line uses X = t, the curve uses X = sin(t), Y = 1 − cos(t) rounded to 12 places.

Use rolling Spatial, velocity-targeted smoothing, 100% programmed feed, the default 350 timing-piece target, five-second lookahead, 1 ms servo and 10 ms scheduler. Run serially in the listed order, Legacy then Shared, in fresh processes. First use 50x to program end (86,400 program-second guard). Then use 1x to 20 program seconds for the six long programs and to program end for the two short ones. A program error ends observation immediately. Stopped means truncated, including any read-ahead. The cutoff is sampled and the controlled stop takes additional time. The operator Stop is distinct from automatic supply recovery. Each cell is a single observation. Scheduling, allocator state, cache order, snapshot polling and instrumentation affect timings. Do not infer small performance differences or latency bounds.

[Phase 1.5](rolling_proof_search.md) changed probe order, reuse of failed prefixes, trial-speed proof sizing and geometry copying. [Phase 2](atomic_planning_phase2.md) retained the winning alternative even on the Legacy path. Both changes are present on both sides. Historical Windows timings serve as context only. The old comparison samples the latest published plan summary, which can skip plans. Shared private planning bypasses that summary. This experiment observes every prepared solve and separately records publication, ordered decisions and actual execution.

## Reproduction

From the repository root with the [Linux dependencies](linux_build.md) and existing submodules, use a fresh build/phase7 directory. Python 3.11 or newer is required. Leave operator data in place. Only build the diagnostic target in the instrumented tree. The counters assume a single Simulation program per process. Never run a Machine target from that tree.

```sh
python3 tools/atomic_planning_inputs.py build/phase7/inputs
python3 tools/atomic_planning_source.py --phase7
cmake -S build/phase7/source -B build/phase7/bin -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build build/phase7/bin --target ngc_simulation_diagnostic -j8
python3 tools/atomic_planning_phase7.py build/phase7/results
python3 tools/atomic_planning_phase7_report.py build/phase7/results > build/phase7/summary.csv
```

The [runner](../tools/atomic_planning_phase7.py) writes one log per case, results.csv and sha256. Compare input digests across runs. Build paths and toolchains may change the executable digest. Choose a new output directory on each repetition. Use `--fixtures linear gentle` or `--rates 1` to select a subset. Each process has a one-hour wall timeout. The [report](../tools/atomic_planning_phase7_report.py) checks pairing, mode, search counters, route accounting and completed duration and execution span totals. It preserves errors and flags endpoint or marker differences. Equal totals alone cannot prove source order or path accuracy.

## Reading the data

All times in the CSV are seconds. XYZ are commanded inches. ABC are zero for these inputs. Empty means unavailable. Zero first-time or minimum-buffer counters indicate no eligible sample.

* **Startup and playback.** Time zero immediately precedes start, after file loading, configuration and power-on. firstPublication marks the first accepted individual item or committed window. firstVerified marks the first verified continuous result, which can follow rapid motion. firstMotion is the first nonzero polynomial velocity. observed ends at the polling exit, wall includes Stop, join and final snapshot. effective = motion / wall. Linux wait4 reports whole-process peak RSS in KiB and CPU times.
* **Work.** The [instrumentation](../tools/atomic_planning_phase7.patch) wraps the same prepared planWindowImpl call in both modes. verified and unsuccessful count calls with and without an owning result. maximumSolve includes both. planner adds successfulSeconds, unsuccessfulSeconds and the existing single-command timer. The latter subtracts already recorded continuous successes and empty rolling searches from totalPlanningSeconds. Shared's own solveSeconds is a cross-check, never added again. Geometry preparation, collecting slices, reconstructing coordinator state before the call, pool checks, upload, presentation and playback are outside this timer. Phase 5's public plannedDuration alone omits private window motion.
* **Compilations.** Prefix and suffix columns include discarded and failed attempts. failedSeconds covers failed compilations on either side, even inside a successful solve. Terminal solves also contribute to allSeconds. Tails are independent stop-tail compilation time inside each group. Cache hits avoid compilation. These timers overlap planner time. The frontier can advance without using a successful probe.
* **Plans and publication.** normal and alternative count the two ranges of all verified continuous results before resource checks. peakChunks and peakMarkers combine the two ranges per result. fingerprint folds the Phase 2 normal fingerprints in solve order, including abandoned speculation, using unsigned 64-bit (hash XOR fingerprint) × 1099511628211 from zero. It excludes tail bytes and physical IDs. singlePlanned covers single-command packets. published counts actually accepted individual polynomial packets plus committed Shared normal packets. committedAlternative is separate. Adding both published ranges as motion would count exclusive routes. Legacy has no atomic window commit.
* **Execution.** window_ fields are the [ordered Shared diagnostics](atomic_planning_phase5.md#reading-the-diagnostics), excluding individual-item execution. Only fully completed selected chunks earn window_normalSeconds or window_alternativeSeconds. Across both paths, chunks counts finished normal-motion arrays, spans counts completed execution spans including tailSpans, and markers counts actual crossings. polynomial includes fractional progress, even on a truncated packet, including selected on-path alternatives. trigger, tail and braking measure executor-owned probe, independent tail and controlled Stop time directly. motion sums these with polynomial. The diagnostic program clock (executed) samples the final tick observation, can lose residual time at transitions and excludes independent controlled Stop braking. Use that clock only for the observation cutoff. No sum of planned work or read-ahead substitutes for motion.
* **Supply.** forks counts moving decisions. forkMin, forkMax and forkSum measure wall time from activation to that decision. restartSum, restartMean and restartMax run from supply rest at S to actual restart activation, excluding the stopping approach and exhausted closures. obsoleteSeconds charges the latest private solve discarded at alternative selection. waitBatch times accelerated batch acquisition and waitRefill times mid-batch refill coordination. Both include synchronization overhead and overlap other threads. Neither counts physical delays or proves starvation.
* **Resources.** minimumLegacy samples active plus queued normal seconds at snapshot refresh on a continuation-required packet. minimumShared uses a matched NRT normal observation of a moving window plus an admitted successor. They have different sample points and eligibility. peakLegacy and peakRoute sample separate event rings after pushes. Concurrent draining can lower either. maxSpans, maxMarkers and maxEvents count completions, crossings and ordinary plus route event emissions per tick. They exclude pool dispositions and do not bound touched work. worstTick includes Simulation diagnostics. window_peakBytes follows the [coordinator charge](atomic_planning_phase5.md#retention-and-identifiers), excluding solver workspace, allocator overhead, executable packets and presentation history.

## Primary comparisons

Each pair is **Legacy / Shared**. Published seconds are normal polynomial payload accepted so far, including individual packets. They exclude committed alternatives. Motion includes all actually consumed routes, probes, padding and braking. Empty means prepared calls returning without a verified result. The execution tables exclude completed independent tail execution spans (¹). The event column (²) shows different channels, Legacy event ring / Shared route ring. An error at zero position means no motion. Pockets denotes Adaptive Pockets.

### 50x playback

| Input | Status | Published s | Motion s | Wall s | Effective × | First publication ms | First motion ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 30k F3600 | Completed / Completed | 215.884 / 215.884 | 215.884240 / 215.884240 | 6.411 / 4.666 | 33.68 / 46.27 | 140.3 / 137.3 | 148.1 / 145.1 |
| 30k F1828.8 | Completed / Completed | 215.377 / 215.377 | 215.376625 / 215.376625 | 6.346 / 4.667 | 33.94 / 46.15 | 137.9 / 139.0 | 145.7 / 146.8 |
| Adaptive | Completed / Completed | 207.744 / 207.744 | 211.595270 / 211.595271 | 4.740 / 4.500 | 44.64 / 47.03 | 12.8 / 12.9 | 29.5 / 29.5 |
| Pockets | Completed / Completed | 174.093 / 174.093 | 177.944376 / 177.944377 | 4.589 / 3.810 | 38.77 / 46.71 | 22.6 / 22.7 | 39.3 / 39.4 |
| Dense | Completed / Completed | 1.044 / 0.723 | 1.044272 / 1.591733 | 0.395 / 0.345 | 2.64 / 4.61 | 32.5 / 41.6 | 96.4 / 41.6 |
| Gentle | Completed / Error | 1.803 / 0.000 | 1.802714 / — | 0.857 / 0.877 | 2.10 / — | 823.0 / — | 824.0 / — |
| 100k | Completed / Completed | 585.834 / 585.320 | 585.834056 / 587.422775 | 19.437 / 12.979 | 30.14 / 45.26 | 458.6 / 459.5 | 465.3 / 467.3 |
| 1.2M | Completed / Completed | 4735.696 / 4700.570 | 4735.695878 / 4808.702086 | 411.904 / 481.472 | 11.50 / 9.99 | 5546.4 / 5560.5 | 5555.7 / 5566.5 |

### 50x planning

| Input | Verified · empty | Planner s | Max solve ms | Empty ms | Prefix calls · failed | Prefix ms | Suffix calls · failed | Suffix ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 30k F3600 | 23·0 / 23·0 | 0.325 / 0.291 | 21.6 / 16.9 | 0.00 / 0.00 | 23·1 / 23·1 | 189.2 / 182.1 | 23·0 / 23·0 | 3.0 / 2.9 |
| 30k F1828.8 | 23·0 / 23·0 | 0.306 / 0.291 | 17.6 / 17.8 | 0.00 / 0.00 | 22·0 / 22·0 | 182.9 / 181.6 | 22·0 / 22·0 | 2.7 / 2.7 |
| Adaptive | 14·12 / 14·12 | 0.353 / 0.347 | 39.9 / 37.2 | 0.16 / 0.13 | 18·5 / 18·5 | 285.9 / 283.6 | 32·14 / 32·14 | 12.4 / 10.9 |
| Pockets | 22·5 / 22·5 | 0.353 / 0.344 | 28.1 / 28.0 | 0.05 / 0.05 | 30·9 / 30·9 | 186.5 / 182.9 | 54·24 / 54·24 | 69.4 / 68.4 |
| Dense | 24·0 / 12·0 | 0.287 / 0.163 | 16.8 / 17.2 | 0.00 / 0.00 | 23·0 / 11·0 | 83.0 / 56.0 | 23·0 / 19·8 | 149.4 / 73.7 |
| Gentle | 1·61 / 0·59 | 0.788 / 0.526 | 248.5 / 17.5 | 539.05 / 525.51 | 12·12 / 12·12 | 8.5 / 8.2 | 736·736 / 708·708 | 475.7 / 455.3 |
| 100k | 75·0 / 75·0 | 1.132 / 1.022 | 20.5 / 18.4 | 0.00 / 0.00 | 75·1 / 75·1 | 661.3 / 646.2 | 89·14 / 87·12 | 19.2 / 18.0 |
| 1.2M | 611·0 / 605·0 | 13.433 / 10.605 | 34.3 / 25.5 | 0.00 / 0.00 | 611·1 / 605·1 | 6521.7 / 6002.9 | 637·26 / 619·14 | 151.2 / 130.3 |

### 50x execution

| Input | Finished chunks | Execution spans¹ | Markers | XYZ at rest (in) |
| --- | ---: | ---: | ---: | ---: |
| 30k F3600 | 135 / 135 | 14030 / 14030 | 30004 / 30004 | 0.349846 3.083551 -0.196850 / 0.349846 3.083551 -0.196850 |
| 30k F1828.8 | 135 / 135 | 14226 / 14226 | 30004 / 30004 | 0.349846 3.083551 -0.196850 / 0.349846 3.083551 -0.196850 |
| Adaptive | 79 / 79 | 14696 / 14696 | 1653 / 1653 | 1.252200 9.161400 0.000000 / 1.252200 9.161400 0.000000 |
| Pockets | 77 / 77 | 13949 / 13949 | 5176 / 5176 | 0.599000 4.215200 0.000000 / 0.599000 4.215200 0.000000 |
| Dense | 48 / 44 | 8424 / 8455 | 2100 / 2100 | 0.210000 0.000000 0.000000 / 0.210000 0.000000 0.000000 |
| Gentle | 33 / 0 | 8401 / 0 | 2100 / 0 | 0.208460 0.021969 0.000000 / 0.000000 0.000000 0.000000 |
| 100k | 440 / 452 | 41640 / 41711 | 100004 / 100004 | -0.356543 3.534028 -0.196850 / -0.356543 3.534028 -0.196850 |
| 1.2M | 5037 / 5518 | 352764 / 354053 | 1200004 / 1200004 | 2.362205 2.952756 -0.196850 / 2.362205 2.952756 -0.196850 |

### 50x process and scheduler observations

| Input | Peak MiB | Geometry s | Batch wait s | Refill wait s | Worst tick ms | Peak events² |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 30k F3600 | 187.8 / 179.4 | 0.989 / 0.996 | 0.134 / 0.218 | 2.159 / 0.148 | 13.448 / 13.206 | 148 / 154 |
| 30k F1828.8 | 187.7 / 176.5 | 0.991 / 0.997 | 0.121 / 0.230 | 2.132 / 0.158 | 12.774 / 12.444 | 245 / 147 |
| Adaptive | 102.5 / 115.5 | 0.368 / 0.370 | 0.069 / 0.326 | 0.604 / 0.068 | 13.498 / 13.762 | 19 / 21 |
| Pockets | 112.2 / 122.4 | 0.883 / 0.869 | 0.130 / 0.269 | 1.142 / 0.091 | 12.789 / 13.157 | 57 / 50 |
| Dense | 24.6 / 35.0 | 0.054 / 0.053 | 0.072 / 0.128 | 0.284 / 0.024 | 0.073 / 0.129 | 71 / 71 |
| Gentle | 104.6 / 73.0 | 0.071 / 0.080 | 0.685 / 0.640 | 0.009 / 0.000 | 0.078 / 0.013 | 70 / 0 |
| 100k | 621.2 / 533.4 | 3.321 / 3.334 | 0.120 / 0.976 | 8.809 / 0.723 | 50.138 / 50.559 | 258 / 216 |
| 1.2M | 5750.3 / 4406.4 | 28.470 / 28.307 | 0.298 / 157.090 | 349.957 / 98.835 | 404.345 / 385.742 | 417 / 510 |

### 1x playback

| Input | Status | Published s | Motion s | Wall s | Effective × | First publication ms | First motion ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 30k F3600 | Stopped / Stopped | 31.731 / 31.731 | 20.047437 / 20.048940 | 20.183 / 20.390 | 0.99 / 0.98 | 133.4 / 140.3 | 141.2 / 148.0 |
| 30k F1828.8 | Stopped / Stopped | 31.731 / 31.731 | 20.047437 / 20.048940 | 20.198 / 20.387 | 0.99 / 0.98 | 148.4 / 137.9 | 156.1 / 145.7 |
| Adaptive | Stopped / Stopped | 38.828 / 42.293 | 20.133359 / 20.142011 | 20.191 / 20.290 | 1.00 / 0.99 | 12.6 / 12.9 | 29.3 / 29.6 |
| Pockets | Stopped / Stopped | 32.008 / 26.757 | 20.123986 / 20.123537 | 20.190 / 20.300 | 1.00 / 0.99 | 22.6 / 22.6 | 39.3 / 39.3 |
| Dense | Completed / Completed | 1.044 / 1.044 | 1.044272 / 1.044271 | 1.095 / 1.105 | 0.95 / 0.94 | 32.1 / 42.7 | 34.9 / 45.0 |
| Gentle | Completed / Error | 1.803 / 0.000 | 1.802714 / — | 2.627 / 0.798 | 0.69 / — | 804.2 / — | 807.2 / — |
| 100k | Stopped / Stopped | 31.731 / 31.731 | 20.047437 / 20.048940 | 20.518 / 20.712 | 0.98 / 0.97 | 470.4 / 463.4 | 477.0 / 470.1 |
| 1.2M | Stopped / Stopped | 31.731 / 31.731 | 20.047437 / 20.048940 | 25.554 / 25.750 | 0.78 / 0.78 | 5507.3 / 5502.0 | 5513.4 / 5508.1 |

### 1x planning

| Input | Verified · empty | Planner s | Max solve ms | Empty ms | Prefix calls · failed | Prefix ms | Suffix calls · failed | Suffix ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 30k F3600 | 4·0 / 3·0 | 0.062 / 0.049 | 16.9 / 17.1 | 0.00 / 0.00 | 4·0 / 3·0 | 37.0 / 30.1 | 4·0 / 3·0 | 0.5 / 0.3 |
| 30k F1828.8 | 4·0 / 3·0 | 0.064 / 0.049 | 18.0 / 16.7 | 0.00 / 0.00 | 4·0 / 3·0 | 39.4 / 30.0 | 4·0 / 3·0 | 0.5 / 0.3 |
| Adaptive | 2·0 / 2·0 | 0.053 / 0.053 | 29.5 / 29.0 | 0.00 / 0.00 | 3·1 / 3·1 | 44.3 / 44.5 | 5·2 / 5·2 | 0.8 / 0.7 |
| Pockets | 3·1 / 2·1 | 0.048 / 0.037 | 23.7 / 23.0 | 0.01 / 0.01 | 5·2 / 4·2 | 26.1 / 18.7 | 8·3 / 7·3 | 9.3 / 9.2 |
| Dense | 24·0 / 24·0 | 0.292 / 0.286 | 16.5 / 16.5 | 0.00 / 0.00 | 23·0 / 23·0 | 84.2 / 81.3 | 23·0 / 23·0 | 150.6 / 150.1 |
| Gentle | 1·61 / 0·59 | 0.773 / 0.507 | 250.6 / 18.0 | 522.70 / 507.46 | 12·12 / 12·12 | 8.3 / 8.4 | 736·736 / 708·708 | 462.3 / 445.9 |
| 100k | 4·0 / 3·0 | 0.063 / 0.050 | 17.8 / 17.5 | 0.00 / 0.00 | 4·0 / 3·0 | 37.8 / 30.5 | 4·0 / 3·0 | 0.5 / 0.4 |
| 1.2M | 4·0 / 3·0 | 0.059 / 0.046 | 15.4 / 16.2 | 0.00 / 0.00 | 4·0 / 3·0 | 36.3 / 29.4 | 4·0 / 3·0 | 0.5 / 0.4 |

### 1x execution

| Input | Finished chunks | Execution spans¹ | Markers | XYZ at rest (in) |
| --- | ---: | ---: | ---: | ---: |
| 30k F3600 | 11 / 11 | 1402 / 1403 | 2437 / 2437 | -0.105328 2.936719 -0.647997 / -0.105300 2.936382 -0.647590 |
| 30k F1828.8 | 11 / 11 | 1402 / 1403 | 2437 / 2437 | -0.105328 2.936719 -0.647997 / -0.105300 2.936382 -0.647590 |
| Adaptive | 10 / 10 | 143 / 143 | 20 / 20 | 0.948224 10.898846 -1.373413 / 0.938872 10.897341 -1.375077 |
| Pockets | 10 / 10 | 239 / 239 | 76 / 76 | -0.910428 4.193309 -2.191252 / -0.909968 4.193725 -2.191252 |
| Dense | 48 / 48 | 8424 / 8424 | 2100 / 2100 | 0.210000 0.000000 0.000000 / 0.210000 0.000000 0.000000 |
| Gentle | 33 / 0 | 8401 / 0 | 2100 / 0 | 0.208460 0.021969 0.000000 / 0.000000 0.000000 0.000000 |
| 100k | 11 / 11 | 1402 / 1403 | 2437 / 2437 | -0.105328 2.936719 -0.647997 / -0.105300 2.936382 -0.647590 |
| 1.2M | 11 / 11 | 1402 / 1403 | 2437 / 2437 | -0.105328 2.936719 -0.647997 / -0.105300 2.936382 -0.647590 |

### Shared window selection and recovery

| Rate | Input | Committed · admitted · activated | Successor · alternative | Supply rests · restarts | Mean · max restart ms | Obsolete count · ms | Executed alternative s |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 50x | 30k F3600 | 23 · 23 · 23 | 22 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 50x | 30k F1828.8 | 23 · 23 · 23 | 22 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 50x | Adaptive | 14 · 14 · 14 | 13 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 50x | Pockets | 22 · 22 · 22 | 21 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 50x | Dense | 11 · 11 · 11 | 0 · 11 | 11 · 10 | 25.93 · 29.88 | 1 · 8.70 | 0.868815 |
| 50x | Gentle | 0 · 0 · 0 | 0 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 50x | 100k | 75 · 75 · 75 | 62 · 12 | 12 · 12 | 35.00 · 56.14 | 0 · 0.00 | 2.102592 |
| 50x | 1.2M | 602 · 602 · 602 | 53 · 548 | 548 · 548 | 540.49 · 1022.51 | 3 · 43.47 | 108.131993 |
| 1x | 30k F3600 | 3 · 3 · 2 | 1 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 1x | 30k F1828.8 | 3 · 3 · 2 | 1 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 1x | Adaptive | 2 · 2 · 1 | 0 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 1x | Pockets | 2 · 2 · 1 | 0 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 1x | Dense | 24 · 24 · 24 | 23 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 1x | Gentle | 0 · 0 · 0 | 0 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 1x | 100k | 3 · 3 · 2 | 1 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |
| 1x | 1.2M | 3 · 3 · 2 | 1 · 0 | 0 · 0 | — | 0 · 0.00 | 0.000000 |

## What changed during playback

### Comparable uninterrupted plans

At 50x both 30k feeds, Adaptive and Pockets matched on ordered normal fingerprint, number of verified plans, prefix and suffix calls, failed compilations, polynomial duration, marker count and final position. Both Adaptive programs resumed one program pause and spent 3.851743 s in triggered motion. Their program clock was about 1.105 ms short of the accumulated duration in each mode. [advanceTriggered](../src/ProductionExecutorCore.cpp) sets the current observation's programSeconds to that move's consumption, while advancePlan adds to prior consumption. A tick can contain more than one advance. Comparing the direct sums avoids relying on the last observation. Differences of one microsecond in the paired elapsed motion totals track one extra or missing independent stationary padding execution span. Shared continuous windows finish at their certified rest, while an individual item can use its stop tail even for ordinary rest. The rest of the path still includes individual packets in Shared mode.

On 30k F3600 the 1.745 s reduction in wall time came with 2.159 s of Legacy mid-batch refill coordination versus 0.148 s Shared. Planner time decreased by only 0.034 s. [The scheduler](../src/InProcessSimulationRuntime.cpp) waits at accelerated batch start and at mid-batch chunk crossings. [The session](../src/include/machine/MachineSessionManager.h) can hold the accelerated clock while Legacy has a moving continuation awaiting publication. [The driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h) deliberately excludes Shared from that extra wait because ownership and activation may need another tick. Shared still coordinates ordinary refill. A faster wall result can coexist with more supply stops.

### Dense line and gentle curve

On the dense line Shared 50x had 11 moving decisions. All took the alternative. The first 10 rests restarted and the final one closed an exhausted chain with no empty restart. One verified candidate taking 8.70 ms became obsolete. Only 11 windows committed. The executor ran 0.722918 s of normal motion and 0.868815 s of selected alternatives, adding 0.547461 s over Legacy while crossing all 2,100 markers. Average activation-to-decision wall time was 1.96 ms, minimum 0.31 ms, compared with 13.58 ms per successful solve. The 500-tick batch can cover several such windows. At 1x the same 24 normal fingerprints matched, with all 23 moving decisions taking the successor. The shortest activation-to-decision interval was 39.32 ms and the longest Shared solve 16.49 ms. This is spontaneous accelerated starvation. There is no evidence of a one-tick traversal problem here.

The gentle curve reproduced the [Phase 1.5 search pattern](rolling_proof_search.md). Legacy at 50x made 1,480 candidate attempts, reused 732 prefix failures, failed 12 prefix and 736 suffix compilations and waited for the chain end. Its only verified result was the terminal 33-chunk plan. Shared reached 64 retained slices, 8,193 timing pieces, 2,112 command records and 29,012,392 charged bytes without a verified result. [WindowPlanningCoordinator::append](../src/WindowPlanningCoordinator.cpp) checks the next slice before storing it. With no earlier moving plan, no promotion could release that history. Slice 65 failed the message check at both rates. Each error latched one failure at rest with zero commits, activations, crossings and live tickets. **This is a prepared-history capacity rejection.** The intrinsic executable-window capacity counter stays zero because no candidate reached pool measurement. No smaller-cut retry ran. A 33-chunk plan fitting a slot in isolation says nothing about reaching chain end. The shorter time to error conveys no playback speedup.

### Large Rosette programs

At 100k, Shared used 12 alternatives and all 12 restarted. It ran 2.102592 s on alternatives and 0.513873 s less on normals than Legacy, net +1.588719 s. Both crossed 100,004 markers including individual motions. The 6.458 s decrease in wall time accompanied 8.809 versus 0.723 s of mid-batch coordination. On Shared the shortest wall interval to a moving decision was 119.17 ms, well above the maximum 18.38 ms solve. An available decision interval is not all available to the solver. The session must first observe activation, collect and reconstruct the prepared horizon, solve, return to service, stage, commit and obtain admission.

On 1.2M the direction reversed. Shared took 69.568 s longer (+16.9%) while using 2.828 s less planner time. The 605 verified plans included three discarded moving candidates costing 43.47 ms together. **602 committed, 602 were admitted and 602 activated.** Of 601 moving decisions, 548 selected the alternative (91.2%). All 548 restarted automatically, with 296.188 s cumulative stationary wait. No operator Resume was needed. The 108.132 s of selected alternative motion replaced part of the Legacy normal motion. The net increase was 73.006 s (+1.54%). Both completed all 1,200,001 continuous markers including the plunge and three other markers. The altered boundaries explain why ordered normal fingerprints and normal-only marker counts cannot serve as equality checks here.

Legacy spent 349.957 s in mid-batch coordination. Shared spent 98.835 s there and 157.090 s acquiring batches. Shared also issued 15,361,000 ticks versus 4,747,500, including ticks while stationary. The 296.188 s rest timer overlaps scheduler waits. Adding these timers would double-count wall time. Most of the rest time cannot be the measured 10.605 s of private planning even if every solve took place at rest.

### Interpreting 1x

No spontaneous supply rest occurred in the 1x observations. Six pairs are deliberately truncated. Each Shared Stop revoked an admitted but unentered window. The Rosette observations illustrate the difference between planning and delivery. Legacy prepared four continuous plans plus individual motion for 42.392 s but published only 31.731 s. Shared prepared and committed three windows and published the same 31.731 s including individual motion. Only two windows activated. Both modes crossed 2,437 markers. Wall time to first motion on 1.2M was about 5.51 s in both modes, compared with 0.14–0.16 s on the two 30k programs with the same opening moves. The first verified continuous plans arrived later. Shared waits for stationary handoff after the opening individual motion, while Legacy can prepare further ahead.

The stopped positions are observations after independently timed Stop requests. The Rosette program clocks ended at 20.000000 and 20.001033 s, followed by 47.44 and 47.91 ms of braking. Adaptive had a 7.4 ms difference in the sampled program clock. Different cutoff and braking states preclude an endpoint equality claim for stopped rows. All seven pairs that completed at 50x agreed within 1e-8 on every final axis and had equal marker counts. No Legacy underrun, unexpected pause, unresolved restart, live ticket after join or process timeout occurred.

## Separate diagnostic runs

[Follow-up data](atomic_planning_phase7_trace.csv) includes a second Release build with the [observation patch](../tools/atomic_planning_phase7_trace.patch). This patch records the NRT moving cursor and later slices when the coordinator observes alternative selection. The trace executable SHA-256 was `112196d771911d52651b127b15c735b8f7e73a3c36354490e0988d1f169e38f3`. It also times the two completion-history copies under the session mutex and growth of the Simulation jerk-sample vector. It adds no command or producer delays. The sparse variant changes only the diagnostic observer's sleep from 1 to 250 ms on the two long Rosette cases. That sleep is outside the session and executor. It can defer observation of completion by a poll interval. These are separate sensitivity checks. None of their values enter the primary tables.

```sh
python3 tools/atomic_planning_source.py --trace
cmake -S build/phase7-trace/source -B build/phase7-trace/bin -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build build/phase7-trace/bin --target ngc_simulation_diagnostic -j8
python3 tools/atomic_planning_phase7.py build/phase7-trace/results --trace --fixtures linear gentle 100k --rates 50
python3 tools/atomic_planning_phase7.py build/phase7-trace/short --trace --fixtures linear gentle --rates 1
NGC_BENCH_SPARSE=1 python3 tools/atomic_planning_phase7.py build/phase7-trace/sparse --trace --fixtures 100k full --rates 50
python3 tools/atomic_planning_phase7_report.py build/phase7-trace/results \
    build/phase7-trace/short build/phase7-trace/sparse > build/phase7-trace/summary.csv
```

### Where the successor was missing

For an open chain [shouldPlanRollingPrefix](../src/include/machine/TrajectoryPlanner.h) requires at least twice the rolling target. belowTarget counts observed open moving cursors with fewer than 700 timing pieces, withCandidate counts an outstanding candidate and noLaterSlice counts cases with no later slices retained. These are NRT observations at classification. They cannot pinpoint the exact earlier servo tick or distinguish all upstream delays.

The dense and gentle results repeated at both rates. On the dense 50x repeat, 10 of 11 alternatives had fewer than 700 pieces. On Shared 100k at 50x, the repeat took 16 alternatives (12 in the primary run). At 15 of those 16 observations only 613–693 pieces were available and no candidate existed. The other observation had 722 pieces and a result still awaiting classification. None had an upload in progress. No pool capacity retry or rejected submission accounts for these stops.

### Observer cost

[MachineSessionManager](../src/include/machine/MachineSessionManager.h) copies completedBlocks and completedLineFlags on each snapshot while holding the host mutex. The session needs that mutex to service execution and publish presentation changes. Time spent copying is measured on the observer thread and overlaps other work. The timer excludes mutex acquisition, destruction of the snapshot and all other fields.

On the same trace binary, reducing observer frequency on Shared 100k cut time inside the two copies from 4.258 s to 0.095 s. Supply stops went from 16 to zero. The sparse run matched Legacy's normal fingerprint and motion duration. Legacy's copy time fell from 5.662 s to 0.126 s. The scheduling sensitivity and the coordinator evidence implicate the rate of supplying prepared work. Solve time alone is insufficient to predict successor readiness.

On sparse 1.2M, Legacy completed in 180.890 s with 99.071 s mid-batch coordination. Compare 411.904 s and 349.957 s in the primary build. The sparse observer alone still spent 18.679 s in 634 completion-history copies (maximum 72.69 ms). These comparisons show substantial sensitivity to observation and scheduling. The primary build did not separately time copies. There is no basis for assigning a fixed fraction of its waits to a single cause.

**The sparse Shared 1.2M run hit a second resource limit.** After 2,611.978 program seconds it required 16,432 retained command records against 16,384 allowed. This was 62.500 s wall to error, excluded from successful throughput comparisons. The coordinator charges the active and candidate input records, cursor geometry, alternative geometry, remainders and later slices. Of 380 verified plans, 346 committed and activated, 33 became obsolete and one remained uncommitted at failure. The final moving cursor had 725 timing pieces and 14 later slices. This is consistent with the post-solve retention check before reservation, distinct from an oversized executable packet. The largest *accepted* charge was 16,267 records. All 2,690 entered window chunks completed, 622,478 continuous markers crossed and no tickets remained. Of 69 alternative selections, 35 observations were below the open-chain target and 33 had a candidate. The last stop protected a latched failure. Only 68 rests restarted. It would be incorrect to label all 69 ordinary starvation. No capacity was changed to obtain a successful run.

The primary reached a different sequence of boundaries, with a peak of 15,450 command records and no such failure. The secondary failure establishes sensitivity to the selected history on the same input. It does not establish a deterministic failure at a particular source line or prove that a different polling period is a fix.

### Long Simulation ticks

The two 100k trace maxima were 50.571 and 51.320 ms. Growing the vector at sample 524,289 alone took 50.570 and 51.319 ms. Sparse Legacy 1.2M spent 352.960 ms growing it at sample 4,194,305 within a 352.961 ms tick. Each retained sample is 272 bytes. [SimulationExecutor::recordObservation](../src/InProcessSimulationRuntime.cpp) appends to this diagnostic vector after the core tick and the benchmark does not drain it. These observations explain the scale of the elapsed tick maxima in this diagnostic. They provide no estimate of worst-case bounded core execution or physical servo timing.

## Evidence for later stages

**Phase 7.2 resource validation.** Preserve both failing histories as cases. The gentle fixture runs out of messages, while the sparse Rosette reaches the command limit. The primary Shared peaks of 64 messages, 15,450 records, 8,193 timing pieces, 29,012,392 charged bytes and two tickets are independent maxima. A peak records accepted states only. No intrinsic executable-window rejection, capacity retry, obsolete failure or rejected submission was reported. Both history failures bypass that retry logic. In the primary measurements, combined verified payload peaked at 33 chunks and 3,141 markers on Legacy, 12 chunks and 2,888 markers on Shared. The lower Shared chunk peak excludes the gentle terminal plan it could never reach.

Shared route occupancy sampled up to 510 entries with normal draining. Shared saw up to ten execution span completions, three markers and six ordinary plus route event emissions per tick. Live occupancy and completion counts cannot establish event reserves or conservative traversal bounds. On full Rosette the smallest sampled positive Legacy continuation buffer was 1.655 s and the Shared matched normal buffer reached 3.05 ms. The sampling rules differ and both miss unsampled gaps. Process RSS includes program history, allocator behavior and mock diagnostics. Deep retained, transient and locked bytes, IPC staging, blocked delivery and simultaneous worst-case tick work remain separate verification tasks.

**Phase 7.3 control latency.** The longest measured Legacy solve was 250.6 ms on the gentle terminal plan before motion. Shared saw 37.2 ms on Adaptive at 50x. Keep stationary search, moving solves, obsolete work, recovery, snapshot contention and Stop during supply rest distinct. The observed 1.023 s maximum spontaneous recovery delay includes work and scheduling at rest. It cannot establish command response time. The truncated runs measure neither demand publication nor consumption latency. Queueing, publication, executor response and braking require separate evidence.

This is Simulation performance only. No injected starvation runs are mixed into the data. Prior [Phase 5 deterministic starvation tests](atomic_planning_phase5.md#acceptance-coverage) and [Phase 6 configured hardware-free RT successes and deadline faults on CPUs 15 and 3](atomic_planning_phase6.md#stage-68d2-configured-rt-deadline-fault) retain their own scopes. This work changes no production path, ABI 13 endpoint, capacity, default or architectural invariant. No feed-override work, horizon investigation, Machine performance qualification, physical Mesa execution, hardware operation or host reconfiguration was undertaken.

## Linux Release verification

With all diagnostic runs finished, the ordinary Release build was up to date. Run both commands even when the first returns the baseline nonzero status. The exclusion prevents invoking the physical executable.

```sh
cmake --build build -j8
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc71-release1.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc71-release2.log
```

Both consecutive runs passed **18/21** in 146.63 s each. All three IPC suites passed both times. The first run used host permission for IPC. The second also succeeded on all three IPC suites inside the workspace sandbox. Replacing only trailing elapsed times with a common token gave byte-for-byte matches with the corresponding `/tmp/ngc68d2-release1.log` and `/tmp/ngc68d2-release2.log`. No suite regression appeared.

| Test | First s | Second s |
| --- | ---: | ---: |
| ngc_ipc_window_manager_tests | 50.26 | 50.25 |
| ngc_ipc_window_tests | 45.86 | 45.85 |
| ngc_ipc_tests | 42.71 | 42.70 |

The existing first failures remain moving Simulation snapshot timing in ngc_tests, following-error fault latching in ngc_mesa_tests and rejection of the Huanyang startup Stop response in ngc_physical_backend_tests. Later cases in those three executables remain unverified. The benchmark source copies and generated inputs were reproduced byte for byte, and both retained CSVs were regenerated from logs and compared. The original Rosette, operator tool tables and real_parameters.var retained their pre-run hashes.

## Phase 7.2.1 Retained geometry and planning history

The [accepted progress rules](atomic_planning_windows.md#immutable-geometry-and-independent-cursors) require the original ordered input and both exact exits to survive speculation. The [protocol budgets](atomic_planning_protocol.md#proposed-resource-tests) were provisional. The two failures exposed different problems with treating a queue depth and a single collection of commands as the whole retention requirement.

### Reproduction and diagnosis

Base `6492eed`, Linux Clang Release, same [inputs](atomic_planning_phase7.sha256) and Simulation configuration as 7.1. The original trace binary with digest `112196d771911d52651b127b15c735b8f7e73a3c36354490e0988d1f169e38f3` reproduced both errors with 250 ms polling.

* Gentle rejected message 65 of 64 at 1x and 50x before motion, as it had with 1 ms polling. The new trace saw **66** slices. At 64 the coordinator held 8,193 timing pieces. At 65 it needed 8,321 and at 66 it needed 8,397. The last slice still preceded the explicit end. There were 61 unsuccessful rolling searches before the sole verified terminal solve. No earlier consumer could free history. The failed searches establish what the bounded algorithm found, without proving infeasibility of every possible moving cut.
* Sparse Shared Rosette 1.2M at 50x failed at 2,458.411 program seconds with **16,427 of 16,384** command records. The last accepted high water was 16,235. Of 364 verified candidates, 327 committed and 36 became obsolete. There was one latched failure, 57 supply rests, 56 restarts and zero tickets after join. Compare 16,432 required at 2,611.978 seconds in 7.1 and a successful primary run peaking at 15,450. A particular line, time or exact overshoot is unsuitable as a regression oracle.
* Neither error involved a pool size rejection or retry. The first occurs on append. The second occurs after successful private planning and executable preflight, before reservation. Shrinking an executable prefix can leave **more** geometry pinned in both suffixes.

### Ownership and accounting

The [coordinator](../src/WindowPlanningCoordinator.cpp) checks the prospective state before moving an inspected slice and again with a verified candidate present. High waters describe accepted coordinator states. The [new measurements](atomic_planning_history.csv) include a simultaneous breakdown at the greatest command count. Other maxima can refer to different states.

| Owner | Storage and release |
| --- | --- |
| Producer and driver | The producer retains source records while constructing geometry and copies referenced records into slices. Adjacent slices can own the same anchor ID. Only its first occurrence activates. The 64-entry forward channel carries all message types. A producer can hold a pending push. The driver has a separate validated inspection slot. Neither is part of the coordinator deque. |
| Current entry | Later slices remain in order, including all initial input before first activation. A moving active plan owns normal inputs, the B-to-S stop geometry and its exact S remainder. Its independent B cursor owns the unsplit suffix. The stationary cursor aliases the plan's remainder. Count that remainder once. |
| Candidate | One private solve at a time. The same categories apply to its result. Terminal results only need normal inputs and associations. The candidate cannot spawn a descendant. Initial or restart activation, or the combination of moving activation and the matching decision, promotes it and releases the previous coordinator state and consumed slices. Receipt of the chain end survives promotion. |
| Alternative | Drop the obsolete candidate, its retry state and the active B cursor. Preserve S, the owning plan, later slices and any stream error. Classify a pending result after service. Private planning may use predicted S. Submission still requires matching stationary evidence and Run authorization. Revocation can require a fresh solve. |
| Publication and delivery | Upload, backend and accounting ticket references share the immutable plan. The IPC frontend retains NRT associations locally. A cancelled writer must quiesce. Slot return alone releases no logical effect. A plan can outlive its coordinator reference until the final disposition and dependent effects drain. No extra copy per reference is charged. Peaks of two live tickets are observations, not a proof of transport storage bounds. |
| Presentation | Ordered marker effects borrow the selected association. The tracker copies active metadata, retains detail for 80 entered chunks and drains ordered block closures on selected completion through the source ID. A crossing command can outlive B and S. Unentered work closes no block. Completed blocks and line flags accumulate for the program and snapshots copy them again. |

The [limits](../src/include/machine/WindowPlanningCoordinator.h) apply together. A value equal to a limit fits.

| Resource | Previous | Current | Basis |
| --- | ---: | ---: | --- |
| Retained slice messages | 64 | 128 | 16,384 / 128 at the producer's dense timing-piece publication target. Independent of the channel size. Duration, anchor placement, reconstruction and final flush can produce smaller slices. |
| Timing pieces | 16,384 | 16,384 | Sum each retained piece's knot intervals or one for a piece without intervals, including both physically stored partitions and B. Normal inputs carry no timed geometry here. |
| Command records | 16,384 combined | 16,384 per entry, 32,768 combined | Active ownership plus all later slices form one entry. The sole speculative result must independently fit as the next active entry. Neither may consume the other's allowance. Before a candidate exists, the original read-ahead limit still applies. |
| Prepared payload | 64 MiB | 64 MiB combined | Both entries must fit together. The new charge also includes the vector capacities of timed activations and completion IDs for both routes. |

Count live command objects by size and charge vector storage by capacity. Include geometry headers, command and piece arrays, activation stations, source IDs, replaced intervals, geometric samples, knot intervals, active block and modal arrays and string capacities including terminators and WCS name. This string charge conservatively includes inline storage. Count each immutable curve by address once across all owners, including replaced source curves, spline controls, derivative nets, knots and arc-length tables. Equal values in separate allocations still cost twice. The command identity count is diagnostic only. A repeated ID can own another full record, presentation and different activation responsibility.

**Measured overlap.** Sparse candidate 565 held 17,882 records for 7,453 distinct IDs. It had 14 later messages, 1,828 timing pieces, 13,643 curve references to 5,262 curves and 31,606,504 charged bytes, including 10,294,584 bytes of nested presentation charge.

| At peak commands | Later | Normal inputs | B | Stop geometry | S remainder | Total |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Current entry | 2,423 | 2,412 | 2,665 | 17 | 2,649 | 10,166 |
| Candidate | 0 | 2,665 | 2,525 | 38 | 2,488 | 7,716 |

Across 676 verified candidates the largest sampled candidate was 7,743 records. All 34 observations above 16,384 combined included the moving cursor. Recovery results peaked at 15,065 combined. Choosing 16,432 as a new aggregate would already fail this repeat. The per-entry rule follows the single-successor ownership limit and preserves the old independent working set for each possible active state. The byte and timing guards still reject costly combinations. There is no guarantee that every chain or every route schedule fits.

Counting IDs alone hides real allocations. Reconstructing B from S would lose the original partition. Releasing later slices at solve or submission would lose input on stale admission or alternative selection. Repackaging slices changes the sequence visible to planning. Instead keep the existing reclamation points and the producer's publication policy. At the gentle terminal solve 2,165 slice records, including 65 repeated anchors, coexist with 2,100 normal inputs. A message allowance tied to dense publication covers that workload without changing the proof search, partition, timing or producer queue.

### Progress and failure

The driver pumps planning before taking further input. With a pending result, upload or candidate it services delivery and controls and can defer the inspected message. A full forward channel sleeps the producer with cancellation wakeup. Feedback is independent. An exhausted open S still waits for ordered input. An end can be accepted at the exact slice limit because it occupies no slice. An intervening slice cannot be skipped. If the current history cannot advance and the inspected slice exceeds a bound, report the required and allowed counts as an epoch stream failure. Waiting for a producer blocked behind that slice could never make progress.

A post-solve history excess stays private and carries the original initial, moving or restart target. An obsolete moving failure can be discarded after selection. A current failure follows the independent protected failure transaction through trusted rest, with restart inhibited. Neither case creates a stationary cut, permits partial publication or consumes an executable capacity retry. Demand, emergency stop, fencing and service ordering are unchanged.

### Temporary allocations and other owners

The [history patch](../tools/atomic_planning_history.patch) adds owner samples at candidate checks and late dense appends, forward and producer statistics, pending closure high water and [allocation probes](../tools/PlanningHistoryProbe.h) only to the disposable diagnostic. The Linux probe tags ordinary C++ allocations on the synchronous planning thread from before `load()` through working-state cleanup on each dirty pass, including passes below the rolling threshold. It subtracts same-pass releases. It measures requested bytes, excluding pre-existing storage, other threads, allocator bookkeeping, direct C allocations, over-aligned allocations and stack. Its replacement allocation functions and logging perturb scheduling and process RSS.

* `work_loaded` measures new live bytes after reconstructing the selected geometry, deduplicating command IDs in the working view and populating the planner input deque. `work_peak` includes trial partitions, solver work, materialization, finalization copies, result allocations and diagnostic scratch. `work_remaining` includes allocations surviving that pass, such as a winning result or cached failed prefix keys. These are independent maxima. Adding them or adding the full result charge to the work peak would double count.
* Gentle's terminal pass measured 24,141,544 loaded, 94,190,265 peak and 5,654,660 remaining. Before that pass 29,737,263 bytes were charged to slices alone. The final accepted charge was 32,511,915 bytes. Sparse Rosette peaked at 31,928,144 new live bytes during a pass and 31,711,720 accepted bytes across passes. The 64 MiB limit governs retained prepared payload only. Rejected private results can also exist temporarily before classification.
* The forward queue reached 64 on both inputs. The producer's source high waters were 2 and 192 respectively. Pending ordered closures peaked at 2,101 and 5,966. That queue depends on interpreter lifecycle traffic, including blocks without motion. There is no general bound on it from command count alone. Its contents, completed program history, selected diagnostics, detached ticket references, fixed plan headers, executable arrays, allocator overhead, inspection and channel payloads and Simulation jerk samples are outside the coordinator charge. This stage establishes neither a hard process heap ceiling nor locked-memory sufficiency.

### Reproduction on Linux

Use a fresh directory for each generated tree and result set. Reuse the original `build/phase7/inputs` if its manifest matches, otherwise generate it once with the 7.1 recipe in a fresh build tree. The identified source Rosette lacks G64. The generator inserts it and translates coordinates only in isolated files. Each child gets fresh copies and no operator parameter stores or session tables. These are Simulation-only commands. For pre-change comparison use a 6492eed trace build and the 7.1 sparse invocation. With the updated runner, `--modes shared` selects just the affected endpoint for the long repeats.

```sh
python3 tools/atomic_planning_source.py --history
cmake -S build/phase7-history/source -B build/phase7-history/bin -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build build/phase7-history/bin --target ngc_simulation_diagnostic -j8
python3 tools/atomic_planning_phase7.py build/phase7-history/short --history --fixtures gentle linear --rates 1 50
NGC_BENCH_SPARSE=1 python3 tools/atomic_planning_phase7.py build/phase7-history/sparse --history --fixtures full --rates 50 --modes shared
python3 tools/atomic_planning_phase7.py build/phase7-history/regular --history --fixtures full --rates 1 50 --modes shared
python3 -B tools/atomic_planning_history.py build/phase7-history/{short,sparse,regular} > build/phase7-history/history.csv
```

The [report](../tools/atomic_planning_history.py) reuses 7.1 accounting checks, verifies fixture digests and compares completed endpoints and markers with retained Legacy results. It requires matching aggregate normal fingerprints on uninterrupted completed trajectories. `atPeak_*` fields come from one observation. `sampledMax_*` fields cover the logged history checks. `over16384` counts samples above the former combined record limit. Zero work counters on Legacy mean the coordinator was absent. Each row includes the diagnostic digest. Some compilation and focused testing overlapped the regular Rosette observations. Use the measurements for resource and outcome checks only.

### Deterministic regression coverage

Run `cmake --build build --target ngc_window_pool_tests -j8` and `ctest --test-dir build -R '^ngc_window_pool_tests$' --output-on-failure`. The [pool suite](../src/PlanningWindowPoolTests.cpp) exercises the following cases without an external program file.

* `denseHistory` generates the 2,100 rounded coordinates and partitions the prepared curve at shared anchors. It verifies an unsuccessful search at the old limit, rejected slice 65 with ownership intact, no moving publication under the current search and a terminal candidate covering all stations and the endpoint under the new budget.
* `overlappingCommandHistory` reproduces the **exact count** from 7.1 with synthetic collinear stations. Nine active records plus four later groups of 1,368 give 5,481. The candidate adds seven earlier records and two copies of each later group, giving 16,432 combined. The old aggregate rejects the moving result. The same records now fit. This isolates the charge independently of Rosette's actual geometry or decision schedule.
* `historyOwnership`, `historyBytes` and `historyLimits` exercise promotion, candidate backpressure, obsolete release, inspection retry, independent candidate excess, aliased versus copied curves, nested presentation strings and individual guards. Existing `failureOwnership` checks current versus stale candidate excess and persistent invalid input.
* `exhaustedHistory` uses the shared driver in whole-chain mode. Slice 129 precedes an end. The driver leaves the end queued and reports one latched failure at rest with no solve, publication, marker or live ticket. Existing recovery, blocked delivery, reclamation and fencing tests remain enabled.

### Outcome comparison

* **Gentle, 1x and 50x.** Both modes completed with normal fingerprint `7400498195169737329`, 33 normal chunks, 8,401 normal execution spans and 2,100 markers at (0.208459899846, 0.021969085276, 0) inches. Polynomial time agrees at 1.802712908 s. Legacy also consumed one microsecond of tail padding. Shared needed no moving decision.
* **Dense line control.** Both 1x results match the retained 24-plan fingerprint `13794247130610835163`. Shared 50x repeated the 7.1 fingerprint `11746994122792915371`, 11 alternatives, ten restarts and one exhausted closure. All four completed with 2,100 markers at (0.21, 0, 0).
* **Rosette 1.2M, 1x.** The 20-second Shared sample matched the retained Shared fingerprint `5193644948906325104`, 2,437 markers and the same commanded Stop position within 1e-8 inches. This sample ends during execution.
* **Sparse Rosette 1.2M, 50x.** All 609 committed windows activated. All 5,162 entered chunks completed. There were 457 successors, 151 spontaneous alternative selections and 151 automatic restarts. The remaining 67 verified results were obsolete. The observer spent 13.225 s in 401 completion-history copies over 116.006 s wall. This run passed through the old failure region without a history error.
* **Regular Rosette 1.2M, 50x.** All 604 committed windows activated and all 5,510 entered chunks completed. There were 59 successors, 544 spontaneous alternatives and 544 restarts, with three obsolete candidates. The observer spent 321.405 s in 22,596 copies over 421.560 s wall. The 15,275-record maximum occurred in recovery with no active B cursor. The maximum charge was 27,128,901 bytes and the largest work peak was 32,071,918 bytes.

Both full accelerated runs crossed **1,200,001 continuous markers plus three individual markers**, matching 7.1 Legacy. Both finished at (2.3622047244094486, 2.952755905511811, −0.19685039370078738) inches with ABC zero. All completed comparisons agreed within 1e-8 on every axis, with no capacity retry, latched planning failure or outstanding ticket. The sparse and regular full normal fingerprints were `9189585162889083731` and `7109535484061149496`. The 7.1 Legacy fingerprint was `6171216793219617747`. Different routes change the next solve's entry and the aggregate includes obsolete work. Normal equality across these runs would be an invalid oracle. Endpoint and count agreement alone cannot prove complete trajectory identity.

The frequent observer contends for the session mutex. During accelerated starvation the executor can choose the alternative before the next solve starts, releasing B before a recovery result coexists with S. Faster supply can increase simultaneous retention. Copy times overlap other work and the probe itself changes allocation costs. Neither polling period provides a worst-case route schedule. No performance change or physical timing conclusion follows from the comparison.

### Release verification and scope

With benchmarks idle, run both permitted Linux Release suites consecutively. The exclusion keeps the physical executable out of CTest.

```sh
cmake --build build -j8
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc721-release1.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc721-release2.log
```

The focused suite passed. Both consecutive Release runs passed **18/21** in 147.59 s and 147.52 s. The three IPC suites passed twice, taking 50.26 s for window manager, 45.84 s for windows and 42.70 s for general IPC in each run. Replacing only trailing elapsed seconds with a common token yielded exact matches against `/tmp/ngc71-release1.log` and `/tmp/ngc71-release2.log` respectively. The existing first failures remain moving Simulation snapshot timing in `ngc_tests`, following-error handling in `ngc_mesa_tests` and Huanyang rejected startup Stop validation in `ngc_physical_backend_tests`. Cases after those failures remain unverified. The source Rosette, real_parameters.var and operator tool-table digests were unchanged. Regenerating the diagnostic sources and the history CSV reproduced the instrumented translation units and retained results.

**Phase 7.2.1 is complete for the bounded coordinator history and Linux Simulation fixture scope.** The next proposed stage is **7.2.2, executable window and slot sizing**, including combined normal and alternative payloads, oversized and unsplittable cases and bounded retry progress. Event reservations, conservative per-tick traversal, IPC staging, total simultaneous memory and locked-memory validation remain open. Before enablement, account separately for presentation and other downstream history, transport-held references and transient allocation peaks on the target host.

Legacy remains the default. Shared stays opt-in. No change to ABI 13, protective demand, RT code, verified motion, delivery, recovery or lifecycle invariants was required. The hardware-free IPC regressions and prior configured RT execution and deadline-fault tests on CPUs 15 and 3 retain their own scopes. These Simulation measurements do not qualify Machine. No physical execution, commissioning, host configuration change, performance optimization or control-latency verification was performed.

## Phase 7.2.2 Executable window and slot sizing

**Retain two slots, 40 chunks and 4,096 markers per complete window.** These bounds cover the Linux Simulation fixtures with the current partitioner. They deliberately exclude some valid geometry. A slightly longer gentle curve demonstrates the limit. Increasing capacity until that example passes would only move the boundary. Shared remains opt-in and Legacy remains the default.

### Linux Release layout and admission limits

The [layout measurements](atomic_planning_layout.csv) come from a Linux x86-64 Release build with Clang 22.1.8 on top of `5dc9239`. All sizes below are bytes. All listed records have alignment 8 except the pool object, which has alignment 64.

| Storage | Bytes | Contents |
| --- | ---: | --- |
| PlanChunk | 98,408 | 256 normal and 16 independent tail polynomials at 336 each, 256 markers at 24, 16 scheduled events at 32 and 360 other bytes including counts and padding |
| Slot | 3,936,912 | 3,936,320 in 40 chunks, 576 for the descriptor including both 16-byte range summaries, two 8-byte generation cells |
| Slot array | 7,873,824 | Two complete slots, aligned to 8 |
| PlanningWindowPool | 1,984 | Includes two 40-byte tickets, ingress and reply channels, indices, handles and other control state |
| Pool plus array | 7,875,808 | Excludes allocator overhead, peer state and the surrounding executor |
| Ingress and reply records | 24 and 128 | Handle and report respectively. Each report includes a 96-byte disposition and 32 bytes of progress. The embedded rings store three and nine records including sentinels |
| Separate executor channels | 176, 608, 184 | WindowEvent, ExecutionEvent and WindowFailureReply respectively, before any channel wrapper |
| Transport values | 488, 536, 64, 98,440 | Reserve, Request, Reply and indexed Upload respectively. Only the last contains a chunk |

The [pool](../src/PlanningWindowPool.cpp) stores the normal range followed by its on-path alternative. Terminal plans have no alternative. The moving exit selects either that alternative or a different resident window. An alternative uses ordinary execution spans and has its own independent tails. Each packet needs nonempty normal motion and an independently verified stop, including stationary padding where applicable. The 16-entry array is reserved for that stop. Retain its limits and proof even at internal seams. [Phase 1](atomic_planning_phase1.md#deterministic-tests) already found an on-path stop fitting X 1.31 while the independent tail exceeded it.

* One slot physically reserves 10,240 normal execution spans, 640 independent tail execution spans, 10,240 marker records and 640 scheduled events. Across both ranges together, admission allows only 4,096 markers and **zero scheduled events**. Continuous packet proof and publication reject any such event. Standalone spindle operations retain their existing ordered execution path. They contribute no continuous packet splits. The physical array still costs 20,480 bytes per slot. Tail storage costs 215,040 bytes per slot before counts.
* The [compiler](../src/TrajectoryCompiler.cpp) packetizes actual emitted polynomials after materialization and activation resolution. A packet closes on either the polynomial limit or the next indivisible group of markers exceeding remaining space. Each resulting packet requires another tail. Sum the two independently packetized ranges. Rounding the combined execution span count up to packets can underestimate both a range boundary and marker-driven splits.
* For C occupied packets, P normal execution spans across both ranges, T independent tail execution spans and M markers, occupied fixed storage is `98,408 C`. The report's `used` estimate excludes unused array elements but keeps the packet headers and padding. It is `360 C + 336 (P + T) + 24 M`, at most **3,768,384** bytes per admitted slot. Across both slots the corresponding bound is 7,536,768 bytes. These are structural upper bounds. Seam, traversal, event and proof gates may exclude particular combinations. Neither occupancy measure adds to the already allocated slots.
* One active owner and one speculative successor can fill both slots. A third descriptor cannot enter before activation and reclamation permit it. One slot would prevent overlapping active and ready motion. An extra slot would cost another 3,936,912 bytes without authorizing a second descendant. One additional packet per slot costs 196,816 bytes across the pair. Raising the logical marker limit would consume more event credits without changing the inline arrays. Even now a full single window charges up to 4,217 route events and two individually legal windows can encounter event pressure.

### NRT copies and simultaneous ownership

A `PlannedExecution` header measures 1,208 bytes including embedded optional storage for the 920-byte window and its 448-byte stop. A timed activation is 40 bytes. Count the backing vectors separately from these headers. The coordinator, stationary remainder alias, upload, local ticket and execution accounting can all reference the **same** plan. They do not each allocate a copy. Staging writes a separate complete packet to the resident slot. The peer validates its own staged bytes. Final dispositions and ordered effect drain release associations independently of slot return.

For N normal and A alternative packets, populated plan arrays use `98,416 N + 98,408 A` bytes. Two fitting plans therefore have at most 7,873,280 bytes of populated elements. Together with the pool and both slots that gives a conservative 15,749,088 bytes for these specific owners before vector slack, headers and transient copies. Actual NRT allocation follows vector **capacity**. The [payload probe](../tools/atomic_planning_payload.patch) samples these capacities once per verified result before classification. It also records the active plan, including when retained for recovery. The [payload CSV](atomic_planning_payload.csv) reports each plan’s capacity in `peak_arrays` as a run maximum. Its `peak_pair` includes both arrays of each distinct owner. It does not assert that either slot was still occupied at that instant.

[Finalization](../src/include/machine/TrajectoryPlanner.h) transfers the alternative vector and constructs a new ExecutionItem vector from the normal PlanChunk vector. Moving fixed arrays leaves their source storage live through assembly. `peak_finalizing` includes the source normal vector once, with the active and candidate arrays. At 40 populated normal packets this copy alone adds 3,936,320 bytes. Private results may exceed admission limits before rejection. The two-plan calculation excludes detached tickets, prepared history, nested metadata, solver memory and allocation overhead.

The separate `MATERIAL` probe samples successful compilations including trial routes. It records simultaneous capacity bytes for result packets, emitted polynomials and materialization shadow records. `at_material_*` comes from the largest sum at one such return. `maxExtraPackets` measures packets above the ceiling of the emitted execution span count divided by 256 for one compilation. Another successful proof can coexist during a search. These samples exclude failed intermediate passes and other scratch allocations. Gentle reached 3,247,464 + 2,822,736 + 13,032,144 = **19,102,344** bytes in these three vectors. Its subsequent finalization reached 6,495,192 bytes in packet arrays. Adding those peaks would count the same packets twice. The [7.2.1 allocation probe](atomic_planning_history.csv) observed 94,190,265 bytes across the whole gentle planning pass. That broader measurement overlaps these allocations too.

### Measurements and execution comparisons

The runs cover 970 verified Shared results, including obsolete candidates. Blank obsolete maxima mean no matching candidate. Columns prefixed `peak_` are independent maxima. Fields grouped under `at_chunks`, `at_combinedMarkers` and `at_used` describe individual witnesses. The table gives independent maxima across both ranges. The last column is the combined backing capacity of the active and speculative packet vectors.

| Simulation input | Chunks | Markers | Normal execution spans | Tail execution spans | Used bytes | NRT pair bytes |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Gentle, both rates | 33 | 2,100 | 8,401 | 161 | 2,939,112 | 3,247,728 |
| Dense line, 1x | 4 | 200 | 805 | 10 | 280,080 | 787,296 |
| Dense line, 50x | 4 | 193 | 774 | 10 | 269,496 | 787,296 |
| Both 30k feeds, 50x | 7 | 1,381 | 924 | 49 | 360,192 | 1,377,808 |
| Adaptive, 50x | 7 | 176 | 1,421 | 37 | 496,296 | 1,279,392 |
| Pockets, 50x | 6 | 503 | 1,338 | 34 | 474,552 | 984,128 |
| 100k regular, 50x | 12 | 2,828 | 969 | 85 | 426,336 | 1,968,272 |
| 100k sparse, 50x | 8 | 1,614 | 924 | 56 | 360,192 | 1,574,640 |
| 1.2M sparse, 50x | 12 | 2,854 | 987 | 87 | 433,344 | 2,263,552 |

The per-packet maxima reached 256 execution spans, 256 markers and ten independent tail execution spans. The largest marker-driven increase in one compiled range was eight packets above the polynomial-only minimum. Sparse 1.2M window 93 used seven normal and five alternative packets, with 542 + 445 execution spans, 57 + 29 independent tail execution spans and 1,591 + 1,263 markers. Pockets window 9 split its 503 markers almost evenly, 250 + 253. Checking one range at a time would miss this demand.

The [7.1 primary](atomic_planning_phase7.csv) Shared 1.2M peak was 2,888 markers in a run peaking at 12 packets. The [trace](atomic_planning_phase7_trace.csv) reached 2,854 before history failure. The retained Legacy 1.2M solve series peaked at 14 packets and 3,141 markers including alternatives that Legacy never uploaded. That larger population also fits the proposed slot counts. In Shared, 40 packets leave seven above Gentle and 4,096 markers leave 1,208 above the largest observed marker total. Including Legacy leaves 955 markers. This margin accommodates variation in cuts and proof lengths. The boundary tests below show why neither number guarantees arbitrary inputs.

All completed repeats matched retained Legacy marker totals and final XYZABC within 1e-8. Uninterrupted completions matched the aggregate normal fingerprint. The [report](../tools/atomic_planning_payload.py) independently reconciles the candidate counts against 7.1 instrumentation, removes explicitly obsolete IDs and joins selected alternatives by window ID. On these completed runs the remaining plans all activated. Their normal effects plus selected alternative effects match entered and completed packets, execution spans and continuous markers. The partial Stop sample is excluded from that identity.

* Gentle matched `7400498195169737329` at 1x and 50x. The dense line repeated `13794247130610835163` at 1x and the prior Shared `11746994122792915371` at 50x with 11 alternatives, ten restarts and one exhausted closure. Both 30k feeds, Adaptive and Pockets completed without supply rest.
* Regular 100k at 50x spent 5.104 s copying snapshots 6,437 times. It selected 20 alternatives and discarded one candidate. Sparse 100k spent 0.091 s in 52 copies, took 74 successors and matched Legacy without an alternative. Both crossed 100,004 markers, including 406 from selected alternatives in the regular run. The polling interval changes contention and which histories coexist. Copy time overlaps other work.
* Sparse 1.2M at 50x completed in 121.312 s wall with 15.827 s in 412 copies. Of 697 verified candidates, 608 activated and 89 became obsolete. Discarded candidates reached 11 packets and 2,565 markers. All 5,230 entered packets completed. There were 393 successors, 214 alternatives and 214 restarts. Of 1,200,004 markers, 1,200,001 were continuous including 5,176 on alternatives. XYZ ended at (2.3622047244094486, 2.952755905511811, −0.19685039370078738) inches with ABC zero. The 20-second 1x sample repeated the 7.2.1 Stop position, 2,437 markers and `5193644948906325104`.
* The 50x full fingerprint `15920047625673237568` includes discarded work. The [7.2.1 history runs](atomic_planning_history.csv) had 151 sparse and 544 regular alternatives. Different selections change subsequent entries. Use the retained regular full run for comparison. This stage repeated full accelerated playback with sparse observation and compared both polling intervals on 100k. No supply delay was injected in the benchmark. These spontaneous accelerated Simulation results do not establish Machine behavior or worst-case timing.

### Admission, progress and regression coverage

The planner preflight previously checked traversal before finishing its marker count. A simultaneous traversal excess could hide a whole-window excess that reservation would report. The shared NRT count check now runs before traversal in preflight and supplies local and frontend reservation with the same combined counts. The peer sees only range lengths at Reserve. Both writers independently verify the resident bytes at publication, including packet sizes, markers, identifiers, finite PVA, dynamics, positions, branch links and independent stops. Local associations are checked against the staged packets and frontend associations before transfer. Admission still rechecks the moving seam and event availability. Busy storage and deferred event admission wait for service. Neither triggers a smaller solve.

[Coordinator](../src/WindowPlanningCoordinator.cpp) retries start from the original exact entry, spending the verified candidate's physical IDs. Each retry yields for observations and controls. The lower target halves down to two timing pieces, with the previous target excluded. Splitting a line leaves a remainder, so a two-piece minimum ensures progress past at least one complete piece. Each pass keeps at most eight cuts and six speed attempts per cut with up to two suffix probes per attempt. The five-retry limit bounds the additional search to 240 cut/speed pairs. No new stationary boundary is permitted. A demonstrated excess describes a specific plan. Exhaustion cannot prove that no other partition exists. The final retry now reports its last proof failure when available without attributing an earlier attempt's error to that pass.

The [focused suite](../src/PlanningWindowPoolTests.cpp) separates injected pressure from fixture observations.

* `gentleCapacity` extends the same rounded gentle curve. With 2,560 commands it produces a terminal 40-packet plan. At 2,561 it needs 41. The five smaller searches fail proof, ending with an unreachable prefix exit speed on Linux. No partial plan is exposed. `denseHistory` still verifies the original 33-packet case.
* `markerPressure` distributes 4,096 stations over 64 lines, below the ordinary 700-piece threshold. One more marker in whole-chain mode reports 4,097 required and 4,096 allowed even with injected traversal pressure. Rolling mode proves an earlier moving cut in one retry with fresh chunk, execution span, marker and window IDs. Selecting its alternative and solving from S preserves all activations and reaches X 512. `boundedSearch` retains its smaller injected budgets.
* `unsplittableMarkers` puts 257 stations on one emitted execution span. The compiler reports 257 required and 256 allowed before a complete candidate exists. `protectedMarkerFailure` places this pressure after a valid moving entry. The driver reaches trusted rest, credits only two selected markers, latches one failure and drains without restart. `movingExcess` exercises obsolete and current private results, late selection and a fresh failure scoped to restart.
* `combinedCapacity` compares local and peer admission with 20 + 20 packets and 2,048 + 2,048 markers. It rejects 20 + 21 packets and 2,048 + 2,049 markers independently. A full packet exercises 256 normal execution spans, 16 tail execution spans and 256 markers. The 16 physical scheduled event entries fit the array but invalidate continuous publication. The suite also checks one-over writes, malformed peer lengths, private cancellation, admission pressure, disposition drain, generation reuse, stale access, protective demand and epoch fences.

Prepared history retains its separate 128 slices, 16,384 timing pieces, 16,384 records per entry, 32,768 combined and 64 MiB guards. History failure does not consume an executable retry. No benchmark repeat had a capacity rejection, latched failure or outstanding ticket at teardown.

### Reproduction on Linux

Use a fresh diagnostic tree and result directories. Reuse the isolated 7.1 inputs after checking the manifest, or generate them once with `python3 tools/atomic_planning_inputs.py build/phase7/inputs` in a fresh tree. The original Rosette lacks G64. The generator inserts it and translates coordinates only in isolated copies. Each child gets a private working directory. The runner keeps stderr separate until exit to prevent buffered diagnostics from splitting metric lines. No ordering between the two streams is inferred. Only the disposable Simulation tree includes the probes. The retained rows contain its binary digest. Some compilation and focused tests overlapped the observations, so use these results for sizing and execution checks.

```sh
d=build/phase7-payload
python3 tools/atomic_planning_source.py --payload
cmake -S "$d/source" -B "$d/bin" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$d/bin" --target ngc_simulation_diagnostic -j8
python3 tools/atomic_planning_phase7.py "$d/pairs" --payload --fixtures gentle linear --rates 1 50
NGC_BENCH_SPARSE=1 python3 tools/atomic_planning_phase7.py "$d/sparse" --payload --fixtures full --rates 50 --modes shared
python3 tools/atomic_planning_phase7.py "$d/regular" --payload --fixtures 3600 1828.8 adaptive adaptive_pockets 100k --rates 50 --modes shared
python3 tools/atomic_planning_phase7.py "$d/sample" --payload --fixtures full --rates 1 --modes shared
NGC_BENCH_SPARSE=1 python3 tools/atomic_planning_phase7.py "$d/observer" --payload --fixtures 100k --rates 50 --modes shared
python3 -B tools/atomic_planning_payload.py "$d"/{pairs,sparse,regular,sample,observer} \
    --layout "$d/layout.csv" > "$d/payload.csv"
```

### Release verification and scope

With benchmarks idle, run both suites consecutively even after a nonzero result. The exclusion avoids invoking the physical executable.

```sh
cmake --build build -j8
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc722-release1.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc722-release2.log
```

The focused suite passed. Both consecutive Release runs passed **18/21** in 148.31 s and 148.29 s. All three IPC suites passed twice. Removing only trailing elapsed times gave exact matches with the corresponding 7.2.1 logs. The same first failures remain in `ngc_tests` (moving Simulation snapshots), `ngc_mesa_tests` (following-error latch) and `ngc_physical_backend_tests` (rejected Huanyang startup Stop). Later cases in those executables remain unverified. Regeneration reproduced the four instrumented source files and both CSVs byte for byte. The original Rosette, operator tool tables, real_parameters.var and prompt.md retained their pre-run digests.

**Phase 7.2.2 is complete for Linux Release executable sizing and the stated Simulation and hardware-free regression scope.** The next proposed stage is **7.2.3, event reservation and blocked-drain progress**. Conservative per-tick traversal, IPC staging, total simultaneous memory and locked-memory sufficiency remain separate resource checks. ABI 13, RT execution, independent protective demand, history guards and selection rules are unchanged. No physical backend, commissioning, host changes or control-latency verification were involved. These measurements do not qualify Machine.

## Phase 7.2.3 Event reservation and blocked-drain progress

**A shared window that passes admission has room for all selected route effects through its guaranteed rest with zero further core dequeue.** This holds even when the peer already holds an unsent record and the wire ring is full. A stalled reader can postpone a new admission, acknowledged recovery or logical completion indefinitely. Feed Hold can deliberately suspend execution. Stop, loss of trust and safety actions can supersede the selected route. The guarantee in those cases covers the executed prefix and the applicable interruption records.

### Accounting at the executor

The [accepted invariant](atomic_planning_windows.md) applies separately to each bounded channel. The [provisional ledger](atomic_planning_protocol.md#local-event-ledger) allowed 8,192 entries including 64 for other traffic. The [pool](../src/include/machine/PlanningWindowPool.h) already deducts those 64. Its dedicated 8,128 route entries are the entire usable budget. None of the separate capacities below can increase it. Both [local SPSC](../src/include/machine/SpscChannel.h) and [IPC](../src/include/machine/IpcRing.h) rings allocate one additional sentinel.

For a range R, C(R) = markers(R) + 3 * chunks(R). Define W(A) = C(A.normal) + C(A.alternative) + 1, with an empty alternative costing zero. Let O be the producer's upper bound on unread route records, including previous windows, and E the number of normal effects emitted since entering A, including any already dequeued. [Admission](../src/PlanningWindowPool.cpp) requires the following bounds.

```text
Initial or stationary restart A        O + W(A) <= 8128
Moving successor N before B            O + C(A.normal) - E
                                         + max(C(A.alternative) + 1, W(N)) <= 8128
```

The consumer checks identity, PVA, predecessor, phase and work limits before granting credits. It checks E <= C(A.normal) and tests the required count against capacity before subtracting it. The writer can have just one unactivated submission. No other writer or event class can consume route space. The [executor](../src/ProductionExecutorWindows.cpp) recomputes outstanding work from immutable descriptors and its cursor. It needs no independently mutable reservation counter.

* Entering a chunk emits acceptance and markers at zero. The [normal cursor](../src/ProductionExecutorCore.cpp) advances each marker once, including coincident markers, exact parameter one and the zero of the next execution span even when no time remains. Hold and Resume preserve that cursor. A completed chunk adds one decision and one retirement. The decision itself identifies Internal, Successor, Alternative or Complete. Terminal or supply completion adds exactly one stationary WindowRest after endpoint validation. Continuous packets reject scheduled outputs. Standalone spindle ordering and independent stop tails are unchanged.
* Emission moves one credit from future to occupied. Only dequeue frees occupied space. During A's normal range, O increases with E unless the reader drains. At B the executor either returns A and starts N with E reset, or irrevocably selects A's alternative through S. Neither choice emits an extra branch record. After selection only the chosen suffix remains due. During Alternative no moving candidate can enter. A later restart requires a new stationary check and a matching Run generation.
* Rejection or revocation grants no route credit to the candidate. A current planning failure inhibits successor and restart entry, retains the selected path to rest and reports separately. A moving failure consumed after alternative selection is obsolete. A fault tail can use the decision slot for FaultTail. Its independent polynomials have no route markers, normal retirement or WindowRest. Retiming incompatibility can fault earlier. Stop, Disable, emergency stop and faults abandon unexecuted work with a disposition and applicable cursor, without synthesizing missing completions. Unused obligations disappear only on irreversible choice or abandonment. Issued effects stay occupied.
* One window costs at most 4,096 + 3 * 40 + 1 = 4,217. A moving predecessor needs at least one alternative chunk, giving a conservative adjacent bound of 4,096 + 3 * 39 + 4,217 = 8,430 before any dequeue. The two slot limits alone cannot prove joint fit. An initially excessive pair can become feasible as A emits and the reader dequeues. EventPressure keeps the submitted handle for repeated checks. Without sufficient drain by B it becomes Stale and the resident alternative runs. No late admission or geometry retry follows from pressure alone. Intrinsic count or traversal excess, bounded search exhaustion and the 7.2.1 history guards retain their own checks and failure paths.

### Independent channels and corrections

The table gives usable records. Each row has its own producer and admission rule. A pending bridge value has already left its source ring and still owes delivery.

| Traffic | Core | IPC | Protection and pending storage |
| --- | ---: | ---: | --- |
| Selected route | 8,128 | 64 | One peer pending and one proxy lookahead |
| ExecutionEvent including controls, holds and faults | 2,104 | 64 | Separate peer pending event, frontend consumes directly |
| Submitted handles and dispositions | 2 and 8 | 8 dispositions | Two live tickets, each at most Ok, Activated and final, so at most six core reports. One pending disposition at peer and one at proxy |
| Planning failure request and replies | 1 and 2 | 1 and 2 | One transaction retains both Latched and AtRest or Interrupted, or a single Stale or Interrupted. One pending reply at each end |
| Epoch fence | 1 | 1 | One registered epoch, one pending fence at each end |
| Window requests, uploads and replies | Private writer | 8 each | One ordinary transaction outstanding at the proxy, one request and reply position at the peer, one proxy reply lookahead. Each endpoint has packet scratch |
| Legacy items and controls | 8 slots and 16 controls sharing 24 ingress entries | 8 and 16 | One pending item and one pending control at the IPC bridge. Demand bypasses both |
| Storage returns | 2 generation cells | 2 release/acquire pairs | One tracked handle per slot at the peer. Reissue requires acquisition of the exact release |
| Demand and observations | Three-slot latest values | Three-slot latest values | Separate execution and window snapshots. Superseded values provide no ordered credits |

The [core](../src/ProductionExecutorCore.cpp) enters shared ownership at a stationary handoff with no queued legacy work, controls or unread core legacy effects. Legacy service moves cannot start during ownership. The 2,104 entries come from 8 * (256 + 5) + 16. The following bounds cover the window interval.

* The demand mailbox acknowledges generation, acceptance and mode in snapshots. Repeated or stale publications do not enqueue replies. A completed Feed Hold can emit one BackendHeld. Resume requires Run and emits no transaction reply. At 32 occupied legacy events the executor gates further held Run attempts and control servicing. A pending hold can finish. Stop can add one controlled BackendHeld, including from held rest. Disable can use the same braking path and adds no separate completion event. The stopped epoch suppresses repeat stops. A latched fault adds at most one BackendFault before reset. Protective demand, emergency stop and host faults bypass ordinary ingress.
* Previously an ordered control released its ticket at service, allowing new work against unread replies. Ingress cleanup could silently discard queued requests. Window-capable cores now retain each of 16 tickets until RequestCompleted dequeue, including negative replies. Successful fault reset reports before cancelling subsequent requests. Protective cleanup returns negative completions in ingress order. The legacy-only constructor retains its existing queue policy. A conservative bound from the last pass below the gate is 32 + 16 outstanding controls + one in-flight hold + one stop + one fault = **51**. This permits overlap in the estimate. Above the gate ordinary servicing cannot start another reset cycle. The bound assumes the session's latched emergency-stop lifecycle with recovery and shutdown before a new powered run. It does not assume a reader during braking.
* The [frontend adapter](../src/WindowFrontendBackend.cpp) previously allowed a service request during the registered epoch's Legacy ownership even though the core would refuse it. The pending control could then block an Enter request waiting for its accepted ingress count. The frontend now refuses such requests before wire publication, preserving the fault-reset exception during Legacy ownership. The [external endpoint](../src/ExternalExecutorRuntime.cpp) can hold one local interrupted-Resume refusal outside the wire counts. A core dequeue to the bridge returns a core ticket even if the wire is blocked. Downstream backpressure then bounds further intake independently.
* Each pool ticket survives physical return until final disposition dequeue. Private cancellation returns storage without a submitted disposition. A peer can reclaim its own ticket after copying a disposition, while the proxy still owns the plan. The [peer](../src/WindowPeerBridge.cpp) mirrors both returns independently and retries pending records without consuming another of that class. The [legacy bridge](../src/IpcExecutorBridge.cpp) continues demand and observation service. No new servo allocation, wait, traversal cutoff or channel size change is involved.

The [proxy](../src/WindowFrontendProxy.cpp) acquires the seal and generations independently, checks cumulative legacy, route, disposition and failure dependencies, and releases at most one delivery per pass. The adapter has one delivery value which must be consumed before further service. Finish precedes admission, activation precedes effects, and retirement waits for the selected effects it covers. A fence can arrive before its dependencies. A PlanningFailed fence also requires the matching failed-rest request. Local channels can be polled in different orders. [Execution accounting](../src/WindowExecutionAccounting.cpp) retains associations until effects and dispositions settle. The [coordinator](../src/WindowPlanningCoordinator.cpp) requires ordered supply rest, matching stationary PVA and fresh authority for recovery. Terminal acknowledgement, fence, final drain and ownership return must join before operation release. Connection loss invalidates delivery and cannot establish successful completion.

### Deterministic evidence

The [retained cases](atomic_planning_events.csv) describe the fixtures and asserted drain counts in [denseAdmission](../src/PlanningWindowPoolTests.cpp). These are injected pressure tests on a stepped shared core with constant position, one-second execution spans and a 125 ms reference period. The first chunk emits acceptance and 102 zero-parameter markers before checking N. No first-chunk retirement has occurred. The test keeps N's first chunk free of markers so the independent combined seam traversal gate fits. Both descriptors pass ordinary publication proof.

A's normal range costs 3,993 + 117 = 4,110. A's alternative costs 103 + 3 + 1 = 107 through S. N costs 4,018 or 4,019 through terminal rest, with 3,897 or 3,898 markers, 120 chunk effects and one rest. With O = E = 103 the first admission calculation includes A's first 103 effects once. These are checks of the calculated requirement and the subsequent actual unread queue size, without sampling a live queue in the servo.

| Case | First required | Action before B | Unread at rest | Ordered result |
| --- | ---: | --- | ---: | --- |
| Exact | 8,128 | Admit, no drain | 8,128 | Successor, terminal rest |
| DrainOne | 8,129 | Defer, pop acceptance, admit next tick | 8,128 | Successor, terminal rest |
| Miss | 8,129 | Defer through B, no drain | 4,217 | Stale N, alternative, supply hold |
| Failure | 8,128 | Admit, latch current moving failure, no drain | 4,217 | Revoked N, alternative, failed rest and PlanningFailed fence |

All four runs withhold every ordered read after setup until rest. Both physical generations return before draining. The test reconciles admission, activation, rejection or retirement, the exact sequence of chunk and marker IDs, execution span and parameter, branch and successor, one rest and matching stationary PVA. It checks acknowledged Run and failed-rest evidence separately. An early ownership handoff fails. Further cases cover the following boundaries.

* `alternativeBudget` uses a synthetic admission boundary with two already emitted effects. Three remaining normal effects plus the larger 16-event alternative require 19 free, even with a six-event successor. `capacity` checks Gentle's 2,200 events at 5,928 and 5,929 occupied. `pressure` carries real unread effects across epochs in the isolated harness. Existing endpoint, rolling, restart generation, fault-tail, cancellation, reclamation and epoch tests remain enabled.
* `blockedControlReplies` rejects the seventeenth outstanding control, replenishes exactly one by dequeue, then blocks 32 Hold replies with 16 more requests pending. Emergency stop returns storage and establishes safe outputs. Drain gives 32 holds, 16 ordered cancellations and one fault, **49** records. Successful reset precedes the cancellation of a following request. The interrupted route has only acceptance and its zero marker. `lifecyclePressure` separately verifies a rejected Resume and protected Stop as record 33.
* `proxyPressure` delays Finish, produces 82 effects before failure and services the peer 70 times with no frontend drain. The 64-entry ring fills, record 65 stays pending and the remaining 17 are still in the core at that point. The proxy can subsequently hold one lookahead. With Finish withheld, the selected route reaches protected rest and returns storage while the plan stays live. The test now verifies all 166 effects including both endpoint markers per chunk, the alternative decision, latch dependencies, rest, retirement, failure reply, fence and final handoff. The other bridge tests block replies, dispositions, failure and fence channels, check stale versus current protection and interruptions, and reuse returned generations. [Transport tests](../src/WindowTransportTests.cpp) exercise 2,000 generations in each cell while the route ring is full.
* The [Linux tests](../src/IpcTests.cpp) now check refusal of an ordinary control during registered Legacy ownership on both epochs. The existing [6.8c.1–3 cases](atomic_planning_phase6.md#stage-68c1-ordered-delivery-under-pressure) exercise a separate hardware-free peer, full route delivery, pending Finish, private cancellation, acknowledgement and drain in either order, loss, protection on both sides of latch acknowledgement, captured fences and shutdown. They inspect the mapping without servicing its queues. The earlier 6.8d.1–2 configured RT success and deliberate deadline-fault results remain separate evidence. No RT-host policy changes or repeated performance study were needed.

The [legacy overflow regression](../src/ProductionExecutorCoreTests.cpp) still demonstrates why a replenished legacy item stream has no equivalent unbounded blocked-reader guarantee. This proof starts at shared window admission. It assumes a valid session, single publisher, non-exhausted connection counters, immutable verified packets and continued executor service. Loss or teardown can invalidate delivery. Physical storage return and verified rest remain distinct from logical settlement. Injected stalls here do not measure spontaneous accelerated Simulation starvation, observer overhead, Machine throughput or deadlines.

### Reproduction and Release verification

Use the [Linux Release build](linux_build.md), with benchmarks idle and the hardware-free test peer. Run both full commands regardless of the first exit status. Exclude the test that invokes the physical executable.

```bash
cmake --build build -j8
ctest --test-dir build -R '^ngc_(window_pool|window_transport|production_executor|ipc_window)_tests$' --output-on-failure --output-log /tmp/ngc723-focus.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc723-release1.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc723-release2.log
for i in 1 2; do
    diff -u <(sed -E 's/ +[0-9.]+ sec$//' "/tmp/ngc722-release$i.log") \
            <(sed -E 's/ +[0-9.]+ sec$//' "/tmp/ngc723-release$i.log")
done
```

All four focused tests passed. Both consecutive Release runs passed **18/21** in 148.35 s and 148.29 s. All three IPC suites passed twice. Both complete logs matched the corresponding 7.2.2 logs after removing elapsed times. The same first failures remain in `ngc_tests` (moving Simulation snapshots), `ngc_mesa_tests` (following-error latch) and `ngc_physical_backend_tests` (rejected Huanyang startup Stop). Later cases in those executables remain unverified. The original Rosette, both session tool tables, real_parameters.var and prompt.md retained their initial digests.

**Phase 7.2.3 is complete for shared-window event capacity and blocked-drain progress on Linux Release within the assumptions above.** The next proposed stage is **7.2.4, conservative per-tick traversal validation**. IPC staging, total simultaneous memory and locked-memory sufficiency remain open resource checks. ABI 13, opt-in selection, legacy defaults and the existing proof gates remain in force. No physical backend was run. Hardware commissioning and Phase 7.3 control latency remain outside this evidence.

## Phase 7.2.4 Conservative per-tick traversal

**The old admission calculation missed a reachable endpoint.** At a 1 ms period the original Release core emitted **257 markers in one tick** on two individually valid windows. The new calculation rejects that handoff with `WorkCapacity`, returns the successor and takes the resident alternative. The adjacent 256-marker case still enters the successor, including the final zero-parameter group with no residual time. The production change is confined to NRT traversal verification. The servo, resource limits, ABI 13 and opt-in selection are unchanged.

### Time and rounding

[ProductionExecutorCore](../src/ProductionExecutorCore.cpp) calls `advanceActive` with one configured period P. The [window core](../src/ProductionExecutorWindows.cpp) gives its pool that same double. [WindowExecutionAccounting](../src/WindowExecutionAccounting.cpp) constructs the coordinator with the endpoint's reference period. The shared connection handshake and [peer bridge](../src/WindowPeerBridge.cpp) require agreement with the peer core. Local commit uses the planner's packet policy, which the session configures with the runtime period. Peer Finish uses its own limits and period. Both independently use the resident pool's P for traversal. The hosted clock schedules deadlines separately. Simulation accelerates by executing more individual ticks. Neither wake lateness nor playback speed increases P.

* Ordinary advancement starts with P. Hold and Resume compute the advance once and zero the outer time budget. The rate starts at one, becomes zero at hold and stays in [0,1] by clamping. The nearly stationary shortcut uses zero or one directly. Otherwise the old and new rates are averaged and multiplied by P. Even the rounded result cannot exceed P by monotonicity. The ordinary outer and inner residuals subtract the same consumed time. The inner loop continues across moving decisions. A partial step spends the entire residual. Rest, controlled stop and faults end route advancement.
* Assume finite positive P, verified positive durations and reciprocal powers, ordinary IEEE binary64 arithmetic with gradual underflow, round to nearest and no unsafe reassociation. Start at **any** cursor. Charge the already active execution span in full and allow its remaining cost in time to be zero. This covers accumulated cursor rounding from earlier ticks, subtraction of elapsed from duration, and even completion by rounded elapsed addition. Every subsequently entered execution span starts at elapsed zero. To cross it, the loop must spend its full stored duration. With less time, adding the smaller representable value to zero cannot reach the duration. Window completion uses consumed-equals-remaining or elapsed-at-duration, forces parameter one and immediately runs the endpoint and entry effects. The legacy 1e-12 completion tolerance does not apply.
* Let r be the residual before a subtraction. It stays in [0,P]. Rounding `r - consumed` can restore at most one upward spacing at P, even when a positive decrement disappears entirely. Telescope the subtractions up to the **first** possible violation. Reaching touch 65 takes at most 64 preceding consumptions. An earlier marker or transition violation needs no more. Thus the intervening full durations can total at most P plus 64 such spacings. This argument assumes no bound on the number of completions beyond the first violation. [Traversal](../src/PlanningWindowPool.cpp) now takes 64 successive `nextafter` steps toward positive infinity once per scan. Upward spacing cannot decrease. The resulting closed interval covers the accumulated error, including at binade boundaries. The allowance is about 1.39e-17 s at 1 ms. It bounds the distance between the first exit and the last entry. It does not require a partial cursor on a long polynomial to accumulate time exactly. This is a reachability allowance, never extra time given to the servo.
* In `roundedSeam`, A first spends exactly P, entering a final duration of 2^-64 s. On the next tick it emits one endpoint marker. N starts with 16 more such durations, then P, then another execution span with coincident zero markers. Each tiny subtraction leaves P unchanged. Adding the tiny terms first and then P, even rounding each sum down one step, put the last entry beyond the old prefix. Local rolling verification of N alone could not see A's marker. This explains why downward summation alone was insufficient.

### Route proof and work units

For each new execution span, `append` charges it and scans backward. The distance tested before charging an earlier execution span is the sum of durations **strictly between** the two. Each sum is rounded toward zero by one representable step after addition, giving a lower bound. Equality includes both incident endpoints. Any tick reaching the new execution span from the earlier one must fit that distance within the enlarged interval. When the scan stops, the true intervening distance is already too large, and later ends only increase it. Dropping that older history is safe even if another order of floating-point summation would round differently. The first excessive suffix fails before eviction. Prefix uses the same lower-bound arithmetic from entry. Zero residual may still retire a chunk and enter another.

`packet` continues normal history across chunks and from normal into alternative. It copies that history at **every** branch and checks the entire independent cubic tail on the copy. No padding time or work leaks back into the ordinary path. `incoming` takes the maximum prefix execution-span count across those copies and the ordinary prefix. A tail adds no markers, outputs or further chunk decisions, so the ordinary prefix dominates those counts. This can combine maxima from different futures. The saved normal suffix ends at B before appending A's alternative. It even ignores the last normal duration in its backwards distance. Adding that suffix to N's incoming bound gives each side a whole enlarged tick. This can reject feasible pairs but covers any division of time between A and N, including N's alternative through S and any independent tail. Checks within each window cover starts after the seam as well.

| Resource | Analytical allowance for one shared route tick |
| --- | --- |
| Execution spans | 64 touched across normal, alternative and independent tail combined. Entry alone counts. An active execution span can be examined without completing. Every ordinary loop iteration evaluates at most one current polynomial and its start for observation. Allow another outgoing start and incoming end per seam check, including a prospective entry checked before fault-tail selection, or an end at rest. Retiming can evaluate the starting reference once more. A loose allowance is 4 * 64 + 1 polynomial evaluations. Repeated evaluations and prospective seam reads are separate from cursor touches. |
| Chunk transitions | 8 charged last normal execution spans, even if only partly traversed. At most 8 decisions and 8 ordinary retirements, including internal transitions, both moving exits and final completion. Up to 9 chunk acceptances including initial entry. A fault-tail choice uses the same decision allowance and suppresses ordinary retirement. Tail completion has one final stop-state application and fault. |
| Markers | 256 charged across all touched execution spans, even markers before the cursor or after a partial endpoint. The ordered cursor advances once per emitted marker. At most one unsuccessful next-marker probe per entry and per evaluation, at most 128 extra probes. |
| Scheduled outputs | 32 in abstract Work, **zero reachable** in a continuous packet. Both packet verification and publication reject any scheduled event. The 16-entry packet array and standalone spindle ordering remain separate. No new scheduling path was added. |
| Route and storage | A loose route bound is 256 + 9 + 8 + 8 + 1 = 282 pushes including one rest. Rest precludes a further entry. Two moving forks and two active slot returns suffice. Admission, activation, final dispositions, failure replies, lifecycle events and fences use their own channels. The 8,128-entry route reservation through rest and independent 2,104-entry legacy channel retain the 7.2.3 rules. |

[Window service](../src/ProductionExecutorWindows.cpp) precedes advancement exactly once. Only one ready descriptor exists. Activation of A permits the writer to submit N, and activation of N permits a new submission, but no further positive admission occurs during advancement. At the second fork there is no ready descendant. Rejection of a deferred handle never pulls a replacement. Terminal and supply rest clear the active route. A stationary restart needs another service pass, the right identity, stationary boundary and Run generation. No residual crosses rest.

A current protected failure revokes unentered work and follows the trusted selected route to rest, inhibited against restart. A late moving failure is stale. A bad current predecessor or discontinuity can select the active packet's independent stop, with safe fault at its end. A branch reached under incompatible retiming faults immediately. A proof, position or host fault can shorten execution. Controlled Stop switches to a separate velocity stop from current commanded PVA and abandons future effects. Disable, emergency stop and interrupted protection add no speculative motion. Demands never extend the verified reach.

### Work outside the route

These are bounds on calls and data visited by a window-capable core during shared ownership. They assume the single publisher and reader contract, valid immutable storage and the 7.2.3 delivery invariants. Counts for separate calls can be added conservatively. They need not all be attainable together.

1. `servoTick` samples the latest demand once, converges twice around one ingress pass, services ownership once and windows at most once, then may activate, advance and publish. The mailbox uses a load and at most one exchange to consume. Convergence is a switch with bounded calls, no retry until acknowledged. Run can establish an epoch, enable and start or resume in one pass. Stop and Disable may call the stop handler twice. A cached stop or stopped epoch prevents a second trajectory generation. A consumed protective demand closes the registered epoch against a racing Run. `serviceImmediate` repeats the service sequence without any advancement. It is a separate call, outside the running hosted servo tick.
2. `serviceIngress` has **at most 24 iterations**, including records made available during the loop. It does not capture the initial head. Window ownership excludes legacy plan publication, and registration or window ownership excludes ordinary controls except FaultReset. **16 tickets** remain outstanding through reply dequeue, including rejected and cancelled requests. A concurrent reader can replenish tickets during those 24 iterations. At 32 occupied legacy events, window service gates ingress and further held Run cycles. Protective demand and out-of-band emergency stop are independent.
3. Each `discardIngress` independently has at most 24 iterations. A successful FaultReset under Disabled can nest one such pass in service. It resets Faulted to Disabled, and further resets in the same window batch cannot succeed. Non-completed epoch sealing can add another discard. Allow 24 + 24 + 24 visits, even though these paths exclude some combinations. The emergency latch instead discards directly before fault and possible seal, up to 48 visits. The two plan-drain loops in discard and stop completion each pop at most eight indices per call. Only the servo populates this private queue during ingress. It is empty under established window ownership. Repeated cleanup cannot walk an abandoned window's packets. The event drain in stationary state restoration is outside servo execution.
4. Each normal window service polls at most one failure and attempts at most one admission. A failure can reply Latched and then AtRest or Interrupted, or one rejection. A seal separately polls at most one more request and calls admission once with an invalid boundary. Each core fault in window mode discards active and ready ownership and tries one invalid-boundary admission. Budget these cleanup attempts **in addition** to ordinary service, even if a fast writer refills. They can reject submitted generations but cannot activate them. For example, allow one admission check in service, one reject-only check on a traversal fault, one at sealing and another on a subsequent hosted deadline fault. Each checks at most one handle. A live route fault terminates advancement. The normal legacy ring reserve prevents nested overflow faults under the stated contract. A fault emits at most one successful BackendFault until reset. A seal stores the closed epoch before cleanup and publishes one fence with captured dependencies. Registration, ticket polling and drain to logical completion remain NRT work.
5. Each ordinary sample projects six axes to fixed joint mappings (at most 6 * 12 mask checks) and checks six axis and twelve joint positions. Allow an extra command commit at rest, final hold or tail termination. Controlled Stop instead scans six axes, takes a stationary shortcut or constructs one fixed-size Ruckig velocity trajectory and samples the stop. The vendored [target calculator](../path_tempo/third_party/ruckig/include/ruckig/calculator_target.hpp) uses six degrees of freedom and at most 3 * 6 + 1 synchronization candidates. It never solves a new planning window. Remaining duration in `refreshSnapshot` can visit **256 normal plus 16 tail entries** independently of traversal. One publication writes the ordinary mailbox and, under window ownership, the window mailbox. Held, Disabled and Faulted force publication even if the caller suppressed ordinary snapshots.
6. The [host](../src/HostedExecutorRuntime.cpp) samples inputs and updates the emergency latch, then selects normal ticking, emergency handling or I/O fault handling. It applies outputs and observes timing. The emergency status retry loop belongs to the external reader. The servo writes status without a retry. Negative RT slack can add a **second** fault/cleanup, snapshot publication and output application after timing, without another advance. A sealed epoch cannot publish its fence twice. [IPC](../src/IpcExecutorBridge.cpp) forwards demand independently of pending items and controls. Each successful [peer service pass](../src/WindowPeerBridge.cpp) checks two return cells and handles at most one upload, one request dispatch, one reply and one record per forwarding channel. Neither IPC nor [Simulation](../src/InProcessSimulationRuntime.cpp) diagnostic or synthetic-input drains run in the hosted servo. No bound on concurrent mock-only queue drains, scheduler batches, legacy trajectory traversal or end-to-end delivery latency is inferred from this proof.

### Regressions and admission outcomes

The [pool tests](../src/PlanningWindowPoolTests.cpp) use constant polynomials to separate work from geometry. `referenceWork` places execution spans on an absolute integer grid of 2^-17 seconds. Two grid endpoints fit in 1 ms exactly when their distance is at most 131 units. For any nonempty closed intersection slide the start right to the first included execution span's end. All previously intersected execution spans are still touched. Enumerating those endpoints and intersecting the full array therefore covers every possible start. The test also checks fixed prefix and suffix intervals. It constructs the selected route and each independent tail explicitly, without the production rolling scan, floating-point summation or descriptor addition.

* `traversalLimits` compares local commit and peer Finish with the independent counts. It checks a burst between long execution spans after eviction, 48 or 49 short normal execution spans followed by 16 tail entries, 8 or 9 transitions, and 256 or 257 markers across normal and alternative. Accepted summaries dominate the reference prefix and normal suffix. Period neighbors on either side of 1 ms distinguish residual advancement, exact entry and incomplete motion. Existing 10 microsecond endpoint tests check reciprocal rounding. The abstract four-resource limit fits and each component one over fails. Malformed continuous packets with even one scheduled output fail separately.
* `traversalSeam` gives A two coincident endpoint markers. N has normal and alternative ranges. Both descriptors pass individually. The combined reference peak including independent tails is (64, 8, 256). Three variants increase just one component by one. Local execution and the shared core behind the portable ABI 13 proxy and peer bridge both reject each excess at admission and finish A's alternative. The exact case finishes A, activates N, takes N's alternative and reaches its S in that tick. The tests reconcile ordered marker, polynomial and chunk identities, decisions, retirements, both physical returns, disposition sequence, final branch and zero PVA in the single rest and snapshot. With no ordered drain during the tick, the 281 records include A's earlier acceptance. The decisive tick emits 280. It actually traverses 63 normal execution spans, with the extra tail charge conservative.
* `snapshotSeam` reaches **64 actual touches, 63 completions, 8 transitions and 256 markers** together. A is already active. It completes, then seven normal chunks of N complete and the first execution span of N's alternative advances partially. The snapshot retains that ninth chunk with both arrays full. The active alternative is interrupted only after observation. Existing `independentFaults`, `controls`, protected route, stationary restart, blocked reply, epoch and peer tests retain real moving PVA, fault-tail execution, Hold across B, Resume, late failure, pressure and cancellation coverage. The separate production core tests exercise incompatible retiming at a stop branch and standalone spindle ordering.
* `traversalPreflight` uses 320 activations over eight prepared lines and a deliberately enlarged 100 s coordinator period. Whole-chain mode reports per-tick marker excess with required and allowed counts. Rolling mode finds an earlier proved moving partition at the original entry with fresh window, chunk, polynomial and marker IDs. [Coordinator](../src/WindowPlanningCoordinator.cpp) retries halve the attempted target down to two, with at most five retries, servicing observations between solves. The reported count is a witnessed excess of the conservative calculation, possibly the first failing subset. Search exhaustion does not establish impossibility. The existing `boundedSearch`, `movingExcess`, history and indivisible 257-station tests distinguish exhaustion, obsolete results, prepared-history rejection and compiler failure. No capacity-only stop or recycled identity is introduced.
* Combined payload checks still precede traversal. Whole-window bounds remain two slots with 40 chunks and 4,096 markers per slot across both ranges. Every independent stop, association, dynamics, position and seam proof still applies at its existing boundary. A late `WorkCapacity` disposition names the original moving predecessor for protection. Selection makes an obsolete request stale. Temporary `EventPressure` retains the handle for revalidation or stale release at B. It spends no repartition retry. See the [blocked-drain cases](atomic_planning_events.csv) for the separate 8,128 and 8,129 event results.

### Observed core work and deadline context

[Recorded samples](atomic_planning_traversal.csv) summarize 100 calls per case in a Clang Linux Release build on a Ryzen 7 7700X, kernel 6.18.40-rt6-arch2-3-rt-lts, under ordinary process scheduling. Each iteration starts a fresh hardware-free isolated window core at P = 1 ms. It queues 16 FaultReset requests and checks all 16 unsuccessful replies in order. The test brackets one `servoTick` or emergency latch with steady-clock reads. Setup, admission work done on earlier calls, upload, validation, later braking ticks and draining are outside the sample. The upper middle observation is reported as the median. There are no production timing hooks or timing pass thresholds.

| Case | Included work in the measured call | Median ns | Maximum ns |
| --- | --- | ---: | ---: |
| seam | Admit N, 63 completions, 8 decisions, 256 markers, two active returns and supply rest | 9,578 | 32,823 |
| snapshot | Admit N, 64 touches, 8 decisions, 256 markers, one active return and full remaining-duration scan | 9,858 | 14,708 |
| resume | Resume from zero-speed hold into the two-fork rest case with N already ready | 9,678 | 12,423 |
| stop | Controlled Stop with zero commanded derivatives, revoke ready and return active | 771 | 1,804 |
| moving-stop | Real moving fixture, generate velocity stop, revoke ready and sample first braking tick | 852 | 2,414 |
| emergency | Discard both resident owners, cancel ingress, latch fault and publish | 511 | 871 |

The highest observed core call took **3.28% of 1 ms**. It excludes hosted wake lateness, input acquisition, output application, shared epoch sealing and the NRT bridge. The [6.8d.1 configured peer](atomic_planning_phase6.md#stage-68d1-configured-shared-rt-execution) covered 9,800 reported ticks on each of CPUs 15 and 3, with no misses and minimum slack of 982,146 ns and 754,981 ns respectively. [6.8d.2](atomic_planning_phase6.md#stage-68d2-configured-rt-deadline-fault) deliberately overran one moving tick on each, observed immediate safe outputs and three skipped periods each, then separately recorded uninterrupted maxima of 6,913 and 7,855 ns. Those runs exercised different loads. They did not qualify this dense seam. None of these maxima bounds worst-case execution time or validates a physical Machine deadline. Cross-period dynamics, retimed jerk feasibility, arbitrary host interference and physical I/O timing remain outside this work.

### Reproduction and Release verification

Use the [Linux Release build](linux_build.md). Finish the optional timing run before starting tests. Run both full commands even on a nonzero exit. The exclusion avoids invoking the physical Mesa executable.

```bash
cmake --build build -j8
./build/ngc_window_pool_tests --traversal-timing > /tmp/ngc724-traversal.csv
ctest --test-dir build -R '^ngc_(window_pool|window_transport|production_executor|ipc_window)_tests$' --output-on-failure --output-log /tmp/ngc724-focus.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc724-release1.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc724-release2.log
for i in 1 2; do
    diff -u <(sed -E 's/ +[0-9.]+ sec$//' "/tmp/ngc723-release$i.log") \
            <(sed -E 's/ +[0-9.]+ sec$//' "/tmp/ngc724-release$i.log")
done
```

All four focused tests passed. Both consecutive permitted Release runs passed **18/21** in 148.33 s and 148.34 s with benchmarks idle. All three IPC suites passed twice. Both complete logs matched their corresponding Phase 7.2.3 logs after removing elapsed times. The first failures remain moving Simulation snapshot timing in `ngc_tests`, the following-error fixture in `ngc_mesa_tests` and rejection of the Huanyang startup Stop response in `ngc_physical_backend_tests`. Later cases in those executables remain unverified. Both session tool tables, real_parameters.var, prompt.md and the original Rosette retained their starting SHA-256 digests.

**Phase 7.2.4 is complete for conservative shared-window traversal under the stated assumptions.** The next proposed stage is **7.2.5, IPC staging capacity**. Total simultaneous memory and locked-memory sufficiency remain open. This work leaves Machine qualification and Phase 7.3 control latency untouched. No physical backend was run and no RT-host configuration was changed.

## Phase 7.2.5 IPC staging capacity and progress

**Eight usable upload entries suffice for every admissible 1–40 chunk window.** This is a conditional progress result for the single publisher, one outstanding ordinary transaction and fair service at both ends of an intact connection. It gives no bound on scheduling delay or arrival before the moving exit B. A private upload can remain private indefinitely if its owner stops servicing it. No servo operation waits for that owner.

### ABI 13 inventory

The [layout CSV](atomic_planning_ipc_layout.csv) records Linux Release sizes, alignments, mapping offsets and array lengths from the actual types. Parent rows contain their children. The [region](../src/include/machine/IpcProtocol.h) occupies **1,883,456 bytes in either mode**, aligned to 64. The frontend and peer map the same shared object. An observer mapping in a test also aliases it. Count the object once before page rounding.

* The first 1,536 bytes cover the header and identities, state, stop report, padding, 128-byte emergency block and 192-byte demand mailbox. Legacy execution items, controls, events, snapshots and timing take the next 972,352 bytes. At offset 973,888 come 16 capacity bytes and two 120-byte handshakes. The final **909,312** bytes are window Channels, starting at 974,144. Legacy leaves those channels idle. Selecting Shared adds no mapping bytes.
* [Each ring](../src/include/machine/IpcRing.h) has 32-bit head and tail at offsets 0 and 64. For these eight-byte-aligned values the array starts at 72. Round `72 + (usable + 1) * record bytes` up to 64. The extra element distinguishes full from empty. The upload ring reserves 885,960 array bytes, of which at most **787,520** hold queued records. Consumed bytes and the sentinel give no capacity. The three latest-value mailboxes each have three independent copies, a cache-line-aligned middle index and one observable latest value. The two 64-byte return cells each carry one released and one acquired generation.
* The [peer](../src/IpcExecutorPeer.cpp) opens exactly the expected file size, checks FrontendReady, magic, ABI, region and legacy record sizes, capacities, configuration fingerprint and session, epoch and authority generations. It binds the validated parent and compares the offer with the commanded nonzero connection, supported mode and independently resolved finite positive period. The [frontend](../src/ExternalExecutorRuntime.cpp) rechecks region and answer at PeerReady before Running. The [contract](../src/include/machine/WindowTransport.h) compares ABI, channel bytes, window snapshot and packet sizes, pool and route limits and all eight window record-size/capacity pairs. This assumes compatible native representations and field offsets. It cannot detect every same-size semantic change. Only the hardware-free peer supports explicit Shared. Fresh starts consume a fresh connection identity even on failed negotiation.

| Ring | Usable / allocated | Record bytes | Ring bytes |
| --- | ---: | ---: | ---: |
| Legacy items | 8 / 9 | 98,416 | 885,824 |
| Controls | 16 / 17 | 120 | 2,112 |
| Legacy events | 64 / 65 | 608 | 39,616 |
| Timing | 64 / 65 | 640 | 41,728 |
| Window requests | 8 / 9 | 536 | 4,928 |
| Ordered replies | 8 / 9 | 96 | 960 |
| Uploads | 8 / 9 | 98,440 | 886,080 |
| Ordered dispositions | 8 / 9 | 128 | 1,280 |
| Routes | 64 / 65 | 176 | 11,520 |
| Failure requests | 1 / 2 | 32 | 192 |
| Ordered failure replies | 2 / 3 | 216 | 768 |
| Ordered fences | 1 / 2 | 96 | 320 |

### Storage outside the mapping

* Both modes reserve the optional frontend adapter (2,032 bytes) and peer bridge (1,520 bytes) in their hosts. Shared constructs the 2,024-byte FrontendBackend including the 1,688-byte proxy and 192-byte delivery variant, and the 1,512-byte PeerBridge. Each allocates **one** additional 98,440-byte Upload (24-byte handle, index, padding, 98,408-byte PlanChunk). Thus the ring plus the two scratch records costs 1,082,960 bytes, including the ring already counted above. The peer-bound pool adds a returns reference, 64-byte Transfer and 288-byte verification policy (360 bytes together on this target). The reference aliases the mapping. Verification sets, traversal history and association checks use temporary NRT storage.
* [IpcExecutorBridge](../src/IpcExecutorBridge.cpp) occupies 100,992 bytes in either mode. It includes one pending legacy item, control, demand, event and timing record plus the latest execution snapshot. Its pop can also use a transient 98,416-byte local ExecutionItem before assignment. The external endpoint can retain one local interrupted-Resume refusal outside both ledgers. Core legacy storage stays separate, including eight plan slots, 24 shared ingress positions, 16 control tickets through core reply dequeue in window mode and 2,104 execution events.
* Shared adds the [7.2.2 resident pair](#phase-722-executable-window-and-slot-sizing) of 7,873,824 bytes plus the 1,984-byte pool and other core window state. Writes go straight from peer scratch into a private slot. There is no extra whole-window staging array. Two pool tickets retain handles through final report dequeue. Peer tickets have empty plan pointers. The [proxy](../src/WindowFrontendProxy.cpp) has two tickets with immutable plan references, one writer pointer into them and a 40-bit write set. Its reply, disposition, failure reply, fence and route lookaheads each hold at most one record, alongside the posted request. The caller must apply the adapter’s one delivery before another pass. The peer tracks two return handles and can retain one request or its computed reply, one route, one disposition, one failure reply and one fence. The peer retries pending records without popping replacements. These positions are included in the object sizes above.
* [Execution accounting](../src/WindowExecutionAccounting.cpp) stages the matching plan reference after Reserve, keeps it through selected effects and final disposition or acknowledged private cancellation, then erases it on drain. The upload, disposition delivery and [coordinator](../src/WindowPlanningCoordinator.cpp) active and next plans can alias those same arrays. The coordinator can retain the selected plan for recovery after ticket release, or drop a superseded candidate while its transaction still owns it. Charge backing vectors by distinct owner and capacity. Neither a slot return nor a latest snapshot releases logical obligations.

### Transfer and progress argument

1. Registration precedes Run. Enter waits for the counted legacy ingress including controls, stationary servo handoff and its ordered dependencies. A sealed legacy item can settle its wire index without a core event. [FrontendBackend](../src/WindowFrontendBackend.cpp) excludes service controls during window ownership. Registered Legacy permits only the fault-reset exception. Demand uses a separate mailbox. The publisher checks combined counts and associations before posting Reserve. The peer checks session, increasing request, epoch, ownership and identity, a free ticket, no writer or unactivated pending predecessor, exact local return and mirror acquisition before issuing the next generation.
2. For this writer let S be successful pushes and C be dequeues since reservation, starting with an empty upload ring. Then `0 <= S - C <= 8`. Each successful push sets exactly one index and increments the absolute upload count. Only then does the driver advance its index. Busy leaves the same index eligible. Each nonempty peer pass consumes one packet even with a blocked ordinary reply. A full ring therefore needs just one peer pop to permit a retry. No descriptor space or ordered drain is required for this pop. With continued eligible publication and service the finite remaining pushes and pops decrease to zero. Forty packets need 40 successful pushes and 40 consuming passes. Empty polls, retries, handoff and acknowledgement waits have no fixed pass bound.
3. The sole producer release-publishes Finish after its last packet and cannot write again before acknowledgement. The peer can poll uploads **before** acquiring that request and miss the last push. After acquiring the request, reloading head with acquire and reading its own tail gives the exact remaining distance modulo nine, including wrap. The [bridge](../src/WindowPeerBridge.cpp) now requires `uploadedThrough >= consumed` and `uploadedThrough - consumed == pending` for both commit and cancel. Subtraction avoids overflow. Wait only for that actual backlog, at most eight further consuming passes. Previously an impossible future count could pin dispatch indefinitely, and an undercount equal to consumed could pass with another packet queued. The malformed-count regression failed on the old bridge. Both cases require direct injection. The ordinary writer cannot produce either.
4. Absolute consumed includes rejected uploads. A stale handle cannot write current storage. Invalid or duplicate current indices retain the first error through cancellation. Missing indices alone give Incomplete and can be supplied before another Finish. Correct cancellation drains prior writes, releases privately and earns no disposition. Successful commit requires the full bit set and [common executable validation](../src/PlanningWindowPool.cpp) of both ranges, identities, marker count, PVA, independent stops, dynamics, position, stationary endpoint and traversal. Scheduled outputs remain excluded. A single Finish can verify all 40 packets, up to 10,240 normal and 640 independent tail execution spans and 4,096 markers. The 7.2.4 outward rounding and 64/8/256 traversal limits remain unchanged. NRT verification can allocate and take appreciable time.
5. A successful Finish publishes a handle. Only [core admission and activation](../src/ProductionExecutorWindows.cpp) can authorize motion. The servo rechecks the selected entry, demand, restart generation, predecessor, seam and event reserve. EventPressure defers the descriptor until enough core dequeue or changed eligibility. Missing B selects the proved alternative and makes late moving work stale. A stale Finish after closure still permits exact cancellation. If submission won the race, settle by disposition. Never retry a committed upload as private work.
6. Connection counts persist across epochs. The 64-bit upload counter refuses another stage at maximum, leaving cancellation available at the exact count. A peer unable to advance consumption fails the connection. Slots skip exhausted generations and report Exhausted when both are spent. The proxy now disconnects on ordinary request exhaustion because no subsequent cancel or Leave can succeed. Failure request issuance also rejects exhaustion. Core delivery ledgers saturate and exhausted progress is rejected. Boundary arithmetic and injected maximum counts are covered directly. Exhausting a live connection by issuing 2^64 records is outside the experiment.

### What continues under pressure

The [session host](../src/include/machine/MachineSessionManager.h) ordinarily gives [MachineSession](../src/include/machine/MachineSession.h) up to 64 pump attempts after service. Each [driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h) pump advances at most one window publication step. A pending operation or Busy ends filling for that pass. The proxy acquires the fence first, checks both returns and fills empty lookaheads, then delivers at most one value. The driver also drains available legacy events. That loop has no fixed iteration budget against concurrent refill. The 64 limit bounds fill attempts only. Service and solving have no timing guarantee.

The Linux peer checks StopRequested and parent loss on each loop. [Ordinary service](../src/IpcExecutorBridge.cpp) tries one event, latest snapshot and one timing summary, then demand, one legacy item and one control, retaining blocked records. Window service follows even when ordinary traffic stalls. Its success flag indicates transport health. Only ordinary work sets the outer progress flag, so a window-only pass can incur the peer's 100 microsecond sleep. The host does not spin waiting for Finish. Full verification can postpone the next NRT pass. The independently ticking servo samples the mapped emergency block directly.

| Stall | Progress still possible | What must resume |
| --- | --- | --- |
| Frontend stops publishing or reading | The peer consumes queued uploads, services already published demand and forwards available effects. The core follows authorized motion through its selected rest, subject to hold and protection. | The writer must supply missing indices, Finish or cancel and acquire replies and returns. Ordered effects, supply recovery, handoff and epoch completion need frontend service. |
| Peer bridge stops servicing | The frontend can fill available wire space. The servo keeps its resident authority and independent emergency path. | Forwarding new demand, transactions, snapshots, mirrored returns and ordered outputs needs the bridge. A full upload ring takes no further indices. |
| Route or legacy reader stops | A full 64-entry wire ring can leave one more record pending at the bridge. The frontend can hold one route lookahead and consumes legacy events directly. Both returns, latest observations, failure service and other channels remain independent. | Resume the corresponding drain for pending effects and delivery dependencies. The 8,128 core route credits exclude wire space. Legacy core dequeue returns a control ticket even if the reply then waits at the bridge. |
| Ordinary reply blocked | The peer retains the result once, suppresses further dispatch and still services uploads, failure traffic, outputs and mirrors. | Reply consumption permits the next request. A disposition that overtook commit waits for Finish acknowledgement. |
| Disposition, failure reply or fence blocked | The peer retains one of each, with source progress captured before delivery. The core reserves up to three reports per ticket, two failure replies and one seal independently. | Drain earlier legacy, route, disposition and failure counts. A failure transaction inhibits new publication. Leave requires ticket and effect drain. A pending seal at the bridge blocks registration there. The proxy also requires the prior sealed epoch to drain. |

With the real proxy only one ordinary request and reply can be outstanding together. Two tickets can account for at most six undelivered dispositions. One failure transaction can fill both reply entries and one seal can fill its ring. Extra ordinary requests, a ninth disposition, extra failure transactions or a second concurrent seal require direct injection. The reachable failure case during a private write may already have cancellation in flight. The raw bridge tests also race failure against a queued commit. Delivery dependencies refer to earlier source publications. Ordered processing can therefore resume from the earliest outstanding effect, including a delayed Finish before admission, activation before route, and selected effects before retirement. The driver joins the matching seal, transport drain, legacy handoff, presentation obligations and terminal acknowledgement. Return acquisition and snapshot observation alone grant no command credit.

On shutdown the peer closes private writing, disables and stops the runtime and quiesces remaining pool ownership. The process publishes the checked stop result separately. A disconnected endpoint discards unresolved delivery state. Parent loss transfers name cleanup to the peer and cannot supply a verified report to the lost frontend. Peer loss leaves the session terminal Unavailable. Neither case can turn an unfinished epoch into success.

### Regression evidence

* [Transport tests](../src/WindowTransportTests.cpp) check every contract field, descending indexed batches, sequence exhaustion, return cells and delayed delivery. [Pool tests](../src/PlanningWindowPoolTests.cpp) compare local and peer descriptors, reject 20 + 21 chunks or 4,097 markers, exercise out-of-range, duplicate, missing, stale, malformed and wrong-session or epoch records, test independent proof failures and retain blocked-drain and seam coverage.
* `streamedWindows` drives the proxy and peer together. It fills before draining, retries the exact refused index and posts Finish with the last batch queued. It checks wrap, each consuming pass during Finish, the reply, both admission phases, every selected chunk, marker, branch and retirement, rest, handoff and final epoch drain. The 20 + 20 case executes all 4,096 markers through the alternative, yielding 4,217 route effects. Both readers pause through rest.
* `speculativeStaging` keeps a predecessor active, refuses a second writer, cancels after eight packets and twice after all 40, then transfers 40 more into the fourth generation with the route ring full. B passes before Finish drains. The predecessor runs its alternative. Both generations return behind pressure, all 166 effects belong to the predecessor and the late successor receives Stale. `bridgeFailureInterruption` now queues eight real remaining packets before Finish instead of inventing a future packet. `bridgeInterruptions` injects both impossible count directions and checks recovery.
* [Linux IPC tests](../src/IpcTests.cpp) step the hardware-free HostedExecutorRuntime with both bridge layers and a real shared-region object. `testInterruptedStaging` injects full legacy output after entry while an eight-packet Finish waits. Disabled demand and GUI emergency stop separately establish safe outputs and update both snapshots before drain. The fault fence includes the pending legacy fault. The sealed commit fails, exact cancel returns once and no disposition or selected effect appears.
* The ordinary [6.8c process tests](atomic_planning_phase6.md#stage-68c2-private-upload-and-finish-interruption) rerun the actual prepared driver, external runtime and separate test peer. They cover Stop with one packet consumed, submitted Finish beyond ring capacity, ordered pressure with 1,100 commands, protected interruption and shutdown, frontend SIGKILL, peer loss before and after seal and loss with the fence captured. The manager suite checks terminal Unavailable. The deterministic 40-packet schedule runs in process. Cross-process timing and configured RT qualification are outside this diagnostic.

### Transfer measurements

[Retained samples summary](atomic_planning_staging.csv) from Linux x86-64, Ryzen 7 7700X, kernel 6.18.40-rt6-arch2-3-rt-lts, ordinary scheduling on CPUs 0–5 and 8–13, Clang 22.1.8 Release (`-O3 -DNDEBUG`), base `b4f99f5` with these changes. Each row uses 31 fresh, already entered proxy/peer fixtures on one thread. The steady clock covers Reserve through receipt of successful Finish, including frontend validation, bounded queue checks, copying, retries and peer verification. It excludes fixture and plan construction, ticking, selected execution, teardown, process scheduling between endpoints and the Linux loop sleep. Each packet has one constant normal polynomial and one independent tail. Larger proof workloads can take longer.

| Normal + alternative | Markers | Peak queued | Busy retries | Consuming passes / during Finish | Copy bytes | Median / max microseconds |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 + 0 | 2 | 1 | 0 | 1 / 1 | 393,696 | 7.945 / 22.493 |
| 8 + 0 | 16 | 8 | 0 | 8 / 8 | 3,149,568 | 57.759 / 68.310 |
| 9 + 0 | 18 | 8 | 1 | 9 / 1 | 3,641,672 | 66.486 / 77.267 |
| 33 + 0 | 2,100 | 8 | 4 | 33 / 1 | 13,385,600 | 299.770 / 337.080 |
| 20 + 20 | 4,096 | 8 | 4 | 40 / 8 | 16,141,472 | 401.684 / 507.194 |

The consuming passes include the Finish subset. Each schedule also takes one Reserve pass. Copy bytes are analytical object-size charges for observed operations. A successful transfer assigns plan to scratch and scratch to slot, plus two ring copies, or `2 * 98,408 + 2 * 98,440 = 393,696` bytes per packet. Each full-ring retry assigns frontend scratch again before discovering Busy, adding 98,408 bytes. Thus 40 successes alone cost 15,747,840 bytes. Arbitrary additional retries increase cumulative work without increasing live storage. These charges omit small records and initialization, and do not measure cache traffic, padding actually copied by the compiler or elapsed copy time in isolation. The measurements establish neither a worst-case deadline nor Machine qualification.

### Reproduction and Release verification

Use the [Linux Release build](linux_build.md) with the generated test fixtures. Run the optional diagnostic separately and leave benchmarks idle throughout CTest. Run both full commands even after a nonzero result. The exclusion avoids launching the physical Mesa executable.

```bash
cmake --build build -j8
./build/ngc_window_transport_tests --layout > /tmp/ngc725-layout.csv
diff -u docs/atomic_planning_ipc_layout.csv /tmp/ngc725-layout.csv
./build/ngc_window_pool_tests --staging-timing > /tmp/ngc725-staging.csv
ctest --test-dir build -R '^ngc_(window_pool|window_transport|production_executor|ipc_window)_tests$' --output-on-failure --output-log /tmp/ngc725-focus.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc725-release1.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc725-release2.log
for i in 1 2; do
    diff -u <(sed -E 's/ +[0-9.]+ sec$//' "/tmp/ngc724-release$i.log") \
            <(sed -E 's/ +[0-9.]+ sec$//' "/tmp/ngc725-release$i.log")
done
```

All four focused tests passed in 49.15 s. Both consecutive permitted Release runs passed **18/21** in 148.36 s and 148.34 s with benchmarks idle. All three IPC suites passed twice. Both logs matched their corresponding Phase 7.2.4 logs after removing elapsed times. The same first failures remain in `ngc_tests` (moving Simulation snapshots), `ngc_mesa_tests` (following-error latch) and `ngc_physical_backend_tests` (rejected Huanyang startup Stop). Later cases in those executables remain unverified. Regenerating the layout reproduced the CSV exactly. Both session tool tables, real_parameters.var, prompt.md and the original Rosette retained their initial SHA-256 digests.

**Phase 7.2.5 is complete for ABI 13 staging and conditional progress in the portable and hardware-free Linux scope.** The next proposed stage is **7.2.6, total simultaneous memory and locked-memory sufficiency**. Include distinct retained plans, history, presentation, transient proofs, mapping and process-local storage under concurrent load. Shared remains opt-in and Legacy remains the default. This stage made no RT-host changes, ran no physical backend and leaves Phase 7.3 control latency open.

## Phase 7.2.6 Simultaneous memory and Linux peer locking

### What must coexist

The unit of accounting is a live allocation at one instant. For a frontend with a connected Machine, count frontend private storage (including Simulation), peer private storage and **one** shared region. For virtual address space and lock limits, charge the region to each process that maps or locks it. Add code, libraries, stacks, allocator slack, page rounding and other mappings separately. Summing RSS double counts shared pages. A sum of proportional set sizes (PSS) approximates the pair's physical share, including fractional charges for libraries shared outside the pair.

[Measured layouts](atomic_planning_memory_layout.csv) on Linux x86-64 Release give the following **partial fixed totals** in bytes. Each row includes its nested objects. Only the increments belong on top of their base.

| Owner | Bytes | Included storage |
| --- | ---: | --- |
| ProductionExecutorCore, either mode | 2,115,712 | Eight 98,432-byte legacy slots, 24-position ingress, controls, snapshots, demand, motion state and the 1,280,000-byte ring for 2,104 legacy events |
| Shared WindowRuntime increment | 1,437,888 | Includes the 1,984-byte pool, failure and fence channels and 1,430,848-byte ring for 8,128 route events |
| Shared slot allocation increment | 7,873,824 | Two times (40 times 98,408 + 576 descriptor + 16 atomic metadata), regardless of occupancy |
| Shared core including both increments | 11,427,424 | Applies independently to each Shared executor |
| Linux hosted runtime | 51,392 | Includes the local 64-entry timing channel, excludes separately allocated core, accumulator, emergency state and I/O |
| Shared peer additional allocations | 98,800 | Upload and bound peer state from 7.2.5 |
| Shared frontend additional upload | 98,440 | One per connected proxy |
| ABI 13, both modes | 1,883,456 | 460 pages or 1,840 KiB per endpoint with 4 KiB pages. Includes 64 IPC route positions, both legacy and window staging and the emergency block |

Thus the listed private host, core and staging objects cost 2,167,104 Legacy or 11,577,616 Shared in the peer. The difference is 9,410,512. Add the mapping once to either peer budget. The 100,992-byte bridge, its transient legacy item, the optional PeerBridge and verification call frames use the NRT stack. Do not add them again to a fully charged stack mapping. The [transport inventory](atomic_planning_ipc_layout.csv) includes alignment, spare ring cells and nested record layouts. Neither full rings nor blocked readers cause another slot allocation. Legacy retains the same shared region even with the window channels unused.

[MachineSessionManager](../src/include/machine/MachineSessionManager.h) constructs a persistent Simulation host and optionally a Machine host. Each host (18,240) embeds its MachineSession (11,136), including the driver (5,560), its planner (4,248), presentation tracker (1,016) and channel storage. Add runtime allocations, threads, queued payloads and container backing separately. The external branch owns a proxy. Its production core lives only in the peer. The [Simulation adapter](../src/InProcessSimulationRuntime.cpp) embeds a separate core in its heap implementation even when Machine has authority. Shared Simulation adds 9,311,712 bytes without IPC. The Shared Machine manager test constructor keeps Legacy Simulation. Neither switching authority nor ending an epoch frees the persistent Simulation executor. A direct driver fixture lacks the manager's second host and idle Simulation.

### Simultaneous variable storage

For an instantaneous heap model start with those fixed heap objects and add the following sets, taking the union by allocation address. Count each vector's capacity times element size, then separately allocated children. Include transient old and new buffers during growth. Count inline elements, short strings and shared curves only once. Logical lengths and the conservative history charge are different quantities.

1. The frontend retains source and interpreter state, command payloads (32 queue positions by default), tools, parameters, producer (1,008-byte header), reconstruction work, pending publication, up to 64 owning forward messages, 16 feedback messages and a driver-deferred message. The 192-source reconstruction window, 32 overlap candidates and 128 timing-piece publication target do not bound nested allocations or text. A producer can fill the forward queue while planning blocks its reader. A pending send and an inspected message can both sit outside it.
2. In Shared, add the chain's WindowExecution (3,696), active plan, moving remainder B, stop geometry and restart remainder S, later slices and one speculative result. The stopped cursor can alias the alternative's remainder. Promotion discards superseded slices. Alternative selection drops moving work and invalidates the candidate, while the stopped entry survives for acknowledged recovery. The 7.2.1 checks cover 128 messages, 16,384 timing pieces, 16,384 command records per entry, 32,768 combined and 64 MiB charged prepared data across accepted owners, including nested presentation and activation/completion capacity. A crossing command may have multiple records. Separate allocations count even when IDs agree.
3. Add executable arrays for each distinct live plan, including any detached association. For each use 98,416 times normal capacity plus 98,408 times alternative capacity, plus its 1,208-byte header, ownership metadata and any geometry outside the previous charge. Two fitting plans have at most 7,873,280 **populated** array bytes. The coordinator, upload, two proxy or local tickets and accounting map can reference the same plans. Peer slots contain independent copies with no frontend plan ownership. A returned slot can still have undelivered effects. [Accounting](../src/WindowExecutionAccounting.cpp) erases cancelled or drained final tickets. Count detached backing until the last reference dies, including during abandonment. Two slots alone do not prove a two-plan heap limit.
4. While the active route runs, a solve can reconstruct a working view, deduplicate inputs, split geometry, keep one successful prefix or suffix while proving the other and allocate PathTempo stations, time law, correction passes, shadow records, emitted polynomials, marker indices and packet arrays. Up to eight rolling candidate descriptors do not imply eight simultaneous full solves. Finalization transfers the alternative and temporarily duplicates the normal array into ExecutionItems. The compiler's materialization scratch has a different lifetime. The [7.2.2 sample](atomic_planning_payload.csv) of 19,102,344 bytes at gentle materialization and 6,495,192 at finalization overlap the [7.2.1](atomic_planning_history.csv) 94,190,265-byte planning high water. Never sum these. Private rejected results can exceed the publication caps. Upload and solve share a single driver. The peer can verify a successor with its predecessor resident.
5. Legacy publishes one pending plan incrementally and retains planner read-ahead and association state. It can still compile alternative proofs. It has no Shared history budget. Infinite lookahead can retain a whole chain. Neither mode bounds all command text, interpreter, solver, block or diagnostic data by window capacity.
6. [PresentationTracker](../src/PresentationTracker.cpp) limits selected chunk detail to 80 after eviction. It can insert the next before evicting. Pending ordered closures, interpreted blocks, retired IDs, completed blocks, line flags, Legacy associations and snapshot copies require separate accounting. Closure traffic includes non-motion blocks. Ordered finish clears pending bookkeeping and preserves earned presentation. Simulation additionally records positions and jerk samples with execution time. Taking samples transfers ownership, clearing a vector can retain capacity, and copying trajectory or UI snapshots can temporarily duplicate history. Preview, when present, adds its own retained geometry. No whole-application hard ceiling follows.
7. Include the frontend main thread, persistent host workers, Simulation scheduler, timed snapshot worker and geometry producer when live, plus UI or diagnostic threads as applicable. The peer here has one NRT thread and one servo. Default pthread reservations, guards, TLS and cached arenas affect virtual size even after a join. Machine shutdown joins the servo and checks safe outputs. The writer closes and the core drains residual tickets on destruction. The frontend disconnects, reaps and unmaps separately. Process exit releases peer locks. These lifetimes differ from epoch retirement.

### Peer startup, verification and failure

[ExternalExecutorRuntime](../src/ExternalExecutorRuntime.cpp) issues a fresh identity, creates and initializes the region, then starts the child. [IpcPlatform](../src/IpcPlatform.cpp) uses exclusive POSIX shared memory, ftruncate and MAP_SHARED. [IpcExecutorPeer](../src/IpcExecutorPeer.cpp) opens the mapping and validates identity, mode and parent before the [test peer factory](../tools/ngc_ipc_test_peer.cpp) builds the I/O policy, hosted runtime, core and optional slots. Emergency attachment and Shared PeerBridge construction (including the extra Upload and bound verification policy) precede start.

[HostedExecutorRuntime](../src/HostedExecutorRuntime.cpp) excludes the selected CPU from the NRT caller and [locks](../src/RealtimeHost.cpp) current **and future** mappings before creating the servo. Current locking alone would miss the new stack. The child thread pins itself, writes 128 KiB at the host page stride and the final byte, then enters FIFO. The rebuilt Release disassembly reserves 0x20088 bytes, calls getpagesize, loops to 0x20000 and writes offset 0x2007f before pthread_setschedparam. That explicit touch covers at least 32 pages. It is not the size of the stack reservation. Startup waits for thread setup before PeerReady. Running precedes bridge service. Future heap growth, additional mappings, stack expansion and library work still need headroom. There is no process-wide unlock between verification passes.

[Peer Finish](../src/PlanningWindowPool.cpp) validates the consumed count and staged bytes on the NRT publisher. At most 40 times (256 + 16) = 10,880 distinct polynomial IDs and 4,096 marker IDs coexist in two unordered sets. Their raw 64-bit keys cost at most 119,808 bytes. Include nodes, buckets, overlapping rehash tables, per-packet numerical checks and traversal history. The traversal deque retains up to 64 intervals plus temporary insertion, with copied tail traversal state. The frontend also checks associations with a bit vector sized by records. A private result need not fit the wire. None of this creates additional resident packets. The fixed per-tick limits remain 64 execution spans touched, eight chunk transitions and 256 markers. No scheduled outputs enter continuous packets. The residual rounding, event reservations, 16 control tickets through reply dequeue, protective paths and exact Finish count check are unchanged.

**Corrected shutdown evidence.** Both runtime implementations previously cleared the last stop result before startup. After failed host setup or a rejected handshake that closed the mapping, a subsequent stop could then return a default successful snapshot. The session's separate terminal Unavailable path was already correct. Both runtimes now start an attempt with an unverified RuntimeFailure result. A successful stop still needs the normal checked safe-output operation or verified peer report. The [regression](../src/IpcTests.cpp) checks repeated stop after rejected CPU setup and after two incompatible Shared handshakes. The hosted assertion failed against the pre-fix library. The ordinary IPC suite also checks non-existent peer startup, failed safe shutdown and terminal session loss. No success is inferred from a disappeared mapping, a zero exit code or a stationary snapshot.

### Configured Linux observations

Linux 6.18.40-rt6-arch2-3-rt-lts, x86-64, 4 KiB pages, 31,195 MiB RAM with about 27 GiB initially available. The launcher had CPUs 0–5 and 8–13, effective cpuset 0–15, isolated 6–7 and 14–15, no effective capabilities, FIFO limit 98, unlimited soft and hard memlock, 8 MiB soft stack and unlimited hard stack. The temporary policy selected CPU 15, FIFO 98, locking and a 1 ms period. No simulated UDP, physical peer or persistent policy change. These are measurements of this binary, libc, scheduling policy and load.

The [external observer](../tools/atomic_planning_memory.py) reads procfs from a separate NRT process. It matches both mappings by inode, reads status and smaps, locates the sleeping FIFO thread's stack pointer via syscall and differences per-thread minor and major faults from stat. The [samples](atomic_planning_memory_ipc.csv) retain the row at maximum observed combined PSS per connection with separately named maxima, final observations and deltas. Values are KiB except counts, flags and IDs. A 20 ms sleep plus read time can miss short allocations. Sequential reads are not atomic. VmHWM and VmPeak are process high waters through that observation, not simultaneous totals. The observer cannot see faults before the first or after the last sample. An inaccessible syscall record or a running thread can prevent stack attribution.

* The generated Machine fixture and actual Shared peer passed both Program/MDI cycles, pressure, supply recovery, protected failure and moving Stop. Across 9,800 reported ticks there were zero misses and skips. Minimum slack was 981,311 ns. The separate injected delay produced one miss and three skips, safe output on tick 170, a drained fault fence and acknowledged shutdown. The Legacy manager fixture ran through the same host policy. These workloads differ. The manager includes idle Simulation and the direct driver does not.
* At peak pair PSS the six normal Shared peers showed 30,164–30,168 locked and 30,196–30,200 virtual, versus Legacy 20,880 locked and 20,912 virtual. Shared peak pair PSS ranged from 28,537 to 36,914 versus 21,260 Legacy. Frontend lock was zero. The complete 1,840 KiB mapping was resident on each side, 920 KiB PSS each. Only the peer VMA had the lock flag. Its smaps Locked contribution was proportional (920), while the peer lock budget includes the whole mapping.
* The Shared FIFO stack pointer fell in a 19,360 KiB locked, fully resident VMA (10,260 Legacy). Adjacent anonymous allocations can merge with the stack. Do not call this a 19 MiB pthread stack or add the slots a second time. All 20,052–20,056 KiB of locked writable anonymous mappings were resident at those Shared samples. Each normal Shared connection had one minor and zero major faults on the observed servo at peak pair PSS and zero first-to-last deltas. This supports prefaulting for the paths observed, without demonstrating fault-free startup or proving worst-case stack depth.
* Separate process-local limits of zero and 24 MiB rejected the first power-on. Zero failed mlockall. At 24 MiB the peer reported Resource temporarily unavailable, consistent with the future thread reservation after locking. A 32 MiB launch passed the six normal cases with as little as 2,600 KiB nominal margin over sampled locks. This is neither a recommended setting nor a demonstrated minimum.

Clang Release recompilation with `-fstack-usage` (repeat the appropriate build/compile_commands.json entry from build with that flag and a scratch output path) reported individual static frames in bytes. The peer entry used 103,672 and submitInputs 98,488. On the servo side configureCurrentRealtimeThread used 131,224 during initialization, runServoLoop 9,064, hosted tick 9,048, servoTick 456 and beginPlanStop 17,224. These include inlining and omit callees. Prefault and execution are separate phases. This is a cross-check on stack scale, not a whole-call-chain proof.

### Full payload, teardown and headroom

The [full driver](../tools/atomic_planning_memory_peer.cpp) uses the real external backend and unmodified test peer. It activates a 39 + 1 packet predecessor, then uploads and admits a 40-packet successor with 4,096 markers. Each of the 80 packets has 256 constant normal polynomials and 16 independent tail polynomials with distinct IDs. This reaches maximum ID occupancy while the predecessor runs. Constant position is intentional. It isolates verification storage and does not exercise the cost of executing all those polynomials. The driver requires the Disabled fence, explicit Legacy handoff, drained delivery, clean timing and checked shutdown. The first diagnostic waited for drain without requesting Legacy and timed out. Correcting the caller preserved the protocol. The final 200 reported ticks had zero misses or skips and 982,916 ns minimum slack. Peak sampled pair PSS was 37,965 KiB, with zero sampled servo fault deltas.

The coarse observer initially caught an 87,916 KiB lock reading near peer exit. Two additional passes recorded changes in status with 0.3 ms sleeps and separate maps reads, including startup and teardown without a FIFO filter. [Full workload](atomic_planning_memory_full.csv) grew from 21,888 KiB locked before thread creation to 30,084 with the new reservation, 30,168 running, 30,596 during the first upload/verification and **30,864** during the second, then fell to 30,436. The 8,196 KiB thread increment is consistent with the default stack plus one guard. The 696 KiB increase above the running baseline is consistent with the separate allocator probe below. These transitions are samples and do not identify the exact allocation site.

[Normal connections](atomic_planning_memory_transitions.csv) reached **95,700 KiB VmLck** around thread exit, with 95,732 KiB VmSize, 30,280 KiB RSS and 65,408 KiB of inaccessible private mappings in that sample. VmPeak reached 161,272 KiB across the run and 161,540 KiB on the full case. The 65,536 KiB lock jump, large inaccessible reservation and higher transient virtual peak are consistent with glibc arena allocation. The exact origin is unresolved. This is a lock-accounting cost even though most of the reservation is inaccessible. It cannot be explained by another slot pair. The values in each transitions file are milliseconds since observer launch, counts and KiB. The maps read can race the status read. Size changes while mlockall runs and partial teardown samples are included.

**Headroom assessment.** The configured unlimited host had ample lock and physical headroom for these tests, including thread setup, resident verification and shutdown. Even 162 MiB of virtual reservations is small relative to the available RAM observed here. MemAvailable is a point sample and cannot guarantee future free memory. The full case also passed under a 32 MiB child limit. That leaves 1,904 KiB above the observed unrestricted full verification sample, but cannot accommodate the unrestricted teardown reservation unchanged. Allocation behavior can differ under a limit. A separate **30,300 KiB** run reached FIFO with 30,164 KiB locked, then the peer reported std::bad_alloc and the driver detected peer loss (exit 1). Startup success alone is insufficient. A finite deployment needs allowance for future allocation and allocator behavior through exit, or a separate design to preallocate those resources. Do not treat these observations as a portable minimum. The failure test lowered only the child limit and exercised existing peer-loss handling. No fallback to ordinary scheduling or Simulation was added.

### Live allocations and reclamation

The [standalone allocation probe](../tools/atomic_planning_memory.cpp) counts glibc usable sizes at replacement C++ allocation and deallocation functions across the process, including aligned allocations. It charges each live allocation once, including internal slack. It omits direct C allocations, allocator metadata outside usable sizes, free arenas, mappings and stacks. Instrumentation can alter scheduling. The [results](atomic_planning_memory.csv) give start, maximum live and end bytes per interval, smaps_rollup RSS at the end and getrusage process high water through that point. Kernel accounting and sampling differ, so RSS can slightly exceed the reported high water. A destroyed row follows each fixture group and carries the last interval's peak. Only its end and RSS are post-destruction measurements.

* Isolated peer Finish increased live bytes by 1,432 for one packet with two markers and by 630,120 for 40 fully populated packets with 4,096 markers. Both returned to their exact starting live byte totals. These deltas exclude the pre-existing pool, scratch Upload and source plan.
* Three repetitions of the exact dense admission, missed exit and speculative staging tests returned from 32,742,584 peak to 510,912 bytes each time. The [event](atomic_planning_events.csv), [traversal](atomic_planning_traversal.csv) and [staging](atomic_planning_staging.csv) fixtures separately exercise delayed drains, seam rejection, return pressure and partial cancellation. The process suites cover interrupted Finish, loss and recovery. Their high waters are not added here.
* For Simulation, run three epochs per manager at 50x with 1 ms snapshot polling. Add G0 X0 Y0 in each isolated input so the next program starts its cut at the intended origin. Repeating the absolute linear input from its previous endpoint without repositioning produced a non-unit station tangent error on the return path. That distinct geometry case remains outside this measurement. Each Shared linear epoch took 11 alternatives and discarded one obsolete candidate. Each Shared gentle epoch committed a single terminal window. All completed with zero live tickets. The 7.2.2 full accelerated Rosette observation adds 214 alternatives and 89 obsolete candidates over 1,200,001 continuous markers without a long rerun.
* With ordinary presentation reset, the second and third end counts differed by at most 1,056 bytes across all four cases. With preserveState, completed blocks grew from 2,104 to 4,208 to 6,312. This is live program history. For Shared gentle the third preserved epoch ended at 19,376,464 bytes versus 16,990,952 with reset. Each manager destruction returned tracked ownership to zero. Shared gentle with reset still had 123,252 KiB RSS after destruction, consistent with allocator retention and untracked process storage. Persistent RSS alone does not establish a plan leak.

| Three reset epochs | Maximum simultaneous tracked bytes | End of third epoch | End RSS KiB |
| --- | ---: | ---: | ---: |
| Legacy linear | 18,437,824 | 8,255,592 | 28,300 |
| Shared linear | 28,907,760 | 15,567,704 | 40,564 |
| Legacy gentle | 109,064,000 | 9,985,200 | 132,636 |
| Shared gentle | 139,624,640 | 16,990,952 | 201,384 |

### Reproduction

Base 2f59b22 with these changes, Clang 22 Release. No historical patch is needed. Standalone probes include the current test fixtures. The layout build uses private type access only in the test executable. The allocation counter is absent from both IPC endpoints. Run serially from the repository root on the [configured host](linux_build.md#shared-planning-windows-on-a-configured-rt-host). The Simulation inputs below use only the two synthetic files from the Phase 7.1 isolated directory. If absent, prepare that directory first with tools/atomic_planning_inputs.py.

```bash
cmake --build build -j8
./build/ngc_window_transport_tests --layout | diff - docs/atomic_planning_ipc_layout.csv
d=$(mktemp -d)
cp build/test-fixtures/machine.toml "$d"
printf '%s\n' '[runtime]' 'realtime_cpu = 15' 'realtime_priority = 98' 'lock_memory = true' > "$d/ipc_test_peer.toml"
flags=(-std=c++23 -O3 -DNDEBUG -Isrc -Isrc/include -Ipath_tempo/third_party/ruckig/include -isystem tomlplusplus/include)
libs=(build/libngc_core.a build/libngc_configuration.a build/path_tempo/libPathTempo.a build/path_tempo/third_party/ruckig/libruckig.a)
clang++ "${flags[@]}" -fno-access-control tools/atomic_planning_memory.cpp "${libs[@]}" -o "$d/memory"
clang++ "${flags[@]}" -DNGC_TEST_DIR="\"$d\"" tools/atomic_planning_memory_peer.cpp "${libs[@]}" -o "$d/driver"
"$d/memory" | diff - docs/atomic_planning_memory_layout.csv
"$d/memory" pool
mkdir "$d/sim"
cp -r build/phase7/inputs/{autoload,machine.toml,tool_table.txt,linear.nc,gentle.nc} "$d/sim/"
sed -i '1a G0 X0 Y0' "$d/sim/"*.nc
for fixture in linear gentle; do
    for mode in shared legacy; do
        for state in reset preserve; do
            (cd "$d/sim" && "$d/memory" "$fixture.nc" "$mode" "$state")
        done
    done
done
peer=./build/ngc_ipc_test_peer.exe
host="$d/ipc_test_peer.toml"
observe=(python3 tools/atomic_planning_memory.py)
TMPDIR="$d" "${observe[@]}" shared ./build/ngc_ipc_tests "$peer" --windows-realtime "$host"
TMPDIR="$d" "${observe[@]}" deadline ./build/ngc_ipc_tests "$peer" --windows-deadline-fault "$host"
TMPDIR="$d" "${observe[@]}" legacy "$d/driver" "$peer" "$host" legacy
TMPDIR="$d" "${observe[@]}" full "$d/driver" "$peer" "$host" full
TMPDIR="$d" "${observe[@]}" transitions ./build/ngc_ipc_tests "$peer" --windows-realtime "$host"
TMPDIR="$d" "${observe[@]}" transitions "$d/driver" "$peer" "$host" full
for k in 30300 32768; do
    TMPDIR="$d" prlimit --memlock=$((k*1024)):$((k*1024)) "$d/driver" "$peer" "$host" full || echo "full failed at $k KiB"
done
for k in 0 24576 32768; do
    TMPDIR="$d" prlimit --memlock=$((k*1024)):$((k*1024)) ./build/ngc_ipc_tests "$peer" --windows-realtime "$host" || echo "failed at $k KiB"
done
```

### Release verification and disposition

Run separately with the probes and benchmarks idle. The exception excludes the test that launches the physical executable. Run both full commands even after a failing result.

```bash
ctest --test-dir build -R '^ngc_(window_pool|window_transport|production_executor|ipc_window)_tests$' --output-on-failure --output-log /tmp/ngc726-focus.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc726-release1.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc726-release2.log
for i in 1 2; do
    diff -u <(sed -E 's/ +[0-9.]+ sec$//' "/tmp/ngc725-release$i.log") \
            <(sed -E 's/ +[0-9.]+ sec$//' "/tmp/ngc726-release$i.log")
done
```

All four focused tests passed in 49.26 s. The [pool tests](../src/PlanningWindowPoolTests.cpp) include 2,000 alternating cancellations and stale dispositions with sole plan ownership, zero tickets and diagnostic eviction checked, plus 2,000 concurrent admission/revocation generations. Both consecutive Release runs passed **18/21** in 148.34 and 148.40 s. All three IPC suites passed twice. Both normalized logs matched 7.2.5 exactly. Existing first failures remain moving Simulation snapshots in ngc_tests, following-error latching in ngc_mesa_tests and Huanyang startup Stop response validation in ngc_physical_backend_tests. Later cases in those executables remain unverified.

**7.2.6 and Phase 7.2 are complete for the current opt-in implementation, Linux Release fixtures and configured hardware-free host.** The result supports the existing capacities and host policy in that scope. It does not certify a fixed process budget for arbitrary programs, finite memlock policies or other platforms. Before deployment, repeat lock, fault and stack checks with the target allocator, libraries, thread set and resource limits. Size frontend memory against the intended program, retained presentation, Preview and diagnostic workload. Physical I/O and additional workers require separate measurements and qualification. Independent near-limit tail feasibility remains a separate review. The next proposed stage is **7.3 control latency**, including obsolete solves and recovery. No latency qualification, physical execution or commissioning was performed. ABI 13, Legacy default and Shared opt-in are unchanged.

## Phase 7.3 · Operator Feed Hold and Stop latency

**The longest observed wait was before publication.** A gentle stationary search kept an accepted Stop queued for 254.318 ms. Among natural Simulation trials moving at the control tick, entry to publication reached 30.529 ms for Hold and 31.762 ms for Stop during Adaptive initial planning. Restricting to moving-entry solves gives 20.189 and 18.166 ms respectively on Rosette. These are individual observations under the measured conditions. There is no established operator response limit.

### Where a request waits

The [manager and host](../src/include/machine/MachineSessionManager.h) serialize target and generation validation with admission. The outer manager mutex covers delegation. The host mutex protects power, activity, the pending presentation and admission checks. Hold also reads controller state under its mutex and checks the bounded command queue. Stop clears queued commands before enqueue. A prior accepted Hold can therefore disappear before dispatch, or its demand can be superseded before consumption. API success means queued. The immediate Holding display is no evidence of executor action. Neither command is the independent emergency-stop control block. The hosted executor samples that protective path locally. Simulation still needs scheduler service for sampling.

The program thread releases the host lock for [session service](../src/include/machine/MachineSession.h). The [controller](../src/ProgramExecutionController.cpp) services commands before checking batch eligibility. It handles a registration-time Hold as start-held, publishes Hold on an eligible Running operation and gives Stop priority through convergence. It requires matching epoch, generation, accepted mode, Held, no active joints and stationary commanded PVA. Stop also requires no queued execution items. Run after an operator Hold requires explicit Resume. Shared closure and Idle can make a queued Hold inapplicable. Shutdown can initiate Stop independently of dequeue.

The same thread drains events and presentation, then pumps up to 64 [driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h) steps. It checks for queued commands after successful steps and before pumping at supply rest. A request can race a check. A single step can include synchronous [rolling search](../src/include/machine/TrajectoryPlanner.h), prefix and suffix compilation, tail and traversal proofs, or finalization. The compiler progress callback tries the host lock for a display refresh at most once per 16 ms. It never drains commands. A request arriving during a solve waits for remaining work plus the return through service and scheduling. Another solve after publication can delay frontend matching even when the executor already acknowledged. A Shared [private solve](../src/WindowPlanningCoordinator.cpp) yields before classification. Route selection can obsolete the candidate while this work runs. Planning from predicted S confers no restart permission.

The sole [demand controller](../src/include/machine/ExecutorDemandController.h) assigns generations. Simulation publishes locally. Machine publishes through the ABI 13 latest-value mailbox. The [peer](../src/IpcExecutorPeer.cpp) can sleep 100 us after an idle pass. Its [bridge](../src/IpcExecutorBridge.cpp) services outputs, demand, ordered legacy ingress and then window service. A blocked event does not block the demand mailbox. Work already executing on the peer NRT thread, including Finish verification, can delay its next pass. The [core](../src/ProductionExecutorCore.cpp) samples demand before convergence, bounded ingress, second convergence, ownership, [window admission](../src/ProductionExecutorWindows.cpp) and advancement. A stationary restart may be admitted and activated in the same advancing tick. When admission occurs without advancement, a later tick rechecks permission. Consumption determines the order. Frontend submission time alone cannot establish it.

[Simulation](../src/InProcessSimulationRuntime.cpp) uses a 1 ms servo period and normally a 10 ms scheduler period, hence 10 or 500 ticks per nominal wake here. Crossing a chunk mid-batch can wait for NRT refill even at 1x. Above 1x the scheduler also checks refill and rolling supply at batch start and rolling supply mid-batch. Shared disables the Legacy rolling continuation wait. The RAII refill guard covers accelerated NRT work. The host releases the refill opportunity on normal and paused passes and releases the guard on exit or before the ordinary timed wait. Paused polling can take 16 ms with no command notification. A queued command wakes the host. Nothing wakes a synchronous solve to service a command. Machine scheduling has no refill wait.

The dedicated frontend reader drains latest observations and normally waits 1 ms. GUI snapshots overlay its cache. Intermediate acknowledgements can be skipped. The program thread joins stationary evidence to ordered disposition, selected effects, transfer drain and the matching epoch fence for Shared Stop. A supply rest alone cannot finish the epoch. Final status and host join include additional work. Neither the pump count, the servo period nor polling intervals bound wall latency under scheduling, lock contention, synchronous work or delayed delivery.

### Measurement contract

The [Phase 1 patch](../tools/atomic_planning_control.patch) fails standalone applicability in ProductionExecutorCore.cpp. It depended on earlier trace instrumentation. The [new patch](../tools/atomic_planning_latency.patch) and [recorder](../tools/LatencyProbe.h) apply only in a disposable source tree. The [diagnostic](../tools/atomic_planning_latency.cpp) uses the public manager API with the Phase 7 smoothing and planning settings. Each child runs one target request. Only the explicit Shared test constructor can select Machine and it names the hardware-free test peer. Input preparation uses the 7.1 recipes. No operator stores are loaded.

The [trial CSV](atomic_planning_latency.csv) contains signed microseconds from API entry except tickNs and non-time fields. Each row identifies fixture, backend, multiplier, target, action and zero-based repetition. Linux steady-clock nanoseconds share a monotonic domain across parent and child. The [reducer](../tools/atomic_planning_latency_report.py) sorts both streams and joins to the first corresponding publication by epoch, demand generation and mode (3 Hold, 4 Stop). A later cleanup Stop cannot satisfy a measured Hold. Blank means unavailable. Per-trial differences are meaningful. Independent column maxima must never be summed.

* queued samples just after insertion under the queue lock. api is successful return. dispatch samples after pop. publish and forward sample immediately before the corresponding mailbox calls. Use dispatch minus queued for queue residence including scheduling. Dequeue can precede API return.
* phase at entry and returnPhase at API return use outside (0), stationary entry (1), moving entry (2), recovery (3) or ended stationary input (4). It describes planner input. speed and x come from the preceding manager snapshot in inches and seconds. ticks is the latest displayed Simulation counter. solveStart and solveEnd enclose the overlapping planner call from after boundary setup through return, including any injected wait. pieces measures timing pieces at entry. candidate is the prospective ID, which can repeat on unsuccessful searches. predecessor identifies the moving or stopped window. window, route and branch are the latest preceding route observation. routes lists subsequent time:window:phase:lastBranch transitions, including cleanup. Route phases 0–5 mean none, normal, alternative, terminal, supply held and failed rest. Machine routes are peer observations and can skip transitions.
* Simulation tick is the post-call sample for the generation-changing tick. tickNs approximates its width including wrapper work. Consumption lies inside that call. v, a, chunk and lastBranch refer to the previous commanded state. ack records accepted generation after the tick. brake marks the first sampled feed-holding or active controlled-stop profile. Speed can still increase. An already Held acknowledgement needs no braking. rest checks stationary Held with the same motion and queue conditions as the controller. Machine peerAck and peerRest are the first corresponding peer NRT observations. v, a and chunk there are post-tick values. Machine consumption and first braking are inferred only between forwarding and observation. No RT clock or logging probes were added.
* frontend and observed are first accepted and first stationary samples at the frontend reader. matched is controller recognition. paused marks visible Hold. visible ends the target loop, which for supply Hold continues through explicit Resume and restart or program end. run and runPublish identify renewed authorization. joined includes cleanup, including a separate Stop where needed. fence is final Shared outcome (0 Completed, 1 Stopped, −1 absent). tickets counts remaining associations. An unrequested timeout or completion is a missed target and has no latency.
* The observer sleeps 200 us between snapshots. busy adds a second snapshot caller yielding between reads. Both compete for manager and host locks. Each process retains up to 8,192 records and dumps after quiescence. Clocks, extra Simulation snapshot reads, atomic recording, observer scheduling, snapshot coalescing and the refill protocol perturb results. No overhead subtraction or hard latency threshold is implied.

### Linux Release observations

**198 attempts, 168 accepted, 84 per action.** Each combination has three repetitions per action. All accepted trials reached matching stationary acknowledgement (epoch 1, generation 3), with zero final live tickets. All 84 Stops reached Stopped. All 84 Holds reached Paused, including six followed by explicit Resume. No accepted request timed out, faulted, was rejected or superseded. Simulation recorded 90 moving responses and 60 stationary acknowledgements, equally split by action. All 90 first profile observations were on the generation-changing tick. The largest measured wrapper interval on those demand changes across Simulation was 17.824 us. The peer provided 18 matched observations including six at supply rest.

The 30 misses are retained. Six Shared 50x linear trials completed without catching moving work with a moving snapshot. Six Legacy 50x Adaptive trials missed stationary entry with zero observed speed. For that reason initial targets planner entry regardless of observed motion on both implementations. Six injected obsolete targets missed under ordinary batching. Twelve Rosette relief targets expired after 8 s without catching a moving solve above 0.4 in/s. The earlier Rosette moving cases at 1x can still be on a rapid or plunge. These trials do not cover the full speed range or reproduce the older Phase 1 maximum. No cleanup Stop from a miss contributes a sample.

The next table reports independent observed maxima in **milliseconds**, in each cell entry to publication / entry to visible Paused or Stopped. Each action uses three observations. A dash indicates no measured target. Matched inputs and trigger predicates do not imply matched consumed PVA. In particular the Legacy and Shared Rosette 1x Hold speeds at the control tick differed by orders of magnitude in some trials.

| Fixture, target and multiplier | Legacy Hold | Shared Hold | Legacy Stop | Shared Stop |
| --- | ---: | ---: | ---: | ---: |
| Linear, stationary 1x | 16.276 / 33.707 | 16.085 / 22.615 | 16.264 / 21.891 | 16.758 / 23.661 |
| Linear, moving solve 1x | 13.498 / 179.954 | 14.681 / 178.578 | 12.668 / 61.302 | 14.218 / 59.720 |
| Linear, outside solve 1x | 0.072 / 168.456 | 0.009 / 131.517 | 0.009 / 49.065 | 0.117 / 32.133 |
| Linear, outside with reader 1x | 0.037 / 168.199 | 0.144 / 131.057 | 0.025 / 48.565 | 0.278 / 31.736 |
| Linear, moving solve 50x | 12.374 / 44.142 | — | 12.679 / 14.437 | — |
| Gentle, ended stationary 1x | 253.004 / 254.737 | 254.178 / 264.842 | 254.318 / 258.725 | 245.499 / 257.416 |
| Gentle, ended stationary 50x | 249.547 / 249.747 | 250.677 / 251.199 | 246.881 / 248.246 | 251.238 / 257.498 |
| Adaptive, initial 50x | 30.529 / 83.461 | 29.721 / 29.966 | 31.762 / 33.496 | 33.835 / 39.301 |
| Adaptive, stationary 50x | — | 35.515 / 36.926 | — | 29.439 / 38.550 |
| Rosette 30k F3600, moving solve 1x | 16.410 / 28.766 | 17.932 / 187.452 | 15.593 / 29.320 | 18.166 / 67.953 |
| Rosette 30k F3600, moving solve 50x | 15.054 / 16.587 | 20.189 / 20.727 | 14.857 / 16.788 | 18.080 / 20.568 |

**Separate interleavings and peer cases**, same units and convention. The ordinary Linux peer runs independently at 1 ms. Its supply fixture defers planning after the first commit until request return. The Shared 50x supply fixture uses natural starvation. For alternative, recovery and obsolete targets the diagnostic sleeps 120 ms in moving solves only. At 50x the first alternative could already be selected before another moving solve started. The sleep did not extend that recovery solve.

| Linear target | Hold | Stop |
| --- | ---: | ---: |
| Shared 1x, obsolete solve with 1 ms scheduler (single) | 72.216 / 81.005 | 72.791 / 81.214 |
| Shared 1x, executing alternative | 0.243 / 83.950 | 0.239 / 45.164 |
| Shared 1x, recovery during alternative | 13.279 / 79.660 | 13.553 / 60.845 |
| Shared 50x, recovery at S | 14.259 / 15.703 | 14.634 / 16.244 |
| Shared 50x, supply rest | 0.007 / 1.308 | 0.005 / 10.834 |
| Peer, outside solve | 0.008 / 8.777 | 0.006 / 7.980 |
| Peer, moving solve | 14.686 / 181.923 | 14.220 / 64.293 |
| Peer, supply rest | 0.008 / 2.341 | 0.007 / 3.589 |

With default batching the linear executor could wait for refill at an earlier chunk before B. With one tick per scheduler wake it crossed B while the obsolete solve was still running. All six single trials observed alternative window 1, branch 2 at entry, prospective moving window 2 and one obsolete result. The injected wait plus real work left 71.640–72.654 ms of solve time after entry. These are constructed interleavings. They demonstrate the inability to interrupt work even after its result becomes useless. They establish no natural maximum for obsolete work.

**Per-stage maxima** across accepted trials including targeted cases, in milliseconds unless marked. Reader to match includes any subsequent NRT work. Match to visible includes the remaining drain and polling for Stop. Join after loop can include a separate controlled Stop, thread teardown and power down. The peer timing columns use peer observations in place of same-tick measurements.

| Interval | Legacy | Shared | Peer |
| --- | ---: | ---: | ---: |
| API duration, us | 7.905 | 5.851 | 4.960 |
| Queue insertion to dispatch | 254.318 | 254.177 | 14.686 |
| Dispatch to publication, us (rounded up) | 0.2 | 0.6 | 0.3 |
| Publication to peer forwarding | — | — | 0.152 |
| Local publication or peer forwarding to accepted observation | 9.929 | 9.874 | 1.110 |
| Accepted observation to rest | 160.043 | 160.002 | 164.990 |
| Rest to frontend stationary sample | 1.055 | 1.046 | 1.007 |
| Frontend stationary sample to controller match | 13.684 | 3.113 | 1.045 |
| Match to visible response | 0.591 | 12.386 | 3.605 |
| Loop exit to joined | 10.505 | 12.288 | 11.427 |

The busy reader took 71,806–145,027 snapshots per trial. API entry to return stayed below 8 us here. This small sample cannot exclude lock starvation. All 120 overlapping calls returned before their measured solve ended. The largest gap from solve end to publication among these calls was 1.386 ms. In linear-legacy-1-stationary-hold-0 the cache already showed rest at 19.841 ms, but the controller matched at 33.525 ms after another solve. Acceleration changes wall time spent on trajectory execution and where waits occur. It cannot scale down a CPU solve by the playback multiplier.

**Actual worst visible trials** per target and action, plus moving Simulation examples. Every timestamp on a row is cumulative from one API entry in milliseconds. The peer Ack and Held timestamps are upper observations. The two peer publications below reached forwarding at 14.582 and 14.256 ms respectively.

| Trial | Solve end | Publish | Ack | Held | Reader rest | Matched | Visible | Joined |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| gentle-legacy-1-ended-hold-2 | 247.217 | 247.225 | 253.012 | 253.012 | 253.757 | 254.686 | 254.737 | 263.366 |
| gentle-legacy-1-ended-stop-2 | 250.111 | 250.119 | 257.472 | 257.472 | 258.486 | 258.580 | 258.725 | 267.523 |
| gentle-shared-1-ended-hold-0 | 252.992 | 254.178 | 263.345 | 263.345 | 264.291 | 264.765 | 264.842 | 276.367 |
| gentle-shared-50-ended-stop-2 | 249.999 | 251.238 | 251.247 | 251.247 | 251.334 | 251.342 | 257.498 | 264.476 |
| linear-peer-1-moving-hold-2 | 14.324 | 14.466 | 15.683 | 180.673 | 181.036 | 181.854 | 181.923 | 184.189 |
| linear-peer-1-moving-stop-1 | 14.130 | 14.220 | 15.207 | 61.143 | 61.253 | 61.879 | 64.293 | 68.951 |
| 3600-shared-1-moving-hold-0 | 16.305 | 16.817 | 26.149 | 186.151 | 186.475 | 187.348 | 187.452 | 198.021 |
| 3600-shared-1-moving-stop-0 | 16.452 | 16.960 | 26.431 | 56.436 | 56.785 | 57.194 | 67.953 | 76.468 |

The longest queue residence was gentle-legacy-1-ended-stop-0. Of 254.318 ms in the queue, 254.308 ms overlapped the residual solve. Its 8,397 timing pieces and zero initial speed separate planning latency from braking. The two Rosette examples had 0.19685 in/s at consumption. Their profile response began on the acknowledging tick, followed by approximately 160 and 30 ms of wall time to rest respectively. Even the same initial speed does not imply identical acceleration, remaining path or stop policy.

### Ordering, progress and regressions

* [bridgeRestartRace](../src/PlanningWindowPoolTests.cpp) steps the Linux IPC demand producer, IpcExecutorBridge, window transport and the same core in one process. It stages a verified restart after supply rest. A nonadvancing service call creates a deterministic admission gap. With the 11 prior route effects unread, Stop forwarded before advancement revokes the descriptor. Publishing the identical Stop but delaying the bridge one advancing tick produces activation and retirement with exactly two extra entry effects. Both orders return the handle once, acknowledge stationary Stop generation 2 and deliver the Stopped fence. This constant-position fixture isolates credit and order. The ordinary peer, RT moving Stop and Simulation profiles cover actual braking. There is no claim of an externally schedulable gap inside one advancing call.
* The same fixture separately forwards Hold then Run and coalesces them before forwarding. Both revoke the generation-1 restart, acknowledge Run 3, preserve the earlier effects and emit no terminal fence. Existing stationaryRestart also proves fresh entry and stale replay rejection. In every measured supply Hold the operator resumed after visible pause, Run advanced to generation 4 and a fresh window activated. At 50x all three reached completion with ten restarts each. Peer cases observed resumed motion then stopped. Supply Stop needed no Resume.
* bridgeSelection varies Finish across B with bytes already staged. bridgeOrdering separates staging, admission and activation. remoteInterrupt, remoteLateReserve and remoteFinishPressure exercise interrupted transfers and blocked replies. The [Linux IPC suite](../src/IpcTests.cpp) exercises partial uploads, blocked delivery, peer loss, failure and terminal drain. These tests complement the separately delayed demand. A descriptor, return or latest snapshot cannot substitute for ordered evidence.
* acceleratedSupply explicitly releases mid-batch waits at ticks 2, 4 and 6. It checks progress through alternative selection, rest, storage return and cancellation with unread effects, then requires a Stop fence and ownership return. [testSharedWindowPlayback](../src/test.cpp) covers complete manager epochs at 1x and 1000x. The 50x trials add real solve, Hold, Resume and Stop interleavings. This is conditional progress with a serviced NRT owner. A stalled owner or unfair scheduler has no wall-time guarantee.
* The historical moving-snapshot failure was a test race. An [isolated trace of the original check](atomic_planning_latency_snapshot.csv) logged each poll of testTimedSimulationPublishesSnapshotsDuringPlanning at e5bfd8a. By poll 12 motion was visible and X increased through 0.00106667 at 0.08 in/s. Poll 42 already saw the first continuous horizon and ended observation before X could exceed 0.01. A snapshot counter and the independently overlaid pose can have different ages. The revised regression holds the existing NRT continuous diagnostic callback open with a finite escape. It requires two increasing active positions above the same threshold during that interval, retains the snapshot duration check and requires planning to finish. This isolates reader progress while the planner cannot service controls. No production timing change was indicated.

### Configured Linux host

The [configured tests](linux_build.md#shared-planning-windows-on-a-configured-rt-host) used the uninstrumented hardware-free peer. Kernel 6.18.40-rt6-arch2-3-rt-lts reported PREEMPT_RT active. CPUs 6–7 and 14–15 were isolated, CPU 15 and sibling 7 outside the caller's 0–5,8–13 affinity. Priority limit 98, unlimited memlock, timer migration off, workqueue mask 3f3f and performance policy were checked. Peer policy verification passed on every connection with a pinned FIFO 98 servo, NRT exclusion and 30,164–30,168 KiB locked. No persistent configuration changed.

[RT samples](atomic_planning_latency_rt.csv) cover 9,800 reported 1 ms ticks across six normal connections with no misses or skips, 13.368 us maximum wake lateness, 7.454 us maximum execution and 981.718 us minimum slack. Moving Stop accounted for 100 reported ticks. A separate deliberate 3.5 ms delay recorded one miss, three skips and −2,525,392 ns slack at tick 170. Safe output occurred on that same tick, X stayed at 0.050345245441623436, the Faulted fence drained and shutdown acknowledged safe outputs. These tests establish host policy and execution behavior. The end-to-end Machine table used ordinary scheduling and cannot be interpreted as configured RT latency or physical response.

### Reproduction

Use a fresh build/latency directory. The [source copier](../tools/atomic_planning_source.py) leaves operator state outside the isolated run directory. The [runner](../tools/atomic_planning_latency.py) records one trace per process and defaults to three repetitions. The retained matrix was collected in two batches, adding single, initial and relief targets after inspecting misses. The production build overlapped the end of the last ordinary batch and the start of the supplementary batch. Treat the timings as loaded observations. All benchmarks finished before verification. The reducer checks ordering and terminal state on matched rows. remainingUs, queueUs and totalUs give residual solve time after insertion, queue residence and visible response respectively.

~~~sh
git apply --check tools/atomic_planning_latency.patch
python3 tools/atomic_planning_source.py --latency
python3 tools/atomic_planning_inputs.py build/latency/runs
cmake -S build/latency/source -B build/latency/bin -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build build/latency/bin -j8 --target ngc_simulation_diagnostic ngc_ipc_test_peer
python3 tools/atomic_planning_latency.py build/latency/results
python3 tools/atomic_planning_latency_report.py build/latency/results > build/latency/summary.csv
~~~

For the uninstrumented build, check host prerequisites again before the two optional RT commands. CPU 15 is specific to this host.

~~~sh
cmake --build build -j8
uname -r
ulimit -r
ulimit -l
cat /sys/kernel/realtime /sys/devices/system/cpu/isolated /sys/devices/system/cpu/cpu15/topology/thread_siblings_list
taskset -pc $$
host=$(mktemp --suffix=.toml)
printf '%s\n' '[runtime]' 'realtime_cpu = 15' 'realtime_priority = 98' 'lock_memory = true' > "$host"
./build/ngc_ipc_tests ./build/ngc_ipc_test_peer.exe --windows-realtime "$host"
./build/ngc_ipc_tests ./build/ngc_ipc_test_peer.exe --windows-deadline-fault "$host"
ctest --test-dir build -R '^ngc_(window_pool|window_transport|production_executor|ipc_window|ipc_window_manager|ipc)_tests$' --output-on-failure --output-log /tmp/ngc73-focus.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc73-release1.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc73-release2.log
~~~

### Synchronous planning decision

**A queued control can wait essentially the entire residual solve.** The historical 7.1 solve and restart maxima measured other intervals. Here, even at zero velocity the session sometimes took over a quarter second to publish an accepted demand. Moving work also delayed publication, including controls during a result already made obsolete by alternative selection. The observed data justify evaluating the [single cancellable planning worker](atomic_planning_windows.md#deferred-engineering-decisions) before wider adoption. No response budget was specified. No finite worst-case service bound or pass/fail latency decision follows.

A prototype should leave the session as sole publisher and owner of demand, authority, presentation, ordered disposition, restart authorization and fencing. Give one worker an immutable, charged input view and private compiler/search state. Bound the handoff to one outstanding candidate, reserve disjoint identifiers and keep cancelled inputs pinned until quiescence. Check cancellation between attempts and during long compilation/proof stages. Never let a callback dispatch reentrantly into mutable planner state. The session must be able to publish Stop without waiting for cancellation, and must reject obsolete results by epoch, predecessor, selected route, cursor and current authorization. Preserve stream failures, require renewed acknowledged Run and a matching rest before restart, and join before teardown or storage reuse. Keep the accelerated clock runnable for tick-dependent waits. Measure extra retained memory, cancellation tail, new contention, supply stops and recovery frequency alongside this matrix. A worker removes one queue dependency but cannot guarantee peer, scheduler, verification or braking time.

### Release verification and disposition

All six focused tests passed in 142.15 s. Both consecutive permitted Release runs passed **19/21** in 162.21 and 162.19 s, including all three IPC suites. Comparing each /tmp/ngc73-releaseN.log to its /tmp/ngc726-releaseN.log after removing elapsed times showed only the change from failing to passing ngc_tests and its resulting output and summary differences. The snapshot regression and subsequent tests in that executable now ran successfully twice. The two existing first failures remain Mesa following-error latching in ngc_mesa_tests and Huanyang rejected startup Stop validation in ngc_physical_backend_tests. Later cases in those executables remain unverified. The physical Mesa executable was excluded.

**Phase 7.3 characterization and ordering verification are complete in the tested Linux scope.** The remaining issue is synchronous service latency. Next, prototype the single-worker option in isolation and compare paired trials, particularly long stationary searches, genuinely obsolete moving work and higher-speed Rosette motion. Qualification would additionally require operator response criteria, broader loaded-host evidence and an independent physical review. No physical operation, production execution change, default change or ABI change was made. Legacy remains the default, Shared remains opt-in and ABI 13, the 7.2 capacities, Finish count and outward-rounded traversal checks, failed-start handling and terminal Unavailable are unchanged.

## Phase 7.4 · One cancellable planning worker

**Continue the prototype in isolation.** In 40 natural Simulation requests overlapping a Shared solve, the worker let the session publish all 40 demands before the solve returned. Synchronous Shared published none before return. Median API entry to publication fell from 17.317 ms to 7.154 us. The executor acknowledged 24 of the 40 worker demands before solve exit. The other 16 show why publication, consumption and cleanup need separate clocks. A later Stop during the gentle search took 112.888 ms from cancellation to worker quiescence despite publication in 7.114 us. There is no specified response budget. These observations support further work on cancellation, without changing application defaults or qualifying physical use.

### Ownership and progress

[MachineSessionManager](../src/include/machine/MachineSessionManager.h) accepts an optional third argument `WindowWorkerOptions{.enabled = true}` for Shared Simulation. The only Machine selection is the explicit hardware-free `SharedMachinePeerForTesting::worker` option. The configured Machine host never receives that option. Legacy remains the application default and Shared remains synchronous unless selected separately. There is no configuration key or wire negotiation for worker use.

1. Manager and host locks still serialize authority and command admission. [MachineSession](../src/include/machine/MachineSession.h) runs [ProgramExecutionController](../src/ProgramExecutionController.cpp) before batch eligibility, then services backend observations and ordered effects in the [driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h). The same NRT thread retains demand generation, presentation, staging, protected failure, restart and fence responsibility throughout. Emergency stop remains independent. The dedicated observation thread continues to drain the latest execution snapshot.
2. [WindowExecution](../src/WindowExecutionAccounting.cpp) yields after submitting one solve. While pending it stops further input and publication for this chain. It continues servicing replies, route decisions, effects, returns and failure traffic. The session can publish Stop before any cancellation or join. Hold preserves useful private work. Only operator Resume can renew Run. The ordinary pump still has a 64-step budget and checks for commands between successful steps. A command can race any check.
3. The [coordinator](../src/WindowPlanningCoordinator.cpp) owns one lazily created NRT thread per active continuous chain, reused across that chain's searches. A semaphore wakes it for one slot or shutdown. Release/acquire of completion transfers the slot back. The worker sleeps between jobs. There is no second input queue, concurrent writer or polling loop on the worker. The session polls readiness at existing service opportunities. Command notifications can wake the host independently. No worker synchronization or measurement code runs on the production servo.
4. The session validates and charges original slices, both retained cursors and accepted plans under the unchanged 7.2 limits. It reconstructs the same private working geometry as a synchronous solve, moves the working command deque and prepared window into the job and retains the original later slices. Immutable curves stay shared. The job pins the selected geometry even if Alternative releases the moving cursor. No append, chain end or new candidate can enter during the solve. The load, split and compiler workspace remain transient allocations outside the retained history budget, as in 7.2.6.
5. Synchronous search borrows the [planner](../src/include/machine/TrajectoryPlanner.h), advances its compiler and window IDs, extracts the winning suffix and restores position, predecessor, analytic and emitted boundaries and rolling speed hint. The worker initializes those fields in a separate planner with the same limits, effort, rolling target, chain provenance, retry bounds, latest slice and diagnostics. The prefix cache moves with the working view. Neither display refresh nor user diagnostic callbacks transfer. Speculative finalization already skips ordinary publication diagnostics. The session imports search diagnostics while preserving live window accounting. Only current work returns the cache and last rolling failure. Alternative clears the cache. Its stopped cursor still aliases the winning split at S.
6. The single job exclusively owns the remaining ID namespace while outstanding. Only finalized, verified plans spend IDs. The session takes the compiler and window high-water marks even for a discarded success, a capacity retry or a result abandoned at close. Candidate-local unsuccessful proof trials never publish references. The session retains its own boundary throughout. A decision during the solve cannot be overwritten by restoring a stale pose.
7. After controls and ordered delivery the session checks epoch, entry scope, predecessor, sequence and exact pinned geometry identity. A late moving success or candidate-specific failure following Alternative earns no effects. Stream errors retain epoch scope. Startup or job preparation exceptions enter epoch protection. Worker exceptions are caught and reported through the same protected path. Current proof and capacity errors retain their targeted disposition and bounded retry rules. The session still measures intrinsic work, checks retention, stages complete packets and verifies Finish. No worker result grants execution authority.
8. Recovery may start from predicted S. Even when rest arrives during the solve, authorization requires the selected rest event, matching stationary snapshot, branch, position, zero derivatives and queue state, and current accepted Run generation. The session rechecks before restart upload and yields again before commit. Admission and activation independently check the unconsumed boundary. Only activation consumes it. A stale or revoked restart needs fresh IDs and authorization. Stop, failure and abandonment suppress publication.

Cancellation is cooperative. The [compiler](../src/TrajectoryCompiler.cpp) checks a private atomic flag on entry, through prepared pieces, at materialization callbacks and during per-piece proof. The planner checks speed attempts and route chunks. Suffix probes inherit the flag. A private cancellation exception unwinds partial work. PathTempo between callbacks, individual curve and numerical operations, splitting, packet assembly, allocation and destruction can still run uninterrupted. There is no wall-time bound. Normal return to Legacy waits for readiness while the session continues servicing the backend. Close signals and joins before releasing inputs. Disconnection can join directly while invalidating the chain. A blocked solver can delay that cleanup and the final Unavailable display. No lost peer can supply a successful fence.

Remaining synchronous costs include input reconstruction, history scans, result adoption and destruction, traversal measurement, staging and Finish verification, ordered presentation and host snapshot copying, legacy and exact-stop work and peer service. Thread creation and join also cost time. The existing refill guard covers the NRT service pass, never the whole private solve. Shared keeps rolling supply waiting disabled and releases refill opportunities on ordinary and paused passes. Demand acknowledgement, admission, activation, alternative execution, cancellation, storage return, supply rest and terminal drain can therefore advance while the job is outstanding.

### Trials and interpretation

The [252 trials](atomic_planning_worker.csv) preserve 220 matched responses, 24 missed targets and eight uninterrupted runs. There were 120 Simulation braking observations, 76 stationary responses and 24 peer responses. All ended with zero live tickets. The historical [7.3 data](atomic_planning_latency.csv) remain separate. The initial 204 trials used two repetitions of the broad matrix. The 48 targeted repeats numbered 100–101 followed additional cancellation checks during geometry conversion and route verification, cancellation-aware test gates, preservation of ID high-water marks at close and deferral of normal teardown until readiness. Compare within batches. The earlier cleanup measurements include the possibility of joining directly after ownership return.

The 7.3 measurement contract and units above apply. The [reducer](../tools/atomic_planning_latency_report.py) checks generation-matched responses, ordered timestamps, Stop fences, throughput completion and exclusive job ordering. The [summary](../tools/atomic_planning_worker_report.py) groups successful requests with a recorded overlapping solve, excluding injected targets and supply waits. The two Shared Simulation groups use the same targets and repetition counts. Legacy provides context on a smaller matrix. Matched fixtures do not guarantee identical positions, velocities or scheduler phases.

| Natural overlap | Trials | Median API return, us | Median queue, us | Median publication, us | Maximum publication, us | Acknowledged before solve exit |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Legacy Simulation | 32 | 0.601 | 16,088.084 | 16,088.844 | 250,069.209 | 0 |
| Shared Simulation | 40 | 0.742 | 17,316.228 | 17,316.809 | 253,798.177 | 0 |
| Worker Simulation | 40 | 2.705 | 6.427 | 7.154 | 11.662 | 24 |
| Shared peer | 4 | 0.571 | 13,812.372 | 13,812.868 | 14,313.710 | 0 |
| Worker peer | 4 | 2.645 | 6.743 | 7.248 | 9.328 | 3 |

For the 10 moving Hold and 10 moving Stop observations per Shared Simulation group, maximum publication times were 19,672.868 and 18,374.830 us synchronously and 10.550 and 8.576 us with the worker. The largest worker publication interval during a natural solve was Adaptive initial Stop at 50x, stationary at consumption. In 7.3 Adaptive could already be moving by consumption. The 30k Rosette 1x moving target reached 17,520.687 us synchronously and 10.079 us with the worker. The higher-speed target required a displayed speed above 0.4 in/s during a moving solve. All 12 attempts at 1x missed. All eight targeted attempts at 50x hit, with pre-tick speeds of 0.423–0.635 in/s and maximum publication of 17,120.676 and 7.695 us respectively. The other misses were eight accelerated linear moving requests and four synchronous obsolete requests.

* Gentle 50x synchronous Stop repetition 1 spent 253,796.975 us queued. Its solve ended 252,508.034 us after API entry. Residual solve and queue residence overlap. The worker published both 1x gentle ended Stops within 7.865 us. The targeted late trials waited at least 30 ms into the ended search without stalling the solver. Worker Stop 100 published at 7.114 us, acknowledged at 1,767.901 us and reached verified rest at 1,768.031 us. The reader observed rest at 2,389.893 us and the controller matched it at 3,182.820 us. Completion was visible at 120,117.491 us and joined at 121,799.308 us. Quiescence took 112,888.399 us from cancellation. The largest natural cancellation interval was 143,109.149 us during cleanup Stop after a gentle Hold. Hold itself does not request worker cancellation.
* Outside a solve the linear worker maximum was 373.861 us against 354.534 us synchronously. A separate yielding reader took 80,672–145,723 snapshots across individual busy trials including Legacy. Busy Shared publication reached 24.657 us synchronously and 268.571 us with the worker. The reader counts and API/queue intervals show exposure to contention. They cannot isolate mutex wait time. The out-of-solve measurements warrant keeping input, publication and observation costs under review.
* The ordinary Linux peer used the hardware-free executable. Worker moving Hold 0 published at 7.364 us, forwarded at 132.632 us, first showed acknowledgement at 1,241.219 us and rest at 56,140.993 us. Frontend rest followed at 56,885.108 us and visible pause at 57,399.996 us. The internal consumption and braking tick are inferred between forwarding and peer observation. The peer can sleep 100 us when idle. These timings do not characterize a physical drive or configured RT response.

### Stalls, route selection and returns

The disposable probe sleeps 120 ms inside moving solves for obsolete, alternative, recovery and single. The single variant also changes the Simulation scheduler period to 1 ms. Peer supply tests intentionally withhold new planning after commit. Keep these separate from natural response samples.

The single variant caught all eight controls on the alternative with a moving solve still outstanding. Worker Stop 100 published in 8.156 us. The braking sample was at 967.800 us, rest at 39,959.443 us, worker quiescence around 56,870 us and visible Stop at 58,131.287 us. The abandoned solve could hold up cleanup even after braking finished. In single Hold 100, worker publication came at 6.712 us versus 72,252.961 us synchronously. Yet the worker case reached visible pause later, at 91.686 ms versus 80.948 ms. The respective speeds at consumption were 0.1876 and 0.0075 in/s. The synchronous executor had already nearly finished the alternative. An earlier demand can change the entire braking interval.

At the ordinary scheduler period the worker caught all four obsolete targets during alternative execution. The synchronous alternative target caught four controls after solve exit. For recovery, all 16 requests at 1x overlapped a solve from S during alternative execution. All 16 at 50x overlapped recovery at supply rest. Worker publication reached 8.326 and 6.392 us respectively. The equivalent synchronous maxima were 13,771.881 and 15,473.415 us. The moving cases differed in entry speed and remaining path. The separate supply Hold cases required explicit Resume, with 10 restart activations through completion for each accelerated Simulation run. Each peer reported renewed motion after one restart. Supply Stop needed no Resume.

The [patch](../tools/atomic_planning_latency.patch) records jobs on the owning threads. The jobs field uses pipe-separated records of the form `us:event:epoch:serial:mode:id:sequence:window:pieces`. Time is relative to API entry or the first record when no request occurred. For job, mode is initial 0, moving 1 or restart 2, id is predecessor and window is prospective. Sequence is the last validated stream cursor. For quiet, mode samples cancellation and id gives the next window ID. For receive, mode indicates obsolescence. Zero placeholders on other events have no meaning. The serial is process-local and distinct from both demand generation and prospective window ID. The routes field and the matched epoch and demand columns use the 7.3 conventions. The cancelUs pairs give serial and signed quiet minus first cancellation sample. A negative result would mean completion won. Cancellation may come from route selection or a later cleanup Stop. Timestamps bracket flag exchange and completion release only approximately.

Across all 1,036 worker jobs, posting to worker start took a median 5.420 us and maximum 606.042 us. From quiet to collection the 978 received results took a median 432.984 us and maximum 1,155.948 us. Abandonment can destroy a private result without collection. All 1,036 jobs had a quiet sample. A later job always followed receipt of the previous one. There were 80 cancellation intervals across 72 runs. The probe counts callbacks, scheduling delays and injected sleeps inside its enclosing intervals. It uses the bounded [7.3 recorder](../tools/LatencyProbe.h), steady clock, shared atomic index, extra tick reads in disposable Simulation and a 200 us target poll. The frontend reader normally waits 1 ms, the session typically waits one servo period between unproductive passes and paused service can wait 16 ms. The normal 10 ms Simulation scheduler batches 10 ticks at 1x and 500 at 50x. Neither observer cost nor tick scheduling jitter was subtracted. Each maximum is an observation of one interval. They cannot be added into a bound.

### Throughput and memory

The uninterrupted linear runs timed first program Run publication through visible completion. Each row covers two runs. The solveSeconds counter includes planning attempts collected by the coordinator, including obsolete work. It excludes handoff, session-side capacity measurement and publication. Commits per solve second is descriptive for this workload. Interrupted runs can omit a job discarded at teardown.

| Simulation | Run to completion, ms | Solves | Commits | Supply rests | Restarts | Commits per solve second |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| Shared 1x | 1,090.96–1,091.17 | 24 | 24 | 0 | 0 | 83.7–84.9 |
| Worker 1x | 1,091.39–1,091.54 | 24 | 24 | 0 | 0 | 85.0–85.9 |
| Shared 50x | 320.50–321.70 | 12 | 11 | 11 | 10 | 70.2–70.4 |
| Worker 50x | 341.70–352.07 | 12 | 11 | 11 | 10 | 74.9–75.0 |

At 1x the elapsed times were close. At 50x the worker took longer overall despite less measured solve time. Polling, handoff and scheduler interaction deserve investigation. The accelerated supply stops were present in both modes. The last supply boundary closed with no additional motion. This sample cannot establish the frequency on longer production paths.

The [allocation runs](atomic_planning_worker_memory.csv) used the 7.2.6 glibc [allocation counter](../tools/atomic_planning_memory.cpp) separately from the latency probe. Three consecutive reset epochs at 50x included a return to the origin. All finished 2,104 blocks with zero live tickets. The linear runs committed 11 windows with 11 alternatives and the gentle runs one with no alternative. All four processes returned to zero tracked live bytes after destruction.

| First epoch | Shared peak bytes | Worker peak bytes | Difference | Shared end bytes | Worker end bytes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Linear | 28,818,336 | 28,821,096 | +2,760 | 15,545,704 | 15,542,576 |
| Gentle | 138,494,240 | 138,498,640 | +4,400 | 16,407,616 | 16,364,816 |

These are whole-process live allocation observations. The differences cannot isolate a thread's cost. History charge peaked at 5,950,032 bytes for both 1x linear modes and 5,983,080 at 50x. In the latency CSV retainedBytes is this peak charge and peakKiB is process high-water RSS. The worker slot including inline planner measured 4,456 bytes in the instrumented build including an eight-byte serial. It owns the transferred working vectors, private diagnostics and solver scratch. Compared with the 7.2.6 layouts the current planner grew from 4,248 to 4,256 bytes, driver from 5,560 to 5,608, host from 18,240 to 18,304 and WindowExecution from 3,696 to 3,744. These sizes nest. The replacement allocation functions exclude thread stacks, mappings, direct C allocation and unused arenas. Linear worker high-water RSS reached 44,764 KiB versus 39,816 synchronously. Gentle reached 172,072 versus 199,940 KiB. A new thread and allocator reuse can change RSS in either direction. No finite total memory guarantee follows.

### Regressions and Linux host

[Worker regressions](../src/PlanningWindowPoolTests.cpp) use finite semaphore gates at job entry or after the actual solve. They require an accepted generation at the executor before release in initial, moving and restart cases. They cover Stop alone and Hold through stationary acknowledgement, explicit Resume and Stop. The restart fixture withholds delivery through selection and rest. Delayed success, real soft-limit proof failure and cancellation before computation exercise both orders at B. A verified late success spends window ID 2, recovery uses 3 and still cannot bind without rest. A cancelled attempt with no candidate leaves ID 2 available. A current recovery proof failure remains targeted. An injected exception becomes an epoch failure. The fixtures check selected marker order, monotonic chunks, disposal and the Stopped fence.

[Manager playback](../src/test.cpp) repeats both 1x and 1000x epochs on the same host in each mode, retaining marker, completion, activation and fence checks. [IPC loss](../src/IpcTests.cpp) delays a real private job until peer loss cancels it, requires quiescence, no commit or successful fence and terminal Unavailable through join. The existing protected failure, blocked delivery, traversal, restart, bridge ordering, activation races and moving-snapshot regressions remain enabled. Thread creation failure is handled but was not forced at the OS level.

The [configured runs](atomic_planning_worker_rt.csv) used the uninstrumented hardware-free peer independently of the ordinary worker latency runs. Linux 6.18.40-rt6-arch2-3-rt-lts reported PREEMPT_RT active. CPUs 6–7 and 14–15 were isolated, CPU 15 and sibling 7 excluded from caller affinity 0–5,8–13. FIFO limit 98, unlimited memlock, disabled timer migration, workqueue mask 3f3f and performance governor were rechecked. Policy verification observed FIFO 98 on CPU 15 and 30,160–30,168 KiB locked. The six normal connections reported 9,800 ticks, zero misses and skips, maximum wake lateness 15.758 us, maximum execution 7.013 us and minimum slack 981.808 us. A separate deliberate 3.5 ms output delay produced one miss and three skipped periods. Tick 169 had −2,525,378 ns slack and safe output on that tick. X remained 0.050345245441623436 through 33 later ticks. The Faulted fence drained and shutdown acknowledged safety. These checks cover the existing shared executor and host policy. No RT configuration was changed and no physical executor was run.

### Reproduction

Run from the repository root on Linux with fresh output directories. The 7.3 patch applied to ba75cd3 before modification. The adapted patch applies to this working tree. Reproduction uses the final source for both batches. The [source copier](../tools/atomic_planning_source.py) and [input generator](../tools/atomic_planning_inputs.py) leave operator state and the 7.3 tree alone. The original Rosette SHA-256 was d78be3345fc64e5572c47eda929904b012bbbe26e3ea59b459b45920e0f54464. Only generated copies receive G64 P0.127 and coordinate translations.

~~~bash
cmake --build build -j8
git apply --check tools/atomic_planning_latency.patch
d=build/latency74
python3 tools/atomic_planning_source.py --latency --directory latency74
python3 tools/atomic_planning_inputs.py "$d/runs"
cmake -S "$d/source" -B "$d/bin" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic ngc_ipc_test_peer
python3 tools/atomic_planning_latency.py --worker --repeat 2 "$d/results"
python3 tools/atomic_planning_latency.py --targeted --repeat 2 "$d/followup"
python3 tools/atomic_planning_latency_report.py "$d/results" "$d/followup" > "$d/summary.csv"
python3 tools/atomic_planning_worker_report.py "$d/summary.csv"

flags=(-std=c++23 -O3 -DNDEBUG -Isrc -Isrc/include -Ipath_tempo/third_party/ruckig/include -isystem tomlplusplus/include)
libs=(build/libngc_core.a build/libngc_configuration.a build/path_tempo/libPathTempo.a build/path_tempo/third_party/ruckig/libruckig.a)
clang++ "${flags[@]}" -fno-access-control tools/atomic_planning_memory.cpp "${libs[@]}" -o "$d/memory"
"$d/memory" > "$d/layout.csv"
mkdir "$d/memory-runs"
cp -r "$d"/runs/{autoload,machine.toml,tool_table.txt,linear.nc,gentle.nc} "$d/memory-runs/"
sed -i '1a G0 X0 Y0' "$d/memory-runs/"*.nc
for f in linear gentle; do
    for m in shared worker; do
        (cd "$d/memory-runs" && ../memory "$f.nc" "$m" reset) > "$d/$f-$m.csv"
    done
done
awk 'NR==1 || FNR>1' "$d"/{linear,gentle}-{shared,worker}.csv > "$d/memory.csv"
~~~

Check [RT prerequisites](linux_build.md#shared-planning-windows-on-a-configured-rt-host) again before repeating the optional configured tests. The CPU below is host-specific. Use the normal uninstrumented build. Run CTest with benchmarks idle and run both full commands regardless of the first exit status.

~~~bash
uname -r
ulimit -r
ulimit -l
taskset -pc $$
cat /sys/kernel/realtime /sys/devices/system/cpu/isolated /sys/devices/system/cpu/cpu15/topology/thread_siblings_list
cat /proc/sys/kernel/timer_migration /sys/devices/virtual/workqueue/cpumask /sys/devices/system/cpu/cpu15/cpufreq/scaling_governor
host=$(mktemp --suffix=.toml)
printf '%s\n' '[runtime]' 'realtime_cpu = 15' 'realtime_priority = 98' 'lock_memory = true' > "$host"
./build/ngc_ipc_tests ./build/ngc_ipc_test_peer.exe --windows-realtime "$host"
./build/ngc_ipc_tests ./build/ngc_ipc_test_peer.exe --windows-deadline-fault "$host"
ctest --test-dir build -R '^ngc_(window_pool|window_transport|production_executor|ipc_window|ipc_window_manager|ipc)_tests$' --output-on-failure --output-log /tmp/ngc74-focus.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc74-release1.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc74-release2.log
~~~

### Verification and decision

All six focused suites passed in 143.68 s. Both consecutive permitted Release runs passed **19/21** in 164.44 and 164.38 s. Removing only the trailing elapsed seconds from each test and total line gave identical logs to the corresponding /tmp/ngc73-release1.log and /tmp/ngc73-release2.log. Both runs passed ngc_tests and all IPC suites. The existing first failures remain the Mesa following-error fixture and the Huanyang rejected startup Stop fixture. Cases after those failures in their executables remain unverified. The physical Mesa configuration test was excluded. ABI 13, the 7.2 capacities, exact Finish count and outward rounding, failed-start handling, control authority and checked shutdown remain unchanged.

**Phase 7.4 is complete within the Linux prototype scope.** Keep synchronous Shared available for paired comparisons. Continue with the worker opt-in for Simulation and hardware-free testing. Next, isolate the long cancellation interval inside the gentle compilation with stage timing around PathTempo and proof calls. Evaluate bounded cancellation points there and measure whether waking the session on result readiness can reduce accelerated refill cost without adding lock dependencies. Recheck the outside-solve outliers and longer workloads under contention before considering wider use. No physical qualification, Windows result or worst-case response claim follows from these trials.

## Phase 7.5 · Worker cancellation and refill latency

**Keep cooperative cancellation inside PathTempo. Keep polling for now.**
On the gentle late Stop, cancellation to quiescence fell from 115–119 ms
to 2.12–2.45 ms in the stage probe. A separate wakeup experiment cut
typical collection delay by about 0.6 ms but did not consistently improve
50x playback. These are Linux Release observations on one host.

### Where the worker spent the time

The [stage trials](atomic_planning_stages.csv) use the
[disposable probe](../tools/atomic_planning_stages.py) in private copies of
both repositories. The baseline was NGC bdc92a3 and PathTempo 55547dd.
Each child used Spatial planning and velocity-targeted smoothing. The
gentle run ends with 2,100 lines and 8,397 timing pieces. The ended target
requests control when the ended search first becomes observable. Late waits
at least 30 ms into that search. Spatial and verify target actual work by
observing a flag around the call. None delays the solver. The observer
can miss a stage. Hold retains the job, so any subsequent cancellation
belongs to the cleanup Stop or a route decision.

* Baseline late Stop 0 cancelled job 62 at 8.606 us after API entry.
  [TrajectoryCompiler](../src/TrajectoryCompiler.cpp) was inside
  [PathPlanner::solve](../path_tempo/include/path_tempo/detail/PathPlanner.inl).
  Input reduction had already finished. [solveLocal](../path_tempo/src/Planner.cpp)
  was building the conservative velocity floor. Baseline transition solves,
  sampled correction and a second pass followed. Spatial optimization took
  45.137 ms elapsed and 44.974 ms of worker CPU. Transition validation and
  repair setup followed. Group refinement took 29.423 ms elapsed and
  29.329 ms of worker CPU. Time off CPU was small in those intervals.
  The old first observing check was in reportProgress at materialization
  entry, 116.428 ms after cancellation. Unwinding through PathTempo,
  compiler temporaries and the planner to worker quiet took another
  2.365 ms. The session had already acquired the fence at 6.364 ms
  after entry. It finished the drain at 127.329 ms.
* The first modification (poll) cut late Stop notice time to 52–64 us.
  Directly targeting [spatial optimization](../path_tempo/src/Spatial.h)
  still left 4.69–5.14 ms before the first check. The final version also
  checks the initial jerk metrics and weight loops. The two targeted
  Stops then noticed cancellation after 21–42 us.
* Uninterrupted final trial 0 spent 44.767 ms in spatial optimization,
  28.659 ms refining groups and 16.670 ms in the callback, including
  12.923 ms in the per-piece proof region. These are nested in solve.
  The packet region took 0.729 ms. After compilation, verification spent
  78.658 ms checking normal packets and about 0.107 ms on the remaining
  route checks. A normal packet already has a cancellation point at entry.
  Interrupting this part can still cost most of a packet.

| Gentle Stop target | Baseline cancellation to quiet, ms | Final cancellation to first observation, us | Final observation to quiet, ms | Final cancellation to quiet, ms |
| --- | ---: | ---: | ---: | ---: |
| Ended | 0.029–0.086 | 19.6–183.8 | 0.016–0.019 | 0.035–0.202 |
| Late | 114.97–118.79 | 5.3–72.8 | 2.117–2.373 | 2.122–2.446 |
| Spatial | 85.74–89.57 | 21.2–42.2 | 2.875–3.066 | 2.917–3.087 |
| Verify | unmeasured | 1,302–1,348 | 0.469–0.561 | 1.818–1.864 |

Each range covers two observations of that interval. Final late Stop 0
published at 8.055 us, cancelled at 8.576 us and noticed at 13.866 us.
The planner left at 2.127 ms, and quiet followed at 2.131 ms. The executor
acknowledged stationary rest at 2.480 ms with no braking required. The
reader observed it at 2.725 ms. The controller matched and the driver
acquired the fence near 3.183 ms. Worker join ran from 3.190 to 4.388 ms.
Destroying the worker including the private job finished at 6.215 ms.
Drain finished at 8.790 ms, Stop became visible at 9.015 ms and manager
join finished at 12.501 ms. In the uninterrupted trial the session instead
collected a current result and spent about 1.32 ms in receipt including
adoption and capacity measurement. Resetting the job itself took 0.481 us.
No addition of independent maxima gives a latency bound.

### Cancellation contract

The [manager and host](../src/include/machine/MachineSessionManager.h)
validate authority and enqueue under their existing locks. On the host
thread [MachineSession](../src/include/machine/MachineSession.h) services
[controller demand](../src/ProgramExecutionController.cpp) before batch
eligibility. The [driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h)
and [WindowExecution](../src/WindowExecutionAccounting.cpp) process ordered
observations before classifying pending work and pumping publication.
The 64-step budget still yields for controls. The
[coordinator](../src/WindowPlanningCoordinator.cpp) signals cancellation
on abandonment, protection, errors or irrevocable Alternative selection.
Its worker sleeps on a semaphore between jobs. A single job exclusively
owns the speculative planner, transferred cache and pinned input until
the completion release/acquire or shutdown join. Peer loss can still
wait for that join. Closing a chain also preserves the private ID high
water marks. Hold alone never sets the flag.

[PathPlanningSettings](../path_tempo/include/path_tempo/Planner.h) now
accepts an optional synchronous checkpoint. NGC installs it only on
cancellable private compilers, including suffix probes. It calls the
existing atomic check, without invoking frontend progress callbacks.
The solver polls at groups of 64 pieces or trial windows in the measured
loops, including forward and reverse reachability, baseline transitions,
spatial setup and barrier assembly, proposal validation and overlapping
group refinement. It checks on repair rounds and before materialization.
NGC adds checks during timing input conversion, packet construction and
independent stop-tail verification. No numerical thresholds, search
ordering or acceptance criteria changed. Rebuild the C++ dependency
and its users together because the settings layout changed.

A checkpoint exception unwinds local candidates and correction caches.
Only the private cancellation type takes the cancellation path. Other
exceptions still trigger epoch protection. An obsolete result cannot
restore its cache or earn effects. An abandoned job is joined and discarded.
There is no partial plan transfer, extra publication authority or new path
to consume restart permission. The exact cursor, observed stationary rest,
acknowledged Run generation, admission and activation checks remain in force.
Individual station arrays, transition solves, some seed, sparse repair
and non-Spatial loops, curve operations, route splits, reference scans,
a packet proof, allocation and destruction can run between checks.
Thread scheduling and synchronous session work can still delay service.

The stage CSV follows 7.3 and 7.4 units. The last job is keyed by
stageEpoch and stageJob. Its stages field stores elapsed us, event and
cumulative worker CPU us separated by colons. The stage_ columns and
elapsed values use API entry as zero, or final job posting on uninterrupted
runs. The jobs field retains the 7.4 origin. noticeUs and unwindUs are
paired differences. Quiet precedes completion release. Joining and
disposing start samples were added for the final batch. Blank means
unobserved or inapplicable. The extra steady clock, thread CPU clock,
atomic flags and 32,768-record buffer perturb the stage trials. Wall
minus CPU time includes sampling effects. No scheduling delay is attributed
to a specific lock from those samples.

### Control and contention

The [control and refill CSV](atomic_planning_refill.csv) has 388 trials,
including 112 uninterrupted runs, 152 Simulation braking samples, 88
stationary samples, 32 peer samples and four missed overlaps. All ended
with zero live tickets. The 292 main trials used two repetitions of each
case. Base denotes the unmodified 7.4 sources. Poll and wake in this
batch include the first cancellation change. The 96 additional trials
numbered 100–123 and final stage runs include the spatial setup checks.
The main trials use the smaller 7.4 recorder without the stage clocks.
The first modified stage run overlapped the end of a preliminary pool
check during startup. All full suite runs were separate from benchmarking.

Each Simulation row below contains 20 natural overlaps, with matched
Hold and Stop targets on linear moving, gentle ended and late, Adaptive
initial and Rosette 30k moving above 0.4 in/s at 50x. Values run from API
entry through demand publication. Executor acknowledgement refers to the
target generation. All 20 worker publications per row preceded solve exit.

| Mode | Median us | Maximum us | Acknowledged before exit |
| --- | ---: | ---: | ---: |
| Legacy | 29,785 | 253,341 | 0 |
| Synchronous Shared | 31,663 | 256,470 | 0 |
| Base worker | 6.828 | 541.570 | 12 |
| Poll worker | 7.364 | 15.881 | 11 |
| Wake experiment | 7.279 | 15.610 | 11 |

The baseline maximum was a gentle late Stop queued at 1.002 us and
dispatched at 541.519 us. The two base late Stops took 121.71–121.92 ms
to quiesce after cancellation, versus 2.00–2.98 ms with poll. The largest
base tail was 156.98 ms during cleanup after ended Hold. On poll the
Rosette control ticks sampled 0.423–0.592 in/s before consumption.
Adaptive initial controls reached publication within 8.146 us on poll.
The ordinary-scheduler peer used the hardware-free executable. Poll moving
Hold 0 published at 6.843 us and forwarded at 58.150 us. Peer observation
first showed acceptance at 1.015 ms and rest at 68.910 ms. Frontend rest
followed at 69.241 ms and visible pause at 70.230 ms. The actual consumption
tick lies between forwarding and peer observation. These measurements do
not establish drive behavior.

The separate moving delay was 120 ms for obsolete and recovery. Synchronous
Shared missed all four obsolete requests. Workers caught all four per
variant on the alternative. Poll obsolete Stop 0 reached rest at 39.791 ms
and visible Stop at 63.920 ms. The cancellation interval included 63.378 ms
of residual work including sleep. Checks cannot interrupt that injection.
Recovery controls overlapped planning from S on the alternative at 1x
and at supply rest at 50x. Poll publication reached 18.145 and 7.494 us
respectively. The separate supply Hold trials explicitly renewed Run and
completed with 10 restart activations. These cases stay separate from the
natural comparisons.

| Outside-solve maximum publication, us | Linear 1x | Linear with reader | Rosette 100k 50x | 100k with reader |
| --- | ---: | ---: | ---: | ---: |
| Legacy | 62.118 | 38.584 | 343.243 | 327.142 |
| Synchronous Shared | 209.378 | 61.176 | 29.356 | 150.947 |
| Base worker | 106.743 | 18.014 | 8.496 | 125.288 |
| Poll worker | 284.160 | 135.097 | 13.476 | 111.091 |
| Wake experiment | 8.887 | 100.041 | 7.905 | 167.077 |

Each cell covers four moving requests. The longer workload used the
translated 100k prefix through at least 12 Shared commits. Legacy used
more than 15,000 ticks and is a separate reference. The yielding 100k
reader made 921,843–939,652 snapshot calls per poll trial. Poll 100k
busy Hold 0 took 66.526 us to enqueue and 111.011 us to dispatch. Linear
outside Hold 0 enqueued in 0.411 us but dispatched at 284.050 us. Both
admission and service deserve attention. The observations include scheduling,
snapshot copying and competition for locks. They cannot isolate mutex
wait time. Outside describes the instant of entry only.

### Result-ready experiment and decision

The [disposable patch](../tools/atomic_planning_wake.patch) gives the
program waiter a separate mutex, condition variable and one pending bit.
The host constructs this object before starting its thread and keeps it
alive through session destruction. Worker completion first releases done,
then sets the bit and signals without touching the job, session, executor
or host mutex. Host notifications also signal this waiter. A signal before
wait entry remains pending, repeated signals coalesce and the predicate
filters spurious wakes. A late signal for an already collected job can
cause a redundant pass. The waiter releases the host lock before waiting
and leaves the wake mutex before reacquiring the host lock. No reverse
lock dependency is needed for join. A signal only schedules service.
It cannot classify a result or bypass commands, ordered delivery, pause,
failure, or restart checks.

The ordinary servo-period and paused 16 ms timeouts remain for progress
without notifications, including peer loss. The experiment releases the
accelerated refill guard before either wait. Shared still allows ticks
while solving, waiting for admission, returning storage and draining.
The disposable peer tests exercised early and coalesced signals, a waiting
thread, paused peer loss and join with a private solve blocked until
cancellation. The main matrix includes Hold cleanup, Resume at supply rest
and normal teardown. The wake patch was excluded from the production build.

At 1x the two uninterrupted linear runs per Shared variant took 1.091–1.092 s
with 24 commits and no supply rests. At 50x the first two poll samples
took 353–372 ms and wake took 351–352 ms. To test that apparent difference
the [follow-up](../tools/atomic_planning_refill.py) rotated the order of
four children each round. Every follow-up had 12 solves, 11 commits,
11 supply rests and 10 restart activations. Time covers Run publication
through visible completion. Collection is quiet to receive.

| 24 trials per variant at 50x | Elapsed range, ms | Median elapsed, ms | Median recorded solves, ms | Median collection, us |
| --- | ---: | ---: | ---: | ---: |
| Base worker | 341.08–361.83 | 351.32 | 153 | 549.384 |
| Final synchronous Shared | 311.18–351.84 | 331.30 | 158 | — |
| Final poll worker | 340.75–362.08 | 351.13 | 151 | 605.205 |
| Final wake experiment | 331.40–362.32 | 351.29 | 151 | 6.272 |

Each worker group handed off 288 jobs. Median posting to start stayed
near 6 us. Wake won 6 of the first 8 elapsed comparisons and 8 of the
next 16. Median paired savings over all 24 were 0.613 ms. The last 16
alone gave 0.189 ms. The strong collection gain did not consistently
translate to throughput or fewer supply interruptions. The 10 ms
Simulation scheduler normally batches 500 ticks at 50x. Admission,
observation, demand and refill interact with those boundaries. Neither
the extra 200 us observer poll nor batching was subtracted. Preserve
the simpler polling path pending evidence that the extra synchronization
improves end-to-end service. Next, trace the delay from collection through
commit, admission, rest observation and the next advancing batch, with
particular attention to the approximately 20 ms median worker deficit
versus synchronous Shared.

### Resource cost and regressions

The [allocation probe](atomic_planning_cancellation_memory.csv) ran
separately on the final sources. At 50x three reset epochs in each mode
completed 2,104 blocks per epoch, with zero live tickets and zero tracked
live bytes after destruction. First linear peaks were 28,818,416 bytes
synchronous and 28,820,312 worker. Gentle peaks were 138,493,760 and
138,498,048 bytes. Peak RSS in the worker allocation trials reached
43,508 KiB linear and 171,992 KiB gentle. The instrumented slot including
the serial grew from 4,456 to 4,496 bytes, or 4,504 with wake. The
uninstrumented planner, driver, WindowExecution and host measured 4,264,
5,648, 3,776 and 18,304 bytes. Sizes nest. Whole-process glibc counts
exclude stacks, mappings, direct C allocation and allocator slack.
They do not isolate the worker's cost or prove a finite bound.

[Window pool tests](../src/PlanningWindowPoolTests.cpp) add Stop inside
real timing and a finite gate at the 256th checkpoint of a dense gentle
solve. Pending work stays pinned until release and exits without another
batch. Successful worker and synchronous runs compare normal and independent
tail polynomial origins, coefficients, degrees, IDs and durations, all
2,100 activation records and completion ownership. Both use the ordinary
route and endpoint verifiers. [PathTempo tests](../path_tempo/test/test.cpp)
throw during a dense Spatial solve before materialization and reuse the
planner without a callback. Existing gates still exercise both orderings
at B, stale success and failure, protected current failure, initial,
moving and recovery controls, Hold and explicit Resume, repeated epochs,
selected effects, teardown and terminal peer loss.

The [hardware-free RT checks](atomic_planning_cancellation_rt.csv)
used Linux 6.18.40-rt6-arch2-3-rt-lts with realtime active, isolated
CPUs 6–7 and 14–15, caller affinity 0–5,8–13, CPU 15 sibling 7,
FIFO limit 98, unlimited memlock, timer migration 0, workqueue mask
3f3f and performance governor. The uninstrumented peer verified CPU 15,
FIFO 98 and 30,168–30,172 KiB locked. Six connections covered 9,800 ticks,
zero misses or skips, maximum wake lateness 15.755 us, maximum execution
6.913 us and minimum slack 982.201 us. A separate deliberate delay caused
one miss and three skips. Tick 171 had −2,525,424 ns slack and safe output
on that tick. X stayed at 0.050345245441623436 through 30 later ticks.
The Faulted fence drained and shutdown acknowledged safety. These checks
cover the existing executor and policy. They do not measure worker latency
on RT hardware. No host policy changed and no physical executor ran.

### Reproduction

Use the modified NGC and PathTempo checkouts together. Run from the
repository root with a configured normal Linux Release build and fresh
build/refill75-* directories. The original Rosette SHA-256 was
d78be3345fc64e5572c47eda929904b012bbbe26e3ea59b459b45920e0f54464.
The [replay script](../tools/atomic_planning_replay75.sh) checks patch
applicability, uses the [copier](../tools/atomic_planning_source.py)
with private PathTempo trees, restores the two baseline revisions only
inside those copies and recreates the intermediate setup variant.
[Input preparation](../tools/atomic_planning_inputs.py) inserts G64 P0.127
and translates coordinates only in generated copies. Each diagnostic
uses its own run directory and the hardware-free IPC test executable.
The original first eight rotated comparisons and next sixteen used
separate output directories. The replay combines them in the same order.
The replay also includes the final join and disposal start samples on
earlier variants. The original CSV leaves those fields empty there.

~~~bash
cmake --build build -j8
bash tools/atomic_planning_replay75.sh
python3 tools/atomic_planning_refill_report.py docs/atomic_planning_refill.csv
~~~

The [runner](../tools/atomic_planning_latency.py) accepts an explicit
build root. The [reducer](../tools/atomic_planning_latency_report.py)
retains generation and ordering checks. The script writes refill.csv,
stages.csv, layout.csv and memory.csv under build/refill75-poll. Keep the
[7.4 raw data](atomic_planning_worker.csv) distinct. Check
[RT prerequisites](linux_build.md#shared-planning-windows-on-a-configured-rt-host)
again before running the two 7.4 configured commands with the appropriate
temporary host file. Use only the hardware-free peer. After the measurements
run the focused suite, then both complete permitted suites even if the first
fails. Compare the corresponding logs after removing elapsed seconds only.

~~~bash
ctest --test-dir build -R '^ngc_(window_pool|window_transport|production_executor|ipc_window|ipc_window_manager|ipc)_tests$' --output-on-failure --output-log /tmp/ngc75-focus.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc75-release1.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc75-release2.log
for i in 1 2; do
    diff -u <(sed -E 's/ +[0-9.]+ sec$//' /tmp/ngc74-release$i.log) \
            <(sed -E 's/ +[0-9.]+ sec$//' /tmp/ngc75-release$i.log)
done
~~~

### Verification and disposition

All six focused tests passed in 144.21 s. The two consecutive permitted
Release runs passed 19/21 in 165.23 and 165.59 s. Both logs matched their
7.4 counterparts after removing elapsed times. All IPC suites, ngc_tests
and all four PathTempo suites passed twice. The same first failures remain
in ngc_mesa_tests (following-error fixture) and ngc_physical_backend_tests
(rejected Huanyang startup Stop). Later cases in those executables remain
unverified. The physical executable test was excluded. Reducing the preserved
7.4 traces again produced the same CSV byte for byte.

**Phase 7.5 is complete for the Linux prototype.** Ship the two source
changes together if adopted. Legacy remains default, synchronous Shared
remains available, and the worker is opt-in for Simulation and the
hardware-free peer only. ABI 13, the failed-start cleanup, capacity and
traversal proofs, exact Finish count, outward rounding, E-stop, terminal
Unavailable and checked shutdown remain unchanged. There is no physical
Machine enablement, feed override, Windows validation or finite response
guarantee in this phase.

## Phase 7.6 · Accelerated Shared refill and scheduler coordination

**Keep the existing polling worker opt-in.** On the pinned Linux Release
build its median paired deficit was 20.41 ms in 24 rotated linear 50x
comparisons. The main difference was when a committed restart got an
advancing tick. Synchronous planning often kept an already awake scheduler
waiting at batch entry. The worker let that batch run while the solve was
private. It frequently finished publication several milliseconds before
the *next* batch. Reducing the wait for individual geometry messages did
not improve overall worker throughput. No production change follows from
these measurements.

### Where each participant can make progress

* [MachineSessionManager and MachineSessionHost](../src/include/machine/MachineSessionManager.h)
  serialize target, generation and command admission. The host mutex
  protects admission and the displayed state. The program thread takes a
  snapshot and notes batch eligibility under that mutex, then releases it
  for [session service](../src/include/machine/MachineSession.h).
  [ProgramExecutionController](../src/ProgramExecutionController.cpp)
  takes its own lock and services commands before the first backend work
  check. Even a deferred pass can publish demand. A racing command can
  still wait for the current step. Stop supersedes queued work.
* The geometry thread owns interpretation. It waits for space in the
  [64-entry owning channel](../src/include/machine/OwningSpscChannel.h)
  and for appropriate feedback at barriers. A pop can wake a blocked
  producer. Publishing a record normally does not signal the host's
  command condition variable. The
  [driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h)
  polls its input. A service pass drains backend observations and selected
  effects with presentation updates under the host lock. At most 64
  successful pump steps follow, with batch checks, a command check at
  supply rest and checks between steps. A zero-progress step ends this
  fill. The limit bounds neither service time nor solve time.
* The host yields after progress or batch deferral. On an ordinary
  zero-progress pass it releases the refill guard and waits up to one
  servo period for join, pause or commands. The paused path releases the
  refill request and polls at 16 ms for join, power change or commands.
  Its guard can survive until loop exit. External loss has no local wake.
  The separate reader drains the latest execution and timing mailboxes,
  caches under the snapshot mutex and normally sleeps up to 1 ms. The
  host overlays that cache and joins the reader for final drain.
  Window snapshots and ordered events have their own session consumer.
  The reader's latest Held observation alone cannot authorize recovery.
* [WindowExecution](../src/WindowExecutionAccounting.cpp) yields after
  calling [solve](../src/WindowPlanningCoordinator.cpp). A synchronous
  call includes search and collection inside the service pass. A worker
  call posts one job through a semaphore. The worker owns the private
  compiler and pinned geometry until its completion release or join.
  The host services commands and ordered traffic while pending. It cannot
  append or publish another candidate. On a later pass, after dispositions
  and ordered choices, acquire of readiness permits receipt, ID advancement,
  capacity and traversal measurement and classification. A moving result
  can already be obsolete at receipt. Classification has no motion authority.
* The session reserves, stages one indexed chunk per step and verifies
  both routes and associations at [commit](../src/PlanningWindowPool.cpp).
  A restart requires an exact stopped cursor, ordered supply rest,
  stationary matching window snapshot, settled obligations and current
  acknowledged Run. It explicitly yields again before commit to renew
  authorization. Only [executor activation](../src/ProductionExecutorWindows.cpp)
  consumes S. The [core](../src/ProductionExecutorCore.cpp) samples demand,
  converges, handles bounded ingress and checks admission before advancement.
  Missing admission at B selects the resident alternative through S.
  No residual time crosses rest. Hold requires operator Resume. Stop,
  protection, cancellation, return, Idle, the fence and terminal
  acknowledgement retain their independent progress requirements.
* [InProcessSimulationRuntime](../src/InProcessSimulationRuntime.cpp)
  sleeps for timed execution, service, E-stop work or shutdown on its
  scheduler condition variable. During timed execution the
  [pacer](../src/WindowsServoPacer.h) advances absolute deadlines, skipping
  missed periods. The scheduler reads the multiplier once per batch.
  Above 1x it yields at entry on m_nrtRefillActive or m_rollingSupplyActive,
  sets m_executorBatchActive and rechecks. The host sets the first flag
  for an eligible accelerated pass and releases it at guard destruction
  or before the ordinary sleep. The flag can cover an entire synchronous
  solve. It does not cover a private job across passes. These are atomic
  coordination checks, without a guaranteed handoff across successive passes.
* Each tick services E-stop and calls SimulationExecutor. A chunk crossing
  with ticks remaining sets m_executorRefillRequested, drops batch activity
  and yields for release or timed shutdown. Accelerated Legacy additionally
  waits for rolling supply. At this point the general NRT guard is absent
  from the wait predicate. A normal or paused host pass releases the
  opportunity. A crossing on the last tick simply ends the batch. Shared
  disables the Legacy rolling wait throughout. Holding the clock until
  private work finishes would obstruct genuine tick-dependent progress.
  None of these Simulation waits govern the physical servo.

### Matched execution and attribution

The [trials](atomic_planning_scheduler_trials.csv) use the verified
d3cd1d4 / 4bc4b55 pair. Time starts at the first Run publication and
ends on the diagnostic's visible status poll. It excludes the subsequent
join. The primary 50x rotation used one fresh process per cell, advancing
the starting variant each round. Baseline and input wake used the 7.5
latency probe. The longer fixture extends the same exact line increments
from 2,100 to 8,400. The brief 1x and longer comparisons have four rounds
each. Legacy is a reference with independent planning and no window fence.

| Workload | Baseline synchronous ms | Baseline worker ms | Input wake synchronous ms | Input wake worker ms | Legacy ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| Linear 50x, 24 rounds | 321.67 | 351.18 | 321.17 | 351.46 | 386.36 (4 separate runs) |
| Linear 1x | 1091.91 | 1091.51 | 1091.42 | 1091.07 | 1081.75 |
| Longer linear 50x | 1270.73 | 1341.51 | 1240.99 | 1341.07 | 1516.88 |

The difference of group medians is 29.51 ms on linear 50x. Within rounds
the median difference is 20.41 ms and the mean is 21.82 ms. The worker
was slower in all 24 pairs. Synchronous ranged from 300.71 to 351.55 ms,
worker from 340.85 to 352.31 ms. Median recorded solver totals were
158 and 148 ms. Each had 12 solves, 11 commits, 11 supply rests and
10 restart activations. The final moving attempt can become obsolete
while the last alternative completes the chain. Its shorter cancelled
lifetime helps explain the worker's lower recorded solve total. At 1x
all four Shared variants had 24 commits and zero supply rests. The long
50x runs had 45 solves, 44 commits, 44 rests and 43 restarts.

The [window timeline](atomic_planning_scheduler_windows.csv) and
[batch timeline](atomic_planning_scheduler_batches.csv) separate executor
timestamps from session receipt. For example, in trace10 round zero the
second synchronous solve ended at 59.510 ms. A scheduler wake at 60.078
preceded commit at 62.055 and activation at 62.060. The worker's second
solve ended at 61.947, receipt was at 62.179, commit at 64.533 and the
activating wake at 70.101. Motion advanced at 70.105. The worker had
already spent the preceding batch. This repeats with varying phase.
Across eight 10 ms trace pairs, 47 of 88 synchronous activations used
a batch that woke before commit, against zero of 88 worker activations.

Partition each 50x trace by the eleven **committed** searches. From Run
or the preceding first advancing tick, charge time to solve entry, then
solve entry to exit, exit to commit and commit to first advancing tick.
After the last first advancing tick charge everything to visible completion
to the final interval, including obsolete work and drain. This partitions
wall time exactly once. The following are means of paired worker minus
synchronous differences in the eight detailed rounds. The five components
sum to the elapsed difference before rounding.

| Prior motion or Run to solve | Solve | Exit to commit | Commit to motion | Final interval | Total |
| ---: | ---: | ---: | ---: | ---: | ---: |
| +2.64 ms | +0.41 ms | +7.06 ms | +31.71 ms | −7.47 ms | +34.34 ms |

The trace sample has a larger elapsed gap than the main rotation.
Individual timing also varies. Median worker quiet to receipt was 583 us.
Across the 88 successful windows per mode, median local commit verification
took 2.10 ms synchronous and 2.34 ms worker. The restart yield to the start
of commit verification took about 2–3 us. Median commit to admission was
27 us versus 5,185 us. Admission to measured motion took about 1 us here.
All those activations were on tick one. At 1x, a moving successor can be
admitted well before its activation. The two worker traces had a median
20.01 ms between admission and first measured motion. A first post-commit
tick is therefore an inadequate proxy for motion.

In these 50x traces the first ten windows reached S on tick 146 and the
last on tick 140. Each run crossed 44 chunks mid-batch. Ordered rest,
stationary window observation and first authorization followed S by
roughly 9 us each at the median. These are overlapping offsets from S.
The normal and alternative program time totaled 1.591733414 seconds,
including the cost of real supply stops. The worker ran 17,500 ticks,
15,911 ending Held. Synchronous median counts were 15,750 and 14,161.
Every difference here was in Held counts. The last moving tick can itself
end Held. At 1x the same program took 1.044271063 simulated seconds and
the detailed runs had 44 mid-batch crossings and four last-tick crossings.
The different 50x path duration is consistent with the selected stops.
Faster receipt after B cannot undo them.

### Perturbations and decision

The [scheduler summaries](atomic_planning_scheduler.csv) use a fixed
1 ms servo period, 50x multiplier and eight rotated pairs per scheduler
period. The diagnostic overrides the scheduler period before constructing
the runtime. A missed pacer period still advances the absolute deadline.
Every executed full batch retains its requested tick count.

| Period and ticks | Synchronous ms | Worker ms | Median skipped periods, synchronous / worker | Median cumulative commit to motion ms, synchronous / worker |
| --- | ---: | ---: | ---: | ---: |
| 10 ms, 500 | 316.51 | 351.91 | 0 / 0 | 23.88 / 57.22 |
| 5 ms, 250 | 291.35 | 291.33 | 14 / 0 | 4.32 / 4.89 |
| 2 ms, 100 | 284.76 | 286.88 | 69 / 1 | 0.09 / 0.09 |

The smaller periods narrow the gap but change the distribution of
work and missed periods. They are unsuitable as a configuration fix.
At 10 ms the median synchronous wake-to-batch total was 117.20 ms,
almost entirely concurrent with NRT work. The worker total was 0.005 ms.
Median pacer lateness per wake was 67 and 59 us respectively. Across
those runs three synchronous wakes missed a period and none did for the
worker. Mid-batch handoffs totaled a median 20.09 and 12.73 ms, including
the service they requested. Adding those intervals to solve or elapsed
time would double count them.

**Direct test of the guard.** In another 12 rotated triples at 10 ms,
a diagnostic switch allowed a batch to enter despite the NRT guard
while the synchronous search was in its initial or recovery solve.
It left moving search, mid-batch handoffs and all publication steps in
place. This isolated the effect of letting the clock run during search
without changing its frequency or moving work onto a worker. The same
binary without the switch provided both controls. An exploratory set
that overlapped a build was discarded and rerun idle.

| Mode | Median elapsed ms | Activating wake before commit | Median cumulative commit to motion ms |
| --- | ---: | ---: | ---: |
| Synchronous | 326.12 | 59 / 132 | 25.12 |
| Synchronous with diagnostic bypass | 351.82 | 8 / 132 | 61.54 |
| Worker | 341.32 | 14 / 132 | 46.89 |

Bypass was slower in every pair, median +29.84 ms. The mean paired
increase was 27.63 ms, including +35.55 ms in commit to motion and
offsetting savings elsewhere. All three modes retained the same route
counts and simulated time. This is evidence for the timing of batch
entry as the main cause. It also shows why a private solve must not
borrow the same apparent advantage by withholding executor ticks.
On a different workload those ticks can be needed for admission,
continued motion, Hold, Stop, return, recovery or shutdown.

**Prepared input wake.** The same triples recorded empty forward pops
and successful producer returns. In a typical run about 63 empty reads
led to sleep with a subsequent publication. The sum from the later of
sleep indication and first subsequent producer return to the next
eligible pass was about 65 ms in both modes. The input could be a
lifecycle message. The time until a complete planning input becomes
available is different. An eligible pass can also be delayed by a
batch. The producer timestamp follows publication and this estimate
excludes races with earlier pushes.

The [disposable patch](../tools/atomic_planning_input_wake.patch) armed
a one-shot notification for accelerated Shared Simulation after a
zero-progress pass that started with empty input. The host rechecked
the queue under its mutex. The producer exchanged the registration
after publication and paired notification with that mutex. Existing
command predicates and timeouts remained. Previously queued input
blocked by a job or barrier could not by itself repeatedly wake the
host. The [standalone check](../tools/atomic_planning_input_wake.cpp)
exercises early input, registration, spurious and redundant notifications,
cancellation and reuse with finite escape paths.

The worker won only 9 of 24 paired linear comparisons with this patch.
Median paired elapsed change was +0.094 ms, mean +0.926 ms. For the
longer fixture the paired median was −0.446 ms, mean +2.049 ms. In the
detailed worker traces the median count of idle wait sites rose from
286 to 3,033. Waking on individual lifecycle records repeatedly ran
service before the next useful slice. Time before the successful solves
remained about 100 ms in total. The signal adds synchronization and a
producer dependency on the host lock. Keep it disposable. The 7.5 result
wake and this input wake target different waits. Neither reliably
improved this workload.

### Observer cost and variability

A second comparison used the same diagnostic and 200 us polling loop
with only demand publication instrumented inside NGC. It removed the
per-tick probe along with job, service and planning marks. The four-way
rotation compared this light build to the detailed trace binary in each
mode. All 96 processes retained the same 12/11/11/10 solve, commit,
supply and restart counts.

| Series | Light synchronous / worker ms | Trace synchronous / worker ms | Median paired worker deficit, light / trace ms |
| --- | ---: | ---: | ---: |
| First 8 | 356.30 / 351.93 | 350.99 / 351.68 | 0.24 / 5.58 |
| Next 16 | 326.49 / 351.38 | 331.26 / 351.47 | 24.82 / 20.22 |

Across 24 rounds the median paired effect of adding tracing was −0.189 ms
synchronous and −0.036 ms worker. The means were −1.616 and +0.420 ms.
Individual pairs ranged from −40.66 to +41.07 ms synchronous and
−11.13 to +20.89 ms worker. These comparisons include noise and phase
changes. They cannot isolate a clock-read cost. The visible poll, status
copying and instrumentation of Run are common to both arms.

The first eight illustrate why the deficit is not a fixed worker cost.
Their synchronous traces spent a median 109.56 ms before the successful
solves and used a median 2.5 batches that woke before commit for activation.
The next sixteen spent 100.59 ms and used four. Worker totals before
solves also fell from 111.74 to 102.12 ms. The mean paired difference
in commit to motion rose from 4.39 to 24.41 ms. Faster preparation can
leave the worker waiting longer for the same deadline. The synchronous
case is particularly sensitive to whether the waiting batch starts
before or after commit. There was no attempt to assign changes in host
load, thread placement or CPU frequency to individual samples.

Across the original eight detailed pairs the medians for eligible NRT
service were 196.62 ms synchronous and 45.12 ms worker, including inline
search only for synchronous. Sleep indication to next eligible pass
totaled 113.92 and 302.94 ms respectively, overlapping private work.
The host reached 64 successful steps a median 30.5 and 27.5 times.
Final Idle publication, tick and fence drain in the worker traces were
at median offsets of 344.43, 350.09 and 350.77 ms. The ordinary reader
saw Idle at 350.91 ms. The two independent consumers can observe these
in either order. In the separate 1x runs with the post-commit tag the
median tag-sampling tick to first motion interval was about 20.02 ms
in both modes. All 148 detailed uninterrupted 50x runs across periods
and experiments agreed on simulated duration to nine decimal places.

### Control, recovery and resource observations

The unperturbed Simulation controls cover moving linear, Adaptive initial,
higher-speed 30k Rosette moving, gentle ended and gentle late search.
Each mode has 20 natural overlaps from two Hold and two Stop trials per
target. The 30 ms late target is an observer offset. These runs introduce
no solver delay. Each set included eight braking and twelve stationary
responses. Times below are medians except the last column.

| Mode | API to demand | API to visible Hold or Stop | Publications before solve exit | Gentle late Stop cancellation to quiet |
| --- | ---: | ---: | ---: | ---: |
| Synchronous | 29.586 ms | 117.871 ms | 0 / 20 | n/a |
| Worker | 6.763 us | 8.163 ms | 20 / 20 | 2.198 and 2.514 ms |
| Input wake worker | 6.863 us | 8.411 ms | 20 / 20 | 2.260 and 3.036 ms |

Queue delay, executor acknowledgement, first braking observation,
stationary acknowledgement, reader and controller observation, visible
status and join are separate trial columns. The initial Hold response
ends at pause. Cleanup can subsequently issue Stop. Operator response
is still sensitive to contention and scheduling. The largest input
wake worker publication delay in these overlaps was 714 us. With an
additional snapshot reader on linear and translated 100k Rosette,
baseline worker median publication outside solves rose from 7.179 to
44.109 us. The corresponding synchronous medians were 6.728 and
62.013 us. Snapshot counts depend on the observer loop.

The obsolete and recovery targets inject 120 ms into moving search.
Synchronous missed all four obsolete targets and completed. No latency
is assigned to those misses. The worker serviced all four while the
alternative was active. The delayed recovery trials reached private
recovery during Alternative at 1x and at supply rest at 50x. Median
worker publication over those eight requests was 6.508 us, synchronous
13.832 ms. The separate 50x supply target watches actual starvation.
The test peer's planning deferral callback is absent from Simulation.
Hold at supply required explicit Resume and a new Run before restart.
A poll could miss motion and observe completion first. All recorded
trials ended with zero live tickets. Completed Shared epochs had a
Completed fence and stopped ones had a Stopped fence.

On the hardware-free IPC peer, four natural moving requests per
baseline mode had median publication times of 14.315 ms synchronous and
8.767 us worker. All four worker publications preceded exit, including
a 628 us outlier. Outside-solve controls and the repeated peerworker
runs are included separately. IPC adds forwarding, peer and frontend
observations. The disposable input signal is inactive for Machine.

Median peak RSS for linear 50x was 36,124 KiB synchronous, 36,378 KiB
worker and 36,326 KiB input wake worker. For the longer line these
were 47,096, 47,098 and 47,276 KiB. The translated 100k snapshot trials
peaked at 238,048 KiB across those three modes. These are whole-process
high-water marks, affected by input copies, touched probe pages and
allocator behavior. Retained bytes are the coordinator's separate
accounting. The [7.5 allocation results](atomic_planning_cancellation_memory.csv)
still describe the unchanged production path. No new memory bound or
control deadline follows from these observations.

### Reproduction and reading the evidence

Run from the NGC root with a configured normal Release build, fresh
build/refill76 and the original Rosette SHA-256 from 7.5. The
[replay](../tools/atomic_planning_replay76.sh) checks patch applicability,
uses a private copy of PathTempo and restores the pinned sources only in
that copy. It reuses the 7.5 diagnostic, observer and control matrix.
The [input generator](../tools/atomic_planning_inputs.py) performs G64
insertion and translation in the isolated run directory. Run from the
same checkout with matching submodules, dependency headers, fixtures
and tools. The archives freeze the two source revisions, not the compiler
or system libraries. The replay builds the hardware-free peer once and
reuses it. No instrumentation is installed into the normal build.

~~~bash
cmake --build build -j8
bash tools/atomic_planning_replay76.sh
~~~

The [runner](../tools/atomic_planning_trials76.py) rotates order within
each comparison. The broader baseline and experimental control matrices
were run separately. The [probe generator](../tools/atomic_planning_timeline.py)
uses steady-clock timestamps and fixed arrays, with 131,072 records
for a detailed trace and 8,192 for the lighter latency traces. Raw files
remain under the private root. The [reducer](../tools/atomic_planning_report76.py)
checks overflow through the [latency reader](../tools/atomic_planning_latency_report.py),
which now also accepts a completed Legacy run with its absent fence.
It checks pairing, job order, completed motion counts and handoffs.
The probes allocate no growing servo log. Clocks, shared counters,
polling and snapshot copies can still perturb scheduling. Results are
Linux samples, without a timing guarantee.

* The five result files in build/refill76/evidence correspond to the
  checked-in atomic_planning_scheduler files. The [paired differences](atomic_planning_scheduler_pairs.csv)
  subtract the second named case from the first by round. A negative
  elapsed difference favors the first case. There is no pairing between
  independently run control matrices.
* In trials, base and base10 are the pinned latency builds. Trial10 and
  the poll-prefixed control rows here use the disposable input wake.
  The poll label comes from the worker-only option of the 7.5 runner.
  Trace, detail, guarded and bypass are detailed baseline, input wake,
  additional observation and diagnostic guard bypass respectively.
  The number denotes scheduler milliseconds. Light and repeat are the
  minimal and detailed observer comparison. Latelight and latetrace repeat
  that comparison in a second series. The remaining name fields
  identify fixture, mode, multiplier, target, action and round.
* Trial response timestamps are signed microseconds from control entry.
  Run-to-visible and the detailed timelines use first Run as origin.
  A blank means the event was absent or unobserved. A job without
  classification, stale result, or no-motion outcome is retained.
  Scope 1/2/3 means initial/moving/recovery. Classification 2 is
  candidate, 3 obsolete. Choice 1/2 is successor/alternative.
  Window generation is the restart Run generation supplied at reserve.
  The commit mark follows successful ingress push. Submit precedes it.
  NextTick is the first tick sampling the diagnostic post-push tag in
  the additional observation builds. A push racing that sample can
  already be eligible. Admit and activate are recorded inside executor
  service. Motion is the first observed positive program advance with
  nonzero endpoint speed for that ID on these fixtures.
* Batch and tick indices start at one. Crossings list ticks within the
  batch. The held count uses post-tick backend state. Program seconds
  sum executor observations. Guard and rolling are samples at wake,
  before the entry loop. Scheduler service time includes measured
  eligible passes through host lock reacquisition. Sleep and yield to
  next pass include scheduling, lock acquisition and intervening batch
  deferral. These are wall intervals, not thread CPU measurements.
  The detailed traces cover the linear cases. The other workloads use
  the lighter per-trial controls, solve totals and route observations.

### Regressions and host checks

[Window pool tests](../src/PlanningWindowPoolTests.cpp) now gate a real
worker after moving search. Repeated readiness checks give no publication
rights. An ordered Alternative can supersede even a quiet result. The
other ordering promotes a verified successor and selects its own
alternative. Both paths spend the correct physical IDs, require verified
rest for recovery and close cleanly. A four-tick accelerated batch test
submits the successor at the tick-two refill or after B on the exact
last tick. The NRT guard holds the next batch while the test observes
selection. No release is sent for the last tick. Tick six, both returns,
the selected event count, disposition drain, Stop fence and Legacy
handoff must progress. Deadlines provide escape paths, with no latency
acceptance thresholds.

Existing tests still cover the initial, moving and recovery control gates,
in-solve cancellation, complete successful polynomial and activation
comparisons, endpoint proofs, selected markers, repeated Simulation epochs,
protected failures, interrupted publication and terminal worker peer
loss. There is no new RT work, synchronization or storage in production.
Legacy remains default, synchronous Shared remains available and worker
selection remains limited to opt-in Simulation and the hardware-free peer.
ABI 13, exact Finish checks, slot and traversal bounds, outward rounding,
failed-start cleanup, Unavailable, E-stop and checked shutdown are unchanged.

The [configured checks](atomic_planning_scheduler_rt.csv) used
6.18.40-rt6-arch2-3-rt-lts with realtime active, isolated CPUs 6–7 and
14–15, caller affinity 0–5 and 8–13, CPU 15 sibling 7, FIFO limit 98,
unlimited memlock, timer migration 0, workqueue mask 3f3f and performance
governor. The hardware-free peer verified CPU 15, FIFO 98 and
30,168–30,172 KiB locked. Six connections covered 9,800 ticks with no
misses or skips. Maximum wake lateness was 16.528 us, maximum execution
9.157 us and minimum slack 978.036 us. The separate injected deadline
fault caused one miss and three skips. Tick 170 had −2,526,894 ns slack
and safe output on that tick. X remained at 0.050345245441623436 through
31 later ticks. The Faulted fence drained and shutdown acknowledged safety.
No physical executor ran and no host configuration changed.

After checking [host prerequisites](linux_build.md#shared-planning-windows-on-a-configured-rt-host),
use the temporary host file and CPU appropriate for that host. Run the
following checks with benchmarks idle. Run both complete suites regardless
of the first result.

~~~bash
host=$(mktemp --suffix=.toml)
printf '%s\n' '[runtime]' 'realtime_cpu = 15' 'realtime_priority = 98' 'lock_memory = true' > "$host"
./build/ngc_ipc_tests ./build/ngc_ipc_test_peer.exe --windows-realtime "$host"
./build/ngc_ipc_tests ./build/ngc_ipc_test_peer.exe --windows-deadline-fault "$host"
cmake --build build -j8
ctest --test-dir build -R '^ngc_(window_pool|window_transport|production_executor|ipc_window|ipc_window_manager|ipc)_tests$' --output-on-failure --output-log /tmp/ngc76-focus.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc76-release1.log
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc76-release2.log
for i in 1 2; do
    diff -u <(sed -E 's/ +[0-9.]+ sec$//' /tmp/ngc75-release$i.log) \
            <(sed -E 's/ +[0-9.]+ sec$//' /tmp/ngc76-release$i.log)
done
~~~

### Verification and disposition

All six focused tests passed in 144.32 s. Both consecutive permitted
Linux Release runs passed 19/21 in 164.99 and 165.06 s. Both logs matched
7.5 exactly after elapsed-time removal. The first failures remain the
Mesa HostMot2 following-error fixture and the rejected Huanyang startup
Stop response in the physical backend tests. Later cases in those
executables remain unverified. All IPC tests, ngc_tests and all four
PathTempo suites passed twice. The physical executable test was excluded.
The final observer comparison ran after both suites. The separate
notification harness passed. Across 612 trial rows the reducer found
no overflow or live tickets. Four missed overlaps are retained.

**Phase 7.6 is complete for this Linux investigation.** Keep the
production scheduler and worker unchanged. For the next investigation,
measure how long it takes to supply the next complete prepared slice
under channel backpressure, including geometry production, lifecycle
messages and verification before commit. Use a workload where moving
admission is feasible near B as well as these deliberately accelerated
runs. Test whether earlier useful supply can change the route or cross
a scheduler deadline without postponing a tick. Preserve the command
and ordered-service boundaries. The evidence does not support a new
default, physical Machine rollout, feed override, a Windows performance
claim or a physical safety conclusion.

## Phase 7.7 · Prepared supply and publication

### Experiment boundary

The private build used local NGC e206145 and PathTempo 4bc4b55 with Clang 22.1.8,
Ninja and Linux Release. [Replay](../tools/atomic_planning_replay77.sh)
uses a fresh build/supply77 directory. Pass a fresh directory name to
that script if retaining a prior run. Run from the root with the two
revisions available, matching dependencies, a built Release tree and the
original Rosette. The [fixture generator](../tools/atomic_planning_inputs.py)
checks the hash, inserts G64 P0.127 and translates the isolated copies.
All diagnostics use private inputs, stores and tool tables. Run the
benchmark separately from CTest.

~~~bash
bash tools/atomic_planning_replay77.sh
~~~

The [runner](../tools/atomic_planning_trials76.py) rotates separate
processes. Each detailed arm uses the same extended
[7.6 timeline](../tools/atomic_planning_supply77.py). The main arms
are trace10 shared and worker, input10 worker and proof10 worker. The
last two are [independent disposable changes](../tools/atomic_planning_variant77.py).
The 10 denotes the common 10 ms scheduler period. Playback multiplies
the number of 1 ms servo ticks. No change to limits, scheduler,
command budget, solver policy or pacing. No probe in production.
Each process polls visible status at 200 us intervals. The light build
keeps the demand and diagnostic observer. Repeat is another invocation
of trace. Base uses the 7.5 latency probe, including the unchanged
hardware-free peer for IPC controls. The stage and allocation probes
run separately. Their timings and storage are outside the primary trials.

The finite baseline worker sweep used 2,100 straight G20 moves, F180,
G64 P0.00001, two runs per rate. Supply rests were 2 and 0 at 2x,
7 and 7 at 3x, 10 each at 4x, 5x and 6x and 11 each at 8x and 10x.
I fixed 3x before testing variants. The same program at 1x checks
sustained continuation. At 50x a single batch can contain B and S.
The longer program has 8,400 moves of the same size.

### What can arrive and when

* The geometry producer interprets in order and prepares through an
  anchor, retaining the outgoing replacement. It collects referenced
  commands and first activations into immutable slices. An offer precedes
  message allocation. A return follows publication and any notification.
  A consumer can already have popped the record at return. Sequence
  validation timestamps consumption, before potential deferral. The
  source command high water includes read-ahead. The first command in
  a slice can already have an activation owner.
* The 64-entry owning queue releases the head after emplacement and the
  tail after moving and destroying the slot. A blocked producer waits on
  space or cancellation. The reverse channel carries barrier feedback.
  Cancellation notifies both directions. Neither Preview nor Simulation
  can look past a fence. The manager, host, program controller and
  snapshot service retain the lock and service order described in 7.6.
  In particular the host releases its lock for session work, reacquires
  it for presentation, checks commands between pump steps and releases
  the refill guard for the ordinary timed wait. The reader's latest
  sample cannot settle selected effects.
* The input experiment reuses the armed 7.6 notification only for
  accelerated Shared Simulation. It signals on non-lifecycle records
  or at least half occupancy. The host arms only after observing an
  empty queue at pass entry and rechecks under the command mutex.
  A racing earlier publication is observable in the predicate. A later
  signal takes that mutex after the queue operation. A short lifecycle
  burst can wait for the ordinary timeout. A full queue always qualifies.
  In particular a slice following 64 lifecycle records need never be
  published to trigger a wake. No record is combined or removed.
* WindowExecution can refuse input while a solve, upload, candidate,
  recovery, protection or teardown owns progress. After admission,
  activation still gates the next descendant. On each dirty attempt
  the coordinator reconstructs the selected moving or stopped remainder
  and later slices, including their command records. A nonempty open
  view needs at least twice the 350 timing-piece target. An ordered
  chain end permits a shorter view. The first linear search sees
  129, 257, 385, 513, 641 then 769 timing pieces at sequence 399.
  Sequence alone cannot identify a legal search after branch selection.
  The legal mark follows the actual size and end checks. It precedes
  job construction. The worker pins the cursor and works privately.
  The session consumes ordered observations before classification,
  including cancellation of an obsolete moving job. A quiet result
  still has no publication authority.
* History checks on append and after candidate construction include
  different live objects. Preflight measures capacity and traversal on
  compiler output. Reservation describes both ranges. Accounting stages
  associations, then indexed copies populate resident storage. A restart
  yields before commit for fresh stationary, ordered-rest and Run
  authorization. A matched generation remains necessary at activation.
  The core can consume the restart once. Hold never grants it.
* Commit requires all indices. It checks the actual resident packets,
  including both ranges, every independent tail, sizes, identity, marker
  order, unique IDs, PVA, dynamics, position, B, stationary endpoint and
  conservative traversal. Association validation joins the resident
  marker IDs, parameters, execution span IDs and chunk indices back to
  the original activation records, once per required input. The published
  handle transfers ownership through ingress. Return of a slot alone
  settles no selected effects. The final Idle observation and ordered
  fence drain remain separate.
* Across IPC the frontend validates associations on its owning plan.
  The peer has executable bytes and its own policy. It compares the
  exact absolute Finish count with consumed plus pending uploads, drains
  prior indexed packets, checks errors and authorization and performs the
  independent resident proof before submission. See
  [WindowPeerBridge](../src/WindowPeerBridge.cpp) and
  [PlanningWindowPool](../src/PlanningWindowPool.cpp). No private timing
  result can replace this check. The IPC controls measure forwarding
  and peer observations. Local Simulation commit timings cannot be
  assigned to peer Finish.
* The proof experiment confines a different temporary representation
  to resident verification. The scalar axis velocity, acceleration and
  jerk extrema use initializer lists for polynomial values and stationary
  coefficients. Both endpoint evaluations remain. For an exactly zero
  stationary polynomial the existing root routine returns an empty set.
  The experiment obtains that result before allocating its vector.
  All other cases use the same normalization, root isolation, tolerance
  and evaluation order. There is no near-zero shortcut. The compiler
  and private planner retain the original helper. No proof, traversal
  or seam test moves across an ownership boundary.

### Reading the evidence

[Trials](atomic_planning_supply_trials.csv) include all 716 original
processes, including missed overlaps. The [scheduler totals](atomic_planning_supply_scheduler.csv),
[batches](atomic_planning_supply_batches.csv), [windows](atomic_planning_supply_windows.csv)
and [slices](atomic_planning_supply_slices.csv) cover the 256 detailed
complete runs. [Pairs](atomic_planning_supply_pairs.csv) subtract the
second arm from the first in the same rotation. The detailed clock
origin is the first Run demand. Control columns in trials use API entry.
All Us fields denote microseconds. Clocks measure wall time, including
descheduling. The 262,144-record detail buffer never overflowed.
The [reducer](../tools/atomic_planning_report77.py) checks every offered
sequence against return and consumption in complete traces. It joins
by case, epoch, sequence and job ordinal. The candidate ID can repeat
after cancellation. Window IDs identify committed routes. The slice
table keeps kind 0 for a slice and 2 for chain end. Each row counts
lifecycle records since the previous row.

For each irreversible moving choice, pollUs is the start of the actual
ingress check. A Ready successor suppresses later polls. For a win use
the poll that admitted it, for a loss use the final poll on the B tick.
This is a conservative opportunity timestamp, just before the acquire.
The choice itself is authoritative. For moving jobs, predecessorPollUs
minus each milestone is its signed margin. Positive means earlier.
Admission follows the poll, so admitMarginUs can be negative on a win.
No completion time is extrapolated for a cancelled search. A blank
commit is a missing milestone. Choice 1 enters the successor and 2
takes the alternative. Classification 2 is a private candidate and
3 is obsolete. A choice without a moving solve remains on the predecessor
row. NRT observation times are separate from executor timestamps.

### Route selection and elapsed time

Median Run to visible completion in ms. There were 24 rotations of
the four detailed arms at 3x and 50x and four at 1x and on long.
Legacy has four reference runs per workload. It uses different planning
and the lighter base probe.

| Workload | Legacy | Synchronous | Worker | Input | Proof |
| --- | ---: | ---: | ---: | ---: | ---: |
| Linear 1x | 1080.70 | 1091.58 | 1091.38 | 1091.48 | 1091.21 |
| Linear 3x | 501.69 | 481.56 | 581.40 | 581.21 | 581.10 |
| Linear 50x | 396.40 | 341.09 | 351.82 | 351.44 | 351.53 |
| Long 50x | 1586.73 | 1241.15 | 1351.14 | 1356.22 | 1356.63 |

At 1x all detailed arms committed 24 windows without a supply rest.
At 3x the median paired worker deficit was 99.60 ms. The route itself
changed. Synchronous and worker median simulated program times were
1.3325 and 1.4585 s, respectively, with 144 and 286 held ticks out
of 1,440 and 1,740 total ticks. The worker's median 254 ms of private
solve time was below the synchronous 281 ms. Adding either duration
to simulated motion or producer blocking would double count overlap.

| 3x arm | Successors | Alternatives | No moving solve at B | Obsolete moving solves | Median supply rests per run |
| --- | ---: | ---: | ---: | ---: | ---: |
| Synchronous | 321 | 115 | 22 | 93 | 5 |
| Worker | 167 | 169 | 0 | 169 | 7 |
| Input | 168 | 168 | 0 | 168 | 7 |
| Proof | 168 | 168 | 0 | 168 | 7 |

The denominators vary because a successful continuation changes the
next cursor. Every committed window in the detailed completions
activated and reached real motion. There was no observed declined
commit in these runs. All 169 baseline worker losses requested
cancellation and produced no motion from that job. In 167 the
solver exit was later than the poll. On wins the median worker margins
at slice return, legal search, solver exit, receipt and commit were
+17.411, +16.472, +3.298, +2.756 and +0.032 ms. On losses they were
+8.041, +7.482, −1.146 and −2.141 ms through receipt. These exits
include cancellation. The synchronous obsolete searches even had a
median +0.106 ms at solver exit, still without a usable commit.
The session must process the ordered decision before classification.
Observing the decision took a median 1.011 ms for the worker. Its
stationary event reached ordered observation in 0.490 ms. Neither
delay extends the executor deadline.

### Supply and verification costs

The linear program delivered 4,276 records including 4,206 lifecycle
records and 66 slices. Between ordinary adjacent slices there were
64 lifecycle records. The first slice had 71 before it and the last
39. At 3x the worker hit a full queue a median 23 times, predominantly
on the slice itself. The geometry calls took 54.62 ms. Of 387.67 ms
blocked for space, 229.80 ms coincided with solving. Just 5.58 ms of
geometry calls overlapped solves. There were 88 view reconstructions,
66 below threshold without starting a solve, taking 11.04 ms across
all loads. The 66 append scans including bookkeeping took 2.95 ms,
candidate history checks 1.03 ms and preflight traversal 0.54 ms.
The median delay from legal search to solver entry was
11 us. Worker quiet to receipt took 797 us.

Coalescing reduced median return-to-consumption time on the records
used by legal searches from 766 to 8 us at 3x and 661 to 7 us at 50x.
This is a signed observation gap, including end records and reuse
of a cursor. At 3x the open input reached legal search earlier on
losses, with +8.544 ms median margin. Solver exit still had −1.154 ms.
The host recorded 537.5 versus 492 sleep sites and 190.5 versus 136
empty reads. Median 64-step budget exhaustions fell from 32 to 23.
At 50x sleep sites rose from 286 to 335 and budget exhaustions fell
from 25.5 to 12. Neither traffic pattern justifies relaxing the
command checks. The empty-read estimate fell from 73.36 to 61.52 ms.
The producer often had only a lifecycle record at that point.

For 50x worker runs, 44 indexed copies transferred 4,329,952 bytes
in a median 159 us total. Reservation to association staging took
14.1 us and staging itself 4.5 us total. Restart yield to verification
took 2.8 us per restart. Across eleven local commits, median total
verification was 24.64 ms. Of that, normal packet verification took
23.19 ms, independent stop verification 80 us, position verification
297 us, marker and normal ID and seam work 489 us, resident traversal
348 us and final association checks through descriptor assignment
11 us. Ingress push through the commit mark took 0.49 us in total.
These are nested or partial intervals with independent medians.
Remaining work includes structural validation, tail IDs, descriptor
endpoints and container destruction. The allocation experiment lowered
normal verification to 20.85 ms and overall verification to 22.28 ms.
Median per-run cost divided by commit count fell from 2.24 to 2.03 ms
at 50x and from 2.28 to 2.07 ms at 3x. The change left position tests
and the outward-rounded traversal untouched.

### Getting motion into an earlier batch

All 96 primary 50x runs selected 11 alternatives, reached 11 supply
rests and made ten restarts. At 240 of the 264 baseline worker choices
there was no moving solve. The remaining 24 had negative solver-exit
margins and became obsolete. The worker used a median 17,500 ticks,
15,911 held, for 1.5917 s of simulated program time. The long arms
had 44 supply rests and 43 restarts. No measured change let a moving
successor through at 50x.

| 50x arm | Before successful solves ms | Successful solves ms | Exit to commit ms | Commit to motion ms |
| --- | ---: | ---: | ---: | ---: |
| Synchronous | 107.23 | 151.60 | 27.95 | 28.31 |
| Worker | 113.18 | 151.62 | 32.17 | 43.63 |
| Input | 102.86 | 152.16 | 32.27 | 51.36 |
| Proof | 108.53 | 151.09 | 30.00 | 51.62 |

Each row summarizes disjoint wall intervals with separate medians.
Before includes the time since prior motion or Run, including obsolete
work. Final motion to visible completion is separate. The baseline
worker's median Idle publication, executor tick and fence drain were
344.71, 350.09 and 350.81 ms from Run. Its paired deficit against
synchronous was 14.89 ms. Both variants beat the baseline worker in
15 of 24 pairs, median changes −0.73 and −0.67 ms, with ranges
−21.11 to +10.24 and −20.56 to +21.25 ms respectively. At 3x the
paired changes were −0.10 and −0.23 ms. On long both won two of four.
The eight paired detailed-minus-light observer comparisons per mode
gave median worker changes +0.32 ms at 3x and −0.57 ms at 50x.
Synchronous changes were +9.91 and −9.81 ms. Observation and phase
variation can move a whole batch. The measurements cannot resolve a
portable sub-millisecond throughput effect.

For [matched restarts](atomic_planning_supply_restarts.csv) I joined
by rotation and recovery input sequence. I subtracted the predecessor
S batch from the first advancing batch to exclude phase shifts inherited
from earlier decisions. In the baseline 230 of 240 restarts took three
batches, nine took four and one took two. Input was earlier 13 times,
equal 224 and later three. Proof was earlier 12 times, equal 225 and
later three. Thus a small saving sometimes coincided with crossing a
batch boundary. Most of the time it increased the wait until motion.

### Controls, recovery and storage

The original matrix has 328 throughput rows, 211 braking responses,
145 stationary responses, 24 peer responses and eight missed overlaps.
All closed with zero live tickets. All misses were synchronous
obsolete-work targets, four base and four detailed. The trial reached
completion without issuing a request. There was no rejected API request,
timeout, truncated trace or unpaired worker handoff.

The following medians are API entry to demand publication in us.
Each cell uses two Hold and two Stop processes. Moving linear, gentle
ended and late, Adaptive initial and Rosette relief gave 20 natural
overlaps per detailed arm. Every worker arm published before solve exit
in 20/20, compared with 0/20 synchronous. Across the 20, median
publication took 7.354 us worker, 6.673 us input, 6.958 us proof and
30.063 ms synchronous.

| Target | Synchronous | Worker | Input | Proof |
| --- | ---: | ---: | ---: | ---: |
| Linear moving 1x | 13960 | 7.99 | 7.51 | 6.60 |
| Adaptive initial 50x | 30063 | 6.67 | 7.41 | 6.89 |
| Rosette 30k F3600 relief 50x | 18657 | 8.61 | 5.16 | 7.85 |
| Translated 100k outside search 50x | 6.98 | 8.96 | 7.34 | 8.81 |
| Same with continuous snapshot reader | 77.74 | 79.23 | 98.54 | 78.54 |

Demand does not establish rest. In the moving linear worker sample
the medians from entry to the control tick, rest, match and visible
response were 6.40, 76.51, 77.13 and 77.97 ms. With gentle late Stop
the two worker cancellations took 2.722 and 2.475 ms to quiet, input
2.589 and 2.309 ms, proof 2.809 and 2.617 ms. The separate intrusive
stage probe measured late Stop cancellation to quiet at 2.428 and
2.125 ms. Detection took 1 and 80 us, with most time in unwind.
The fence drained at 14.70 and 8.36 ms from API entry. Join finished
at 17.68 and 11.31 ms. Cancellation during route verification instead
took 1.37 and 1.28 ms just to detect. No wall-time guarantee follows.

The obsolete and recovery probes deliberately delayed moving work by
120 ms. Baseline worker median publication was 6.82 us on obsolete work,
6.55 us during recovery on the way to S at 1x and 7.10 us during
recovery at S at 50x. One input 1x recovery request already saw supply
rest. The Simulation supply target observes natural supply at 50x.
The distinct hardware-free peer starvation hook withheld planning after
commit. All four peer Holds resumed explicitly under renewed Run and
observed one restart. All four Stops observed none. In the ordinary
peer moving controls, the worker medians from API entry were 8.47 us
to publication, 111 us to forwarding, 0.97 ms to peer acknowledgement
observation and 48.85 ms to peer rest observation. The synchronous
figures were 14.41, 14.43, 15.04 and 120.67 ms. Peer snapshots timestamp observation. The exact executor tick can be earlier.

The [allocation probe](atomic_planning_supply_memory.csv) ran three
50x reset epochs per process with a return to origin. All twelve
completed 2,104 blocks. Worker tracked peak live bytes were 28,910,080
linear and 139,594,064 gentle. Synchronous peaks were 28,907,728 and
139,623,504. All four returned to zero tracked bytes after destruction.
This probe covers the unchanged modes. It cannot attribute allocations
to a particular proof or count thread stacks, direct C allocations or
allocator slack. The detailed 50x worker, input and proof processes
had median peak RSS of 39,220, 39,216 and 39,104 KiB. RSS includes
touched trace pages. Neither series establishes a fixed memory bound.

### Regression and host checks

The [standalone checks](../tools/atomic_planning_check77.cpp) passed.
Eight rounds exercise the private producer through half occupancy,
full rejection, ordered drain, wraparound and independent notification
for fences, pause, end and failure. The 7.6 signal harness checks
publication before registration, wait entry, redundant signals and
cancellation. The proof check compares all three scalar extrema with
the original implementation over 7,776 coefficient vectors, including
both signs of zero, small nonzero terms and internal roots. The private
proof build passed ngc_window_pool_tests. Existing tests retain the
route, cursor, activation, marker order, delayed worker, forced B
selection, exact batch-end and mid-batch crossings, Hold, Stop, fault,
repeated epoch, failed start, peer loss and teardown checks. The pool
suite exercises corrupt resident packets, seams, associations, counts
and traversal limits. The timing runs rely on those deterministic
oracles for endpoint and marker identity. No timing threshold was added.

The configured [RT results](atomic_planning_supply_rt.csv) used
6.18.40-rt6-arch2-3-rt-lts, realtime active, isolated 6–7 and 14–15,
CPU 15 paired with 7, caller affinity 0–5 and 8–13, FIFO limit 98,
unlimited memlock, performance governor, timer migration 0 and workqueue
mask 3f3f. Six hardware-free connections confirmed FIFO 98 on CPU 15
and 30,168–30,172 KiB locked. Over 9,800 ticks there were no misses
or skips. Maximum wake lateness was 17.612 us, maximum execution
7.795 us and minimum slack 977.508 us. The separate deliberate fault
had one miss and three skips, −2,525,452 ns slack at tick 170, safe
output on tick 170 and unchanged X 0.050345245441623436 for 31 later
ticks. The Faulted fence drained and shutdown acknowledged safety.
Use the 7.6 host and suite commands above with ngc77 log names after
rechecking [prerequisites](linux_build.md#shared-planning-windows-on-a-configured-rt-host).
Compare with ngc76, stripping only elapsed seconds.

The production Release build was current. With benchmarks idle, all
six focused tests passed in 144.54 s. Both consecutive permitted suites
passed 19/21 in 164.93 and 165.29 s. Both normalized logs matched the
corresponding 7.6 logs exactly. ngc_tests, all IPC and all PathTempo
suites passed twice. The existing first failures were the Mesa HostMot2
following-error fixture and the Huanyang rejected startup Stop response.
Later cases in those two executables remain unverified. The physical
executable test was excluded. No physical backend ran and no host
configuration changed.

### Confirmation and decision

After both suites I repeated 24 rotations at 50x with proof, input
and baseline worker in reverse order and no synchronous arm. The
[confirmation](atomic_planning_supply_confirmation.csv) kept all 72
trials, each with 11 commits, 11 supply rests, ten advancing restarts,
a completed fence and zero tickets. There was no overflow. Input
reached an earlier batch 8 times, the same batch 227 times and a
later batch 5 times. Proof gave 4, 230 and 6 respectively. Median
paired elapsed changes were +0.041 ms input and −0.382 ms proof.
Mean changes were −1.640 and +0.036 ms. This weaker result leaves a
possible small benefit from input notification, with extra waits,
synchronization and a dependency on the host mutex. The reduced
proof cost did not consistently move restarts forward.

**Phase 7.7 is complete for this Linux investigation. Keep production
unchanged.** Both changes improved their local measurements. Neither
materially changed moving selection at 3x or reliably improved visible
completion at 50x. Leave the experiments independent and disposable.
Legacy stays default, synchronous Shared stays available and the worker
remains opt-in for Simulation and the hardware-free test peer only.
No change to PathTempo, pacing, ABI 13, the failed-start fix, physical
selection or feed override. These results establish no physical timing
or safety property.

Next, profile successful and cancelled private moving searches at 3x
by exact starting cursor and available timing pieces. Compare time
spent searching for a feasible boundary and proving the alternative
with time spent materializing the winning route. Start with the lost
opportunities that already had complete input several milliseconds
before B. Preserve the proof gates and command service, and measure
the route before interpreting elapsed time. A cancelled search's
observed exit cannot predict how long a successful one would need.

## Phase 7.8 · Representative G-code and recovery correctness

**All 48 instrumented Simulation trials completed with the expected logical
command and block sequences.** The [30 baseline trials](atomic_planning_validation_baseline.csv)
exposed a Legacy block-order discrepancy on all ten inputs. The
[48 validation trials](atomic_planning_validation.csv) include the correction
described below. Both sets include the full 1.2M Rosette in all three modes.
These are complete runs, including the deliberately shortened 1002 fixture.
Only the controls and that fixture ran at 1x and 3x.

### What changed

At 632edf0 the endpoints and block counts agreed but the Legacy completion
order differed from both Shared paths. For example, on the 1002 section,
all three completed 2,253 blocks. The rolling hash of the completed execution
IDs was 17779926407321122520 for Legacy and 13789848111332574114 for both
Shared paths. Those hashes located a discrepancy. The independent comparison
below checks each record.

The [reduction trials](atomic_planning_validation_reductions.csv) isolate
this without G64, recovery or a tool change. In fresh private directories
use the same configuration and starting tool table, put only `(unused)`
in each private autoload file, and run `probe test.nc 50 legacy` with
the following five lines. Repeat with the corrected build and with
`probe test.nc 50 shared`.

~~~text
G20 G90
G1 F60 X0.01
G91
G1 X0.01
M30
~~~

Both moves finished at the expected final X of 0.02 inches. Enumerating
the five IDs' permutations against the recorded 64-bit order hash gave
2, 4, 1, 3, 5 before the fix. Motion blocks overtook modal blocks.
Both corrected paths gave 1, 2, 3, 4, 5 and passed the direct sequence
comparison. The CAM regression also compares the actual ID vectors.

[PresentationTracker](../src/PresentationTracker.cpp) previously associated
Legacy block returns with the packet carrying the activation. An unassociated
closure could wait until final cleanup while a later motion block completed.
Conversely, retiring the activation packet can precede the last geometry of a
command. A nested return and a packet retirement are different events.

[MachineSession](../src/include/machine/MachineSession.h) now uses the same
ordered lifecycle queue for both paths. [The prepared driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h)
records the logical completion watermark for each published Legacy item.
An individual item carries its command ID. A continuous packet carries
the compiler's existing normal-route coverage, including zero where no
command finishes. Check the count before publication and match retirement
by epoch and chunk. During Legacy abandonment even unexecuted items can
retire, so those retirements earn no new completion credit. Clear ordered
tracking at epoch exit while preserving earned flags. Window selection,
verification, the execution core and IPC are unchanged.

The earlier 632edf0 fix is still needed. A junction blend can activate the
outgoing source while the next retained primitive section still needs its
command record. Passing the stop geometry's records to geometryForPieces
prevents a second activation in the stationary remainder. Interior splits
transfer endpoint completion to the right side. A whole incoming piece
keeps its endpoint effects. Keep activation, logical completion and storage
return separate.

### Evidence and limits of the comparison

The [private copier](../tools/atomic_planning_oracle.py) adds
[bounded NRT observations](../tools/ValidationProbe.h) to current sources.
Each log fails on overflow at 1,500,000 records. The producer independently
tracks interpreter entry and return by execution ID, checks stack nesting,
and counts the nonempty logical commands before geometry partition or timing.
For each command it expects the innermost active block. For each return
it records the number of commands issued so far. A separate session log
observes presentation at actual Legacy acceptance or marker crossing and
selected Shared activation, including Legacy items during Shared epochs.
Publication supplies the ID association only. Neither private solves nor
unentered alternatives contribute hits.

After join, compare every activation ID and owning block in order. Require
strictly increasing completion watermarks bounded by actual activations,
every return in interpreter order at or after its required watermark,
and final coverage equal to the issued count. Compare end positions across
modes within 1e-8, block counts and order hashes, expected M0 responses,
zero final velocity, acceleration and queue, entered versus completed
window packets, zero live tickets and Completed fences where applicable.
Legacy has no window fence. The all-program oracle checks logical timing
against selected coverage. It does not independently recompute a continuous
time law or the physical location of every CAM marker.

[Window pool tests](../src/PlanningWindowPoolTests.cpp) add two stronger
checks at specific boundaries.

* camRecovery takes the tracked 1002 final operation through a private
  tool-change fixture, one visible M0, explicit Resume, two synthetic
  probes, calibration, motion and final Idle. Give the synchronous producer
  time to finish the first successors without advancing the simulated
  clock. In one run continue through decision 15. In the other, after
  commit 15 withhold service for ten simulated seconds, then drain without
  pumping. Exactly 14 successors preceded the first supply rest. N84270
  must already be active at stationary S and absent from completed blocks.
  Recovery must finish it exactly once. Require 2,221 window markers,
  settled tickets and fence, and compare all 2,253 block IDs with the
  continuation and Legacy runs. The Legacy control must let an unpublished
  rolling continuation refill. Advancing it blindly in the manual harness
  reproduced PLAN_UNDERRUN_FAULT. The harness now waits only while the
  producer can progress and allows ticks for pending publication.
* mixedRecovery derives first owning stations from the unsplit prepared
  path. For each selected hit it evaluates the emitted polynomial at the
  indexed marker and checks the position within 1e-6 machine units on this
  fixture. The path includes a repeated position, arc, junction blends,
  mixed feeds and a cluster spline. Both uninterrupted and withheld
  delivery runs must match the ordered source IDs. The geometric check
  supplements the existing exact marker identity, execution span and
  parameter comparison. No production tolerance changed.

### Simulation inputs and results

Linux x86-64 Release used Clang 22.1.8, Ninja, CMake 4.4.1, NGC 632edf0
plus the working changes and PathTempo 4bc4b55. The
[manifest](atomic_planning_validation.sha256) covers the private inputs,
autoload files, starting tool table and machine configuration. Every
trial used a separate process and directory, fresh copies of tool_table.txt
and machine.toml, no imported parameter store and no Machine executor.
The [probe](../tools/atomic_planning_validation.cpp) selects velocity-targeted
banded fairness and spatial boundary acceleration. Servo and scheduler
periods were 1 and 10 ms, lookahead 5 s, rapid speed 3.33 in/s, path
acceleration 10 in/s² and path jerk 500 in/s³. XYZ soft limits remained
[-14, 13.75], [0, 33.25] and [-8.5, 0.001] inches.

* 1001 is the T13 contour with G64 P0.005 and G43 Z2.2. 1002_3d is the
  T7 flow program with G64 P0.001 and G43 Z2.6. Use G10 L2 P1 Z-5 after
  N15 G20 and G49 before the final G53 G0 Z0 at N1270 and N88265
  respectively. These changes are confined to the private copies. Keep
  feeds, cuts, tool changes and probing. For section retain N45, N50 and
  N77140, dropping N55 up to but excluding N77140. No separate 1001_3d
  input was available.
* Two separate 50x Legacy controls used the normal autoload copies.
  The original 1001 failed Z proof at execution span 54 with upper
  bound 0.42181167. With only the offset it failed at execution span
  2337 with upper bound 1.40910283. The upper limit is 0.001. Both
  rejections are retained in the reduction CSV, outside the successful
  matrix. The completion oracle is false on these deliberately unfinished
  runs. Cancelling tool length compensation with G49 before N1270 in
  the translated fixture allowed completion.
* [The existing generator](../tools/atomic_planning_inputs.py) inserts
  the same G54 Z offset for Adaptive and G49 before N8265 for Adaptive
  and N25880 for Pockets. Rosette input SHA-256 was
  d78be3345fc64e5572c47eda929904b012bbbe26e3ea59b459b45920e0f54464.
  Insert G64 P0.127 and translate Y by +75 mm and Z by -10 mm. Use
  F3600, with G0 Z-5 and M30 appended to the 30k and 100k prefixes.
  The straight and gentle controls have 2,100 moves apiece.
* Each CAM run, including section, issued one Resume after observing
  Paused. The other fixtures issued none. No manual Hold or Stop, injected
  delay or forced selection is included in either CSV. The 21 automatic
  M0 acknowledgements in the validation set are separate from 1,038
  automatic restart activations under acknowledged Run.

At 50x the triplets below give moving successors / supply rests / restart
activations. Counts are observations. Hits include standalone commands.
XYZ is in inches, rounded here. ABC ended at zero.

| Input | Hits | Blocks | Final XYZ | Shared | Worker |
| --- | ---: | ---: | --- | --- | --- |
| 1001 | 256 | 270 | 1.1129, 9.0345, 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| 1002_3d | 17,647 | 17,670 | 2.3116, 9.1742, 0 | 180 / 2 / 2 | 180 / 2 / 2 |
| Section | 2,236 | 2,253 | 2.3116, 9.1742, 0 | 16 / 2 / 2 | 16 / 2 / 2 |
| Adaptive | 1,655 | 1,669 | 1.2522, 9.1614, 0 | 13 / 0 / 0 | 13 / 0 / 0 |
| Pockets | 5,178 | 5,192 | 0.599, 4.2152, 0 | 21 / 0 / 0 | 21 / 0 / 0 |
| Rosette 30k | 30,004 | 30,008 | 0.349846, 3.083551, -0.196850 | 22 / 0 / 0 | 22 / 0 / 0 |
| Rosette 100k | 100,004 | 100,008 | -0.356543, 3.534028, -0.196850 | 53 / 20 / 20 | 63 / 11 / 11 |
| Rosette 1.2M | 1,200,004 | 1,200,008 | 2.362205, 2.952756, -0.196850 | 137 / 467 / 467 | 107 / 496 / 496 |
| Linear | 2,100 | 2,103 | 0.21, 0, 0 | 0 / 11 / 10 | 0 / 11 / 10 |
| Gentle | 2,100 | 2,103 | 0.208460, 0.021969, 0 | 0 / 0 / 0 | 0 / 0 / 0 |

At both 1x and 3x the section had 18 moving successors and no rests in
either Shared mode. Gentle remained terminal. Linear had 23 successors
and no rests at 1x. At 3x it recorded 10 / 6 / 6 synchronously and
1 / 10 / 10 with the worker. At 50x its last supply rest exhausted the
chain, so each mode needed only ten restarts. Across all 48 validation
trials there were 1,040 supply rests, 54 obsolete candidates and no
rejections or revocations. The baseline full Rosette chose 430 and 463
alternatives, respectively. The two runs per mode demonstrate why route
counts are unsuitable acceptance thresholds.

CSV wall and observed both measure seconds to observed terminal status,
excluding join. Executed is the Simulation program clock in seconds.
For full Rosette the validation wall times in Legacy, Shared and worker
order were 182.03, 136.90 and 136.90 s. The corresponding simulated times
were 4735.70, 4797.67 and 4801.38 s. Status polling was every 10 ms,
or 5 s on full Rosette to limit copying. Several independent processes
ran concurrently. These times include contention and observation delay
and are useful only for diagnosis.

### Reproduction on Linux

Start from the repository root with the Rosette input present. Use a fresh
directory. The oracle copier checks each insertion point for exactly one
match, uses current sources and builds the probe as a disposable diagnostic.
No historical checkout, latency patch, physical executable or RT host setup
is needed. The old latency patch passed git apply --check but its short
deadline and linear trace assumptions do not apply here.

~~~bash
d=$(mktemp -d build/validation78-XXXXXX)
python3 tools/atomic_planning_oracle.py --root "$d"
cmake -S "$d/source" -B "$d/bin" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic
cp "$d/bin/ngc_simulation_diagnostic" "$d/probe"
python3 tools/atomic_planning_validation.py --root "$d" prepare >"$d/hashes"
diff docs/atomic_planning_validation.sha256 "$d/hashes"
python3 tools/atomic_planning_validation.py --root "$d" run
python3 tools/atomic_planning_validation.py --root "$d" run --fixtures full
python3 tools/atomic_planning_validation.py --root "$d" run --fixtures section linear gentle --rates 3 1
python3 tools/atomic_planning_validation.py --root "$d" collect >"$d/results.csv"
~~~

Serial execution is sufficient for coverage. The Simulation deadline is
1,500 s per trial with Stop and join on expiry. A 1,550 s subprocess guard
bounds a stuck teardown. The [runner](../tools/atomic_planning_validation.py)
rejects reuse of trial directories. Collect validates the records and
compares equivalent endpoints and, for the instrumented run, block order
and hit counts. Each trial retains its own raw log and exit status.

For the uninstrumented 50x comparison use the same prepare, run and
collect commands on another fresh directory, omitting the slower controls.
Link the probe against an ordinary Release tree from the revision under
test. The recorded baseline used 632edf0 before the Legacy change.

~~~bash
d=$(mktemp -d build/baseline78-XXXXXX)
b="$d/build"
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$b" -j8
clang++ -std=c++23 -O3 -DNDEBUG -Isrc -Isrc/include \
    -Ipath_tempo/third_party/ruckig/include -isystem tomlplusplus/include \
    tools/atomic_planning_validation.cpp "$b/libngc_core.a" "$b/libngc_configuration.a" \
    "$b/path_tempo/libPathTempo.a" "$b/path_tempo/third_party/ruckig/libruckig.a" -o "$d/probe"
~~~

### Controls and failure coverage

The control evidence comes from deterministic gates, manual ticks and
hardware-free IPC tests, separate from the natural runs. The following
are the asserted outcomes in [PlanningWindowPoolTests](../src/PlanningWindowPoolTests.cpp)
and [IpcTests](../src/IpcTests.cpp).

* Initial, moving and restart worker gates accept Hold, reach Held and
  acknowledge explicit Resume while work remains blocked. Stop precedes
  gate release, cancellation quiesces and the Stopped fence drains with no
  live ticket. The timing checkpoint separately covers Stop inside a solve.
  The worker result tests discard a late moving success or candidate failure
  after Alternative and retain current failures. A stream failure remains
  fatal. The deliberate bad feed in failure.ngc exercises protection.
* Before submission, Hold cancels the private restart. After admission
  it revokes the restart. Both leave S stationary, with no activation or
  feedback release until explicit Resume and fresh Run acknowledgement.
  A repeated Run without a matched restart does not move. Stop queued
  during recovery prevents departure. The bridge covers Stop before
  and after activation, observed Hold and coalesced Hold/Run. The expired
  generation cannot consume S. Current proof failures reach protected
  rest and suppress restart.
* Existing planner tests cover equality at interior B and S, whole-piece
  ownership, cluster knot splits and slice continuity. The driver tests
  repeatedly withhold delivery and distinguish an empty open remainder,
  another slice and matching chain end, including held closure. Batch
  boundary tests exercise both early and delayed supply. Ticket reuse,
  cancellation, a fresh epoch after Stop and both orders of fence and
  acknowledgement remain covered.
* The ordinary Linux test peer exercises blocked delivery, partial upload,
  submitted Finish, recovery, failure and peer loss, including loss with a
  worker outstanding. The terminal session stays Unavailable. There was
  no configured RT, deliberate deadline fault or hardware trial this phase.

The code still processes ordered effects before result classification and
keeps the 64-step pump with command checks. One private solve pins its
inputs until quiescence. Only the session publishes. Independent resident
and peer proofs, physical ID allocation, delivery dependencies, exact Finish
counts, traversal rounding, E-stop, checked shutdown and ABI 13 are unchanged.
Preview still uses the same producer. The existing geometry, slice and
probe Preview regressions are the Preview checks here. No claim of matching
a canonical Preview probe endpoint to an executed probe stop is intended.

### Release verification

With benchmarks idle, use a new uninstrumented Release tree as above.
Run both complete commands even if the first reports failures.

~~~bash
cmake --build "$b" -j8
ctest --test-dir "$b" -R '^ngc_(tests|window_pool_tests|window_transport_tests|production_executor_tests|ipc_window_tests|ipc_window_manager_tests|ipc_tests)$' --output-on-failure --output-log /tmp/ngc78-focus.log
ctest --test-dir "$b" -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc78-release1.log
ctest --test-dir "$b" -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log /tmp/ngc78-release2.log
~~~


All seven focused tests passed in 165.05 s. The two consecutive full
runs passed 19/21 in 166.62 and 166.56 s. After normalizing only the
private test-project directory and elapsed seconds, each complete log
matched its corresponding ngc77 log exactly. All IPC, PathTempo and
core tests passed twice. Both existing first failures remain. The
Mesa adapter fixture expected a latched following-error fault at
[MesaHostMot2Tests.cpp](../src/MesaHostMot2Tests.cpp#L2013). The
fake serial fixture accepted a rejected Huanyang startup Stop at
[PhysicalBackendTests.cpp](../src/PhysicalBackendTests.cpp#L822).
Neither failure exercises the changed presentation path. Later cases
in those executables remain unverified. The physical executable test
was excluded throughout.

### Assessment and Phase 7.9 candidates

**Phase 7.8 is complete for the tested Linux Simulation and ordinary
hardware-free IPC scope.** Retain Legacy as default, synchronous Shared
as a comparison path and the worker as an opt-in. The representative
runs show matching logical outcomes on materially different selected
routes. They do not prove all CAM geometries, Windows behavior, a deadline,
a throughput advantage or physical readiness. The full CAM runs were in
Simulation. The IPC tests used their own controlled fixtures. Stop on
unregistered Legacy can report storage retirement without a selected
cursor, so the new path conservatively withholds completion credit during
abandonment. Exact partial progress on that path remains a limitation.

For 7.9 review these separately against the retained tests.

1. Audit remaining direct users of PresentationTracker's older
   observeLifecycle and completeDeferredBlocks path. Remove redundant
   block-to-chunk maps and deferred order bookkeeping if those users can
   migrate. Keep physical marker lookup and per-packet diagnostics.
2. Consider emitting uniform completion coverage for planOne and continuous
   plans. The driver could then consume one record shape without deriving
   a single-command fallback. Keep strict count and identity checks.
3. Centralize the repeated test setup for private Simulation, stationary
   observations and selected-effect comparisons. Preserve independent
   expectations from the interpreter and unsplit geometry. Do not combine
   the frontend, resident and peer verification steps or use readiness as
   permission to restart.

No PathTempo, scheduler, servo period, limits, feed override, physical
selection or persistent host changes were made.

## Phase 7.9 · Simplification and consolidation

### Presentation and command completion

The production Program and MDI paths already passed the latest issued
logical command ID with each interpreter return. The sole caller of the
older lifecycle API was the nested tracker test. The manager's successful
completion callback could only flush a collection that production never
filled. Removed that callback, the second lifecycle path, the interpreted
block list, the block-to-chunk map, the deferred order maps and counter,
per-chunk closure copies and the retired-chunk set. The tracker no longer
receives storage retirements.

[PresentationTracker](../src/PresentationTracker.cpp) still applies marker
and markerless presentation, including spindle state, and keeps tool and
execution span diagnostics. A modal-only return at an already earned ID
can complete immediately. Otherwise the ordered queue waits for selected
execution to reach that ID. Several nested returns can share one ID.
[MachineSession](../src/include/machine/MachineSession.h) still checks
outstanding closures at drain. Terminal cleanup clears pending returns,
command credit and transient marker associations while preserving earned
history. A fresh program resets the snapshot. MDI can preserve it while
starting command and block IDs over. Stop and failure do not flush unearned
returns into the completed-line flags.

[PlannedExecution](../src/include/machine/TrajectoryPlanner.h) now takes
the completion sequence during construction. An individual exact stop,
spindle command or probe carries its input ID even when the physical item
has no marker. Continuous compilation still assigns the last command ending
in each packet, or zero when none ends. The separate alternative keeps its
own records. Resource-only synthetic packets explicitly carry zeros.
The [driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h)
checks the count for every normal batch before publication. Its ordered
queue of chunk and completion IDs now also supplies the outstanding count
for barriers, handoff, state and diagnostics. This removes both the
single-command fallback and a counter maintained in lockstep with the queue.

Retirement must still match the epoch and queued chunk. During unregistered
Legacy Stop a discarded item can retire, so the driver conservatively
withholds new completion credit during abandonment. Exact partial progress
there remains unresolved. Shared execution still checks the selected
route's count and ordered effects independently. These records remain NRT
data. No change to IPC ABI 13, physical IDs, worker ownership, restart
authorization, resident or peer verification, capacities, pacing or limits.

### Regression coverage

* [Tracker tests](../src/test.cpp) retain nested order, active blocks, tool
  diagnostics, flags and reset checks. They now distinguish earlier progress
  from completion of the last command and exercise cleanup with an
  outstanding return.
* [Window tests](../src/PlanningWindowPoolTests.cpp) run the five-line
  reduction from 7.8 through Program and preserved-state MDI in both modes.
  Each epoch must produce IDs and lines 1 through 5 and stop at X 0.02.
  Individual planning checks IDs 41 and 42 on an exact stop and a probe
  and detects missing and extra records. Replaying the dense selected
  route checks retirement credit, zero records and malformed counts on
  each route. The malformed copies never reach the executor.
* Six session tests share private Simulation setup and manual servicing.
  Tests still choose when to advance time, which snapshot to deliver and
  when to withhold work. Shared assertions check stationary motion, marker
  identity and branch retirement. The CAM tool-change policy and forced
  N84270 recovery remain explicit. Mixed-path expected stations still come
  from unsplit prepared geometry. The producer's independent lifecycle log,
  selected execution log and bounded overflow checks are unchanged.

### Simulation evidence

Both [presentation only](atomic_planning_79_presentation.csv) and
[uniform completion coverage](atomic_planning_79_coverage.csv) matched
all 48 distinct fixture, mode and rate combinations in the
[corrected 7.8 results](atomic_planning_validation.csv). Both private
manifests matched [the original hashes](atomic_planning_validation.sha256).
The ten 50× inputs and the section, linear and gentle controls at 3× and
1× used the same transformations and solver policy as 7.8. No separate
1001_3d input was available.

| Checkpoint | Hits | Closures | Visible M0 resumes | Supply rests | Restarts | Obsolete candidates |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Presentation | 4,122,168 | 4,122,606 | 21 | 1,064 | 1,062 | 90 |
| Coverage | 4,122,168 | 4,122,606 | 21 | 1,264 | 1,262 | 38 |

Each oracle checked activation ownership and the nested return sequence,
including the final command watermark. Both comparisons matched completion
order hashes, XYZABC within 1e-8, zero final velocity, acceleration, queued
items and live tickets, and Completed fences for Shared. Entered and
completed packet counts agreed within each trial. Only the two 50× Shared
linear runs per checkpoint closed an exhausted supply rest without a
restart. Obsolete work earned no command credit.

For example, on full Rosette the final synchronous and worker runs took
23 and 7 moving successors and restarted 580 and 594 times respectively.
Both covered 1,200,004 commands and 1,200,008 returns. Their wall times
were 161.66 and 162.25 seconds, with simulated program durations of
4,810.78 and 4,812.32 seconds. Modes ran concurrently in isolated
directories. Some compilation overlapped the Simulation runs. Timing
and branch counts are observations only. These trials support no
performance comparison or deadline claim.

The [four negative controls](atomic_planning_79_controls.csv) reproduced
both earlier errors at each checkpoint. The original 1001 exceeded the
Z limit of 0.001 at execution span 54 (upper bound 0.42181167). With
only the offset it exceeded the same limit at execution span 2337
(upper bound 1.40910283). Partial execution before failure can vary.
None of these runs contributes to the positive totals.

### Reproduction

Run from the repository root with the Phase 7.9 working changes on
Linux main 2f2cef3 and PathTempo 4bc4b55. Use a fresh directory each time.
For the presentation-only probe, replace the first two shell commands
below with the following staging step. Restoring just the two headers in
the disposable copy reproduces the first probe's instrumented sources.
The window test translation unit differs between stages and is not linked
into the probe.

~~~bash
stage=$(mktemp -d build/stage79-XXXXXX)
cp -r src tools tests CMakeLists.txt 1002_3d.ngc "$stage/"
for dep in imgui glfw tomlplusplus path_tempo; do
    ln -s "$PWD/$dep" "$stage/$dep"
done
for name in TrajectoryPlanner PreparedTrajectoryExecutionDriver; do
    file=src/include/machine/$name.h
    git show "2f2cef3:$file" >"$stage/$file"
done
(cd "$stage" && python3 tools/atomic_planning_oracle.py --root "$PWD/replay")
d="$stage/replay"
~~~

For the final probe use the current tree directly. Both paths use the same
build and validation commands starting with CMake.

~~~bash
d=$(mktemp -d build/validation79-XXXXXX)
python3 tools/atomic_planning_oracle.py --root "$d"
cmake -S "$d/source" -B "$d/bin" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic
cp "$d/bin/ngc_simulation_diagnostic" "$d/probe"
python3 tools/atomic_planning_validation.py --root "$d" prepare >"$d/hashes"
diff docs/atomic_planning_validation.sha256 "$d/hashes"
for mode in legacy shared worker; do
    (
        python3 tools/atomic_planning_validation.py --root "$d" run --modes "$mode"
        python3 tools/atomic_planning_validation.py --root "$d" run --modes "$mode" --fixtures full
        python3 tools/atomic_planning_validation.py --root "$d" run --modes "$mode" --fixtures section linear gentle --rates 3 1
    ) >"$d/$mode.log" 2>&1 &
done
wait
python3 tools/atomic_planning_validation.py --root "$d" collect >"$d/results.csv"
python3 - "$d/results.csv" <<'PY'
import csv, sys
def load(path):
    with open(path) as stream:
        rows = list(csv.DictReader(stream))
    index = {(r['fixture'],r['mode'],r['rate']):r for r in rows}
    assert len(index) == len(rows) == 48
    return index
base = load("docs/atomic_planning_validation.csv")
new = load(sys.argv[1])
assert base.keys() == new.keys()
for k,r in new.items():
    b = base[k]
    assert b.keys() == r.keys()
    for f in "exit status error oracle expected hits through closures blocks order resumes velocity acceleration queued tickets fence".split():
        assert r[f] == b[f], (k,f,b[f],r[f])
    for f in "xyzabc":
        assert abs(float(r[f])-float(b[f])) <= 1e-8, (k,f,b[f],r[f])
    assert r['entered'] == r['completed']
    assert int(r['admissions']) == int(r['activations']) + int(r['revocations'])
    assert int(r['restarts']) <= int(r['rests']) == int(r['alternatives'])
print("48 matched", {f:sum(int(r[f]) for r in new.values()) for f in "hits closures resumes rests restarts obsolete".split()})
PY
~~~

For the negative controls create two more fresh directories outside the
collector's trial pattern. Copy the same private autoload directory,
machine.toml and tool_table.txt. In one use 1001.ngc unchanged as test.nc,
in the other insert only G10 L2 P1 Z-5 immediately after N15 G20. Check
the SHA-256 values against the [7.8 reductions](atomic_planning_validation_reductions.csv).
Run the absolute probe path with `test.nc 50 legacy` in each directory,
retaining the METRIC fields, input hash and exit status separately.
Expect exit 1, Error and an unfinished oracle in each case.

The current oracle copier found all insertion points in both private
trees. The separate older history and payload generators initially stopped
at stale context in the coordinator trace patch. Refreshed context around
solve cancellation, the thread includes and planner assembly. Only context
changed in the patches. Smoke checks of both generated Release diagnostics
completed the linear fixture with history, closure and allocation records
in one, and payload and copy records in the other. The synthetic memory
peer was syntax-checked only. No configured RT test ran.

~~~bash
for mode in history payload; do
    t=$(mktemp -d build/diagnostic79-XXXXXX)
    python3 tools/atomic_planning_source.py --"$mode" --directory "${t#build/}"
    cmake -S "$t/source" -B "$t/bin" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
    cmake --build "$t/bin" -j8 --target ngc_simulation_diagnostic
    mkdir "$t/test"
    cp -r "$d"/fixtures/{autoload,machine.toml,tool_table.txt,linear.nc} "$t/test"
    (cd "$t/test" && ../bin/ngc_simulation_diagnostic linear.nc 86400 50 shared >log 2>&1)
done
~~~

### Uninstrumented Linux Release

Use unused log names. Run the two changed test targets at each checkpoint.
After the final matrix, leave benchmarks idle through the focused suite and
both full runs. The physical executable test remains excluded.

~~~bash
b=$(mktemp -d build/release79-XXXXXX)
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$b" -j8
ctest --test-dir "$b" -R '^ngc_(tests|window_pool_tests)$' --output-on-failure
ctest --test-dir "$b" -R '^ngc_(tests|window_pool_tests|window_transport_tests|production_executor_tests|ipc_window_tests|ipc_window_manager_tests|ipc_tests)$' --output-on-failure --output-log /tmp/ngc79-focus.log
set +e
for i in 1 2; do
    ctest --test-dir "$b" -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log "/tmp/ngc79-release$i.log"
done
~~~

Compare only after both logs close. In Bash, normalize the project path
and trailing elapsed time on each line.

~~~bash
normalize_log() {
    sed -E 's|^Test project .*|Test project|; s/[0-9]+\.[0-9]+ sec$/TIME sec/' "$1"
}
for suite in focus release1 release2; do
    diff -u <(normalize_log "/tmp/ngc78-$suite.log") <(normalize_log "/tmp/ngc79-$suite.log")
done
~~~

### Assessment

Both changed targets passed after each checkpoint. All seven focused
targets passed in 165.55 s. The two full runs passed 19/21 in 167.41 s
and 167.36 s. All three normalized logs matched their respective
7.8 logs. Both full commands returned 8. The same two tests stopped at
their existing first failures.

* The [Mesa fixture](../src/MesaHostMot2Tests.cpp#L2013) rebases to 0.2
  and then changes the command to 0.4 without another sample. The
  [adapter](../src/mesa/MesaProductionExecutorIo.cpp#L332) compares
  generated steps against the sampled target, still at the rebased
  coordinate. That step does not create the discrepancy the test expects.
* The [fake serial transport](../src/PhysicalBackendTests.cpp#L822)
  returns control status 1. [writeControl](../src/physical/HuanyangSpindleHardware.cpp#L303)
  checks the transaction and payload length but does not reject that
  status byte. The startup Stop succeeds where the test expects rejection.

Neither fixture uses the changed planner or tracker. No hardware code or
expectations were modified. Cases after those failures in the same
executables remain unverified.

The two simplifications are ready for review within Linux Simulation
and ordinary hardware-free IPC. Retain Legacy as default, synchronous
Shared as a comparison path and the worker as opt-in. The full programs
ran in Simulation. IPC used its controlled fixtures. The oracle checks
logical order and coverage, while the independent station checks cover
the mixed fixture only. This phase establishes no Windows, configured RT
or physical readiness. Performance tuning, feed override and physical
rollout remain deferred.
