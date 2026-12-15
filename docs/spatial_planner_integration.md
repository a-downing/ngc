# Spatial trajectory planner handoff

## Start here

**Next session**

Start with [window latency and feed override](#window-latency-and-feed-override)
and the [adaptive and Rosette measurements](program_benchmark.md#rolling-spatial-window-benchmarks).
The next experiment is to change when rolling planning starts while keeping
the programmed feed and the motion proofs unchanged.

**Reporting times.** For every comparison, name the input and any edits,
planner, feed rate or override, and lookahead mode. Label G64 motion,
rapids and fixed commands, and total planned program time separately.
State any exclusions. Report planning CPU time or elapsed planning time
separately and specify which was measured.

Label each lower bound with its model and motion scope. Compare like
categories and report the gap to a bound separately from savings measured
with a faster feasible plan. For example, in the [shortened adaptive pockets
benchmark](program_benchmark.md#shortened-adaptive-pockets-results),
12.990 s of rapids and fixed commands is included in both program totals.
The 12.423 s gap from whole-chain Spatial to the adaptive geometric lower
bound is a separate comparison. It does not establish achievable savings.

### Directional speed headroom in Spatial

PathTempo now credits the available speed on the side where acceleration
unwinds. The station cap V remains the smaller adjacent speed limit.
Let A be the smaller acceleration limit, H the jerk limit on the ramp
side and D that side's speed cap minus V. The Newton barrier uses
`v² + C a² < V²` with `C = max(0, V/H - 2 V D/A²)`.
For positive acceleration the ramp side is the right piece. For negative
acceleration it is the left. Since `a² <= A²`, the barrier implies
`v + a²/(2H) <= V + D`. Equal caps preserve the previous coefficient.
This is a proposal heuristic. Exact transition and coupled checks still
determine acceptance.

Three alternating Release runs per version on shortened adaptive pockets,
rolling Spatial, velocity-targeted smoothing, scaling programmed F words.
Before is PathTempo c7b4a49. Totals include G64, rapids and fixed commands
and exclude probes, operator waits and planning. The planning columns
show elapsed planner time separately, with diagnostic CSV export off.
Each cell lists before then after.

| Feed | Total planned program (s) | Median planning (ms) | Slowest window (ms) | Published iterations | Published repairs |
| --- | ---: | ---: | ---: | ---: | ---: |
| 50% | 256.968856 / 256.664054 | 505 / 499 | 32.5 / 36.7 | 386 / 400 | 75 / 76 |
| 100% | 173.575178 / 172.635507 | 437 / 462 | 34.4 / 52.8 | 238 / 246 | 34 / 127 |
| 150% | 163.400752 / 162.426589 | 480 / 453 | 69.4 / 51.5 | 161 / 164 | 99 / 204 |

Motion totals repeated across runs. Counts are from the first pair.
One of 45 published windows retained the baseline after the change at
50%. All other published windows accepted Spatial. A single pair on
`g64_dense_timing_test.ngc` at programmed feed with the same rolling
settings reduced total planned motion from 1.775131 to 1.773969 s.
The small sample does not establish a worst-case planning time.

### Earlier all-or-nothing experiment

The original station barrier in PathTempo's `Spatial.h`
took the smaller adjacent speed cap V and chose jerk H on the
right for positive acceleration a or the left otherwise. It required
`V² - v² - (V/H) a² > 0`. Near V this forces acceleration toward zero
even when the speed peak lies on the faster side. For example, a move
can brake into a junction blend and accelerate out of it. On source
line 2099 (prepared piece 665), the production entry and exit accelerations
were -0.020 and +0.072 in/s². The offline frozen-cap candidate used
-4.377 and +4.288 in/s² and saved 7.293 ms locally under sampled checks.
Neither station underwent repair or changed in group refinement.

In a scratch Release build, set the coefficient C of a² to zero when
`rampCap - V >= A² / (2 H)`, otherwise retain `C = V/H`. Here rampCap
is the cap on the side used for H and A is the smaller adjacent acceleration
limit. This keeps the station speed below V. The threshold uses the speed
change needed to unwind acceleration at jerk H. It does not prove there is
enough distance or coupled jerk authority. Keep all transition, coupled,
materialization and stop checks. The changed entry and exit accelerations
were -1.082 and +1.000 in/s² on the example above.

Simulation on the same shortened adaptive pockets input at 100% programmed
feed with velocity-targeted smoothing. All runs completed. Totals include
12.989794 s of rapids and fixed commands and exclude probes, waits and
planning time. Savings compare G64 motion with the same lookahead.

| Spatial variant | Lookahead | G64 (s) | Total planned (s) | Savings (s) |
| --- | --- | ---: | ---: | ---: |
| Production | Whole chain | 159.739172 | 172.728966 | — |
| Width 5 stride 1 only | Whole chain | 159.733452 | 172.723246 | 0.005721 |
| One forward acceleration and velocity sweep after groups | Whole chain | 159.683810 | 172.673604 | 0.055362 |
| Directional headroom only | Whole chain | 158.831283 | 171.821077 | 0.907890 |
| Production | Rolling | 160.585384 | 173.575178 | — |
| Directional headroom only | Rolling | 159.699975 | 172.689769 | 0.885409 |

These are separate interventions. The offline rerun selected 289 disjoint
free coupled candidates saving 0.933983 s under sampled checks, slightly
different from the earlier 286. Their gains cannot be added to these results.
The production correction above also credits partial headroom.

**Phases 1 and 2 are implemented.** NGC and its simulation diagnostic accept `--mode=spatial`. Optimized remains the default. The PathTempo example accepts `-m spatial`. The experiments at NGC commit `e0a5c1b` are the comparison baseline.

**Integration work** remains at Phase 3. Compare rolling cuts by trajectory duration and planning cost, including suffix proofs. Spatial now accepts moving endpoints with nonzero tangential acceleration. Keep feed override and projected refinement separate.

**Offline investigation.** The [whole-program benchmark](program_benchmark.md)
found only 0.230 s of additional savings from varying speed caps on 499
matched junction blends with fixed boundary states. The [joint experiment](program_benchmark.md#joint-optimization-with-neighboring-motion)
then found that freeing blend entry and exit states improved 261 of 265
matched, disjoint coupled solves. With free states, varying the speed caps
came within 0.011 s of the coupled result across those regions. The directional
headroom experiment above tests one way to improve those states within Newton.

Read the repository instructions and [C++ style guide](cpp_style.md) before editing. The [experiment notebook](path_tempo_experiment.md) has the longer derivations and historical comparisons. This handoff covers the later work and the proposed integration sequence.

| Checkpoint | Contents |
| --- | --- |
| `ecb1c2c` | Offline direct jerk-phase optimizer and numerical lower-bound solver |
| `274a370` | Optional projected coupled-limit refinement |
| `e0a5c1b` | Moving endpoints, grouped recovery, rolling-window experiments and cut selection |

The PathTempo reference revision is `253c04668d3e49d15ab33369c47fd269a473ce6e`. The Phase 1 library commit is `c06c6deeddbf6b7bdfed8bddabcdbf4855faa9b0` on `spatial-planner`. Check both worktrees before editing. Commit library changes in the submodule, then record the submodule revision in NGC. Ensure the revision is available to other checkouts before sharing the parent change.

## Library results

The library implementation lives in [Spatial.h](../path_tempo/src/Spatial.h) and [Planner.cpp](../path_tempo/src/Planner.cpp). It keeps outer speeds fixed when retrying a seed. The original experiment could accidentally scale both endpoints. A cubic squared-speed profile helps initialize dense moving lines. Where a straight endpoint has enough room for an exact stop, the proposal can use a longer equivalent triangular ramp. The emitted transition still has to meet the actual distance and limits.

The Release comparison ran 151 windows per implementation. All library windows solved without rejected probes, reduced cut speeds or reported spatial fallback. All ten moving-line timings were within 0.24 microseconds of the analytical optimum. The public tests also exercise rest-to-rest motion, fallback, grouped recovery, curved paths and materialization corrections.

| Feed | Library whole (s) | Library joined (s) | Reference joined (s) | Library overlapping mean / max (ms) |
| --- | ---: | ---: | ---: | ---: |
| 50% | 244.744039 | 245.119752 | 245.139565 | 6.51 / 8.34 |
| 100% | 159.876232 | 160.200179 | 160.342805 | 18.57 / 21.86 |
| 150% | 149.159514 | 149.264767 | 150.693409 | 33.49 / 37.14 |

For a relaxed straight endpoint ramp, initialize interior squared speeds at 0.1 times the conservative seed instead of the original 0.2. Other windows still use 0.4. This reduced initial failed transitions across the 100% adjacent windows from 197 to 75 and joined time from 160.859279 s to 160.200179 s.

A private comparison tried averaging each piece's available squared-speed change as a fraction of its larger endpoint squared speed. The unrestricted adaptive factor triggered fallback in 5 of 72 additional spline cases. Clamping it to [0.1, 0.2] avoided those fallbacks, but its total joined time across seven real-path settings differed from fixed 0.1 by only 0.008 s in 1,304 s. Retain the simpler fixed factor. These are empirical results.

The whole-path example used 5, 10 and 9 correction passes respectively. Its limit is 128, PathTempo defaults to 8 and NGC currently defaults to 32. Keep the caller's budget explicit. See Phase 2 for NGC results.

## Reference implementation

The reference is **mode 39, selective midpoint jerk derivatives**, with the moving-boundary additions enabled by `--moving`. The mode number is internal to the Python harness. The spatial solver proposes boundary states. PathTempo still constructs and validates the timed motion.

| File | Role |
| --- | --- |
| [path_tempo_experiment.py](../tools/path_tempo_experiment.py) | Generates the private planner. Inspect the transformations for mode 39, including initialization, correction policy, analytical rejection, interpolation, repair and group passes. |
| [SpatialSeed.h](../tools/SpatialSeed.h) | Spatial model, gradient, banded Newton solve, feasibility checks and fixed-speed initialization. Start at `spatial::optimize` and `spatialPiece`. |
| [SpatialSeedTest.cpp](../tools/SpatialSeedTest.cpp) | Gradient, activity and fixed-boundary tests. |
| [GroupTiming.inc](../tools/GroupTiming.inc) | Replaces a group only after slicing the candidate at original piece boundaries and checking the individual transitions. |
| [MovingFloor.inc](../tools/MovingFloor.inc) | Recovers some moving endpoints rejected by the conservative initializer. Injected only by `--moving`. |
| [moving_windows.py](../tools/moving_windows.py) | Analytical line tests, line midpoint selection, window simulation, retries and timing accounting. |

After running the harness, compare `build/path_tempo/moving/probe.cpp` with [Planner.cpp](../path_tempo/src/Planner.cpp). Inspect the generated private header too. The experiment uses privileged access to split scalar transitions. Extract small library helpers with tests. Keep generated sources, counters, environment switches, numeric research modes and file dumps out of the production API. Porting only the Newton loop would omit much of the measured behavior.

### Mathematics and feasibility

- Each station has squared speed `x = v²` and tangential acceleration `a`. In arc length `s`, `dx/ds = 2a`. Adjacent stations determine the midpoint acceleration and the slopes on both halves of a piece. The system has fixed bandwidth and linear work per Newton iteration.
- The selective model uses up to 20 iterations. Every line-search trial checks both midpoint jerk constraints. Sides reaching 75% of the jerk limit on the accepted trial contribute midpoint jerk derivatives to the next system. This empirical threshold changes derivative work, not the feasibility limit.
- The existing spatial proposal already includes coupled checks. Physical acceleration is `q' a + q'' v²`. Coupled path jerk is `q' j + 3 q'' v a + q''' v³`. The full third derivative matters. The later projected refinement changes how scalar limits are recovered after corrections.
- Fixed endpoints now preserve both squared speed `X` and acceleration `a`. The cubic seed uses `dX/ds = 2a` at both ends. The selective seed starts interior squared speeds at 40% of the conservative seed's squared speeds. It extends a high fixed endpoint inward using a bound on the squared-speed drop per piece. For length `L` and high squared speed `X`, the drop is limited to `0.9 min(A L, J L² / (2 sqrt(X)))` for the zero-acceleration seed. The barrier and subsequent checks may still reject it.
- The conservative floor requires zero acceleration at every station. Dense subdivisions can make that floor unreachable even when one continuous transition is feasible. The grouped recovery keeps the requested speed caps, defers the endpoint reachability test, and tries validated multi-piece connections from each end or across the whole path. Preserve endpoint states, piece IDs, distances and continuity. Do not silently reduce a caller's fixed speed.
- A successful spatial proposal does not prove the emitted trajectory used it. Scalar transition construction, local repairs, group improvements and baseline replacement can change the outcome. Track these separately in production diagnostics.

## What the measurements establish

The real-path fixture is [continuous_path.txt](../path_tempo/examples/data/continuous_path.txt), exported G64 geometry with 1,731 curves, 7,759 original timing pieces and 152.321 inches of travel. The standalone examples use inch units, acceleration 10, jerk 500 and the indicated feed multiplier. Times below are local Windows Release observations, not deadlines.

### Moving boundaries at the checkpoint

| Feed | Whole motion (s) | Joined motion (s) | Penalty | Adjacent / overlapping windows | Mean nominal overlap-window length (s) | Mean / max planning time per overlapping window (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 50% | 244.743324 | 245.139565 | 0.162% | 41 / 40 | 11.14 | 6.72 / 10.28 |
| 100% | 159.876478 | 160.342805 | 0.292% | 22 / 21 | 10.56 | 20.32 / 27.59 |
| 150% | 149.159352 | 150.693409 | 1.028% | 14 / 13 | 11.07 | 36.68 / 40.93 |

- All 151 final window solves completed with zero rejected probes, speed reductions, grouped-floor recoveries or reported spatial fallbacks. Ten analytical straight-line cases with 16 or 256 pieces finished within 38 microseconds of the minimum. Two dense cases needed grouped recovery.
- The joined time sums adjacent, nonoverlapping sections. The overlapping benchmark separately times pairs of adjacent sections. Never sum the overlapping motion durations as program time. At 100% the adjacent sections averaged 5.32 nominal seconds and 10.80 ms planning time.
- Reported window costs include native planning times for failed and superseded probes when present. They exclude Python, process startup, geometry preparation, NGC materialization, stop-tail construction, queues and execution. These are sample maxima. No worst-case bound has been established.
- The benchmark can revise both sides of a cut offline. A live planner must preserve any committed state. It must prove a usable continuation or stop before publishing a prefix. The current fixture does not exercise every geometry, absence of suitable lines, nonzero tangential acceleration or asynchronous geometry arrival.

### Boundary selection

The first experiment cut at curve boundaries and borrowed speeds from a whole-path solve while setting tangential acceleration to zero. At 100% it needed 17 rejected probes and 16 reduced cut speeds. Joined time was 161.980862 s, about 1.32% slower than uninterrupted planning.

The replacement chooses a midpoint on a straight section using geometry and feed alone. It prefers enough distance on each side to ramp from or to rest at full feed. For available half-length `D`, acceleration `A` and jerk `J`, the speed bound is

```text
D <= A³/J²     v = (J D²)^(1/3)
otherwise      b = A²/J
               v = 4 A D / (sqrt(b² + 8 A D) + b)
```

Cap the result at the requested feed. The script starts at a five-second nominal horizon and considers alternatives up to one extra second after the target when the first midpoint cannot reach full feed. It may wait longer for the first available line. It keeps a terminal suffix and uses approximate nominal timing for curves with multiple feeds. This is a candidate selection heuristic. The actual planner still has to establish feasibility.

## Other experiments to keep separate

| Tool | Finding and limitation |
| --- | --- |
| [direct_phases.py](../tools/direct_phases.py), [direct_splines.py](../tools/direct_splines.py) | Offline SciPy optimization of constant-jerk phase durations and boundary states. The physical variant saved about 1.15% overall against mode 39 on four 16-piece splines. It is a local search with sampled validation. It does not certify global optimality. |
| [trajectory_bound.py](../tools/trajectory_bound.py) | Numerical LP lower bounds under the supplied piecewise scalar limits. The four spline bounds allowed roughly 0.05–1.08% savings. Removing conservative scalar restrictions changes the feasible set, so the old bounds cannot certify the physical variant. |
| [ProjectedTiming.inc](../tools/ProjectedTiming.inc), [projected_limits.py](../tools/projected_limits.py) | Optional refinement retries groups using separate acceleration and jerk limits derived from coupled measurements. It saved 0.52–0.74% on four 16-piece splines, but only 0.073% on the real path at 100% feed. Whole-path median planning rose from 224 to 279 ms. The refinement explicitly skips requests with a materialization callback, which NGC supplies. Leave it disabled initially. |

The adaptive mesh, generated constraints and older modes remain useful comparisons. Keep the research harness available until the integrated implementation has been checked against it.

## Integration plan

### 1. Selectable PathTempo mode (implemented, retain these regression checks)

1. Read [Planner.h](../path_tempo/include/path_tempo/Planner.h), [PathPlanner.inl](../path_tempo/include/path_tempo/detail/PathPlanner.inl) and [Planner.cpp](../path_tempo/src/Planner.cpp). Trace mode validation, initial limits, the conservative floor, corrections, transitions and the materialization callback. Check all enum comparisons and switches.
2. Add tests in [test.cpp](../path_tempo/test/test.cpp) for fixed start, fixed end, unequal speeds, cruise at the cap, dense subdivision and an impossible request. Verify nonzero endpoint accelerations directly on subdivided lines and curves. Preserve the existing public default.
3. Port the selective proposal and validated grouped recovery. Keep Spatial independent of Optimized sweeps even when a proposal fails. If the original floor itself fails, use only a validated recovery or return the error. Preserve all caller limits and stationary endpoints exactly.
4. Compare public-library output with mode 39 on the same fixtures. Record solver selection, proposal failures, grouped recovery, fallback reason, repair count, correction passes, time and duration. Check the real cubic output and per-piece limits. A silently successful fallback is insufficient evidence of integration.

### 2. NGC mode selection and materialization (implemented)

[TrajectoryCompiler.cpp](../src/TrajectoryCompiler.cpp) maps each mode explicitly and uses the existing materialization callback, axis checks and stop-tail construction. The GUI and [simulation diagnostic](../tools/ngc_simulation_diagnostic.cpp) share a parser. The cluster spline regression runs in Optimized and Spatial. NGC and all four PathTempo test suites passed.

Run `ngc_simulation_diagnostic g64_dense_timing_test.ngc 600 10 --mode=spatial` with the usual simulation inputs. Inspect `final status` even when the process exits successfully. The `spatial published` counters describe the final solver pass for published continuous plans. They exclude discarded probes and earlier correction passes.

| Simulation input | Optimized planned time | Spatial planned time | Spatial outcomes |
| --- | ---: | ---: | --- |
| `g64_dense_timing_test.ngc` | 1.862848 s | 1.758535 s | 1 accepted |
| `adaptive_pockets.ngc` through N25865, then M5 and M30 | 183.315673 s | 180.139650 s | 8 accepted, 13 unsupported boundaries |

Both runs of the shortened program completed at tick multiplier 50. Total planner processing was 3.577 s for Optimized and 2.147 s for Spatial in one comparison. Rolling cuts can differ. These timings include NGC planning and fallback.

The original program failed in both modes on the same Z range ending at 1.409103 with an upper limit of 0.001. Only the simulation copy omitted the final retracts. The source program and limits are unchanged. Both modes also rejected `g64_blend_scale_test.ngc` because a banded quintic exceeded the programmed G64 scale.

#### Initial Release profile before nonzero endpoint acceleration support

Three Spatial runs gave a median 2.132 s of NGC planning. Of 76 continuous compilations, 20 accepted Spatial (338 ms), 23 used Optimized for unsupported boundaries (1,591 ms), and 33 failed rolling probes (43 ms). These are independent medians including materialization. Only 8 accepted and 13 fallback plans were published. The rest include suffix proofs. A successful prefix is already counted in published plans. Do not sum all diagnostic rows.

Across all attempts PathTempo took 1,661 ms excluding callbacks. Materialization took 284 ms. Within PathTempo, accepted solves took 191 ms and unsupported solves took 1,436 ms. These groups cover different pieces and boundary states. These timings predate the endpoint changes below.

#### Fixed endpoint velocity and acceleration

Spatial now uses fixed endpoint pairs throughout the Newton solve. Short pieces can share a validated transition to reach the interior seed. If neither the ramp seed nor cubic seed fits the two-half approximation, the solver optimizes the interior and delegates the end pieces to exact transition checks and local repair. Single pieces connect the requested states directly (`FixedEndpoints` replaces `UnsupportedBoundary`). Failed proposals use validated group refinement without invoking Optimized sweeps. Keep the conservative plan when faster or equal.

On the same shortened program, three Release runs took 0.988?1.010 s of planning (median 1.002 s, about 48 ms per published horizon). Planned motion fell from 180.139650 to 174.615290 s. All 44 successful compilations per run accepted Spatial, including all 21 published plans. The other 20 attempts were rejected rolling candidates (17 suffix and 3 prefix failures). Median PathTempo time was 481 ms and materialization took 357 ms. These measurements include overlapping work.

Some G-code boundary accelerations were roundoff-sized. Separate library tests cover explicitly nonzero acceleration at either or both ends, both signs, 16 and 256 line subdivisions, and single and paired arcs. The curved case can retain the validated baseline after Newton iterations. Five test suites passed. This is simulation evidence only.

### 3. Rolling planning

#### Window latency and feed override

**Working hypothesis.** Predicting work from programmed motion time alone
underestimates the cost of dense, dynamically limited paths. In the
[30k Rosette comparison](program_benchmark.md#rosette-feed-comparison),
reducing the programmed feed from 141.73 to 72 in/min doubled the window
count and reduced the average from 50.83 to 26.47 ms. Total planned
motion differed by only 0.26 s. Try to achieve similar latency at the
original feed while measuring the effect on total program duration.

**Current behavior.** In [TrajectoryPlanner.h](../src/include/machine/TrajectoryPlanner.h),
`shouldPlanRollingPrefix()` normally waits for twice the configured
lookahead in nominal duration. The checked-in five-second setting gives
a ten-second trigger. Ended chains are handled separately.
`enqueuePrepared()` and `geometryForPieces()` accumulate nominal duration
as length divided by programmed feed. Candidate selection already uses
`preparedPredictedDuration()`, which divides each spline knot interval's
length by the smaller of programmed feed and its static geometric velocity
limit. Other pieces use nominal duration. This estimate omits dynamic
coupling and can differ from final motion time. The geometry producer's
192-source reconstruction window is independent of trajectory lookahead.

**First experiment.** Keep the current policy as a baseline. Compare it
against using accumulated predicted duration for the initial rolling
trigger, retaining the same lookahead and candidate rules. Preserve nominal
duration for diagnostics and existing proof logic. Update the estimate
after both enqueue and rolling splits. Check the retained suffix for
double counting. Start with both 30k feeds, then both adaptive programs,
shortened pockets, Rosette 100k and the full 1.2M at the original feed.
Use the [benchmark settings](program_benchmark.md#rolling-spatial-window-benchmarks).
Alternate runs, hold geometry settings fixed and record the build revision.

**Second experiment.** If long windows persist, compare a work budget
based on timing pieces and source commands or markers. Measure how
correction passes, materialization, subdivisions and failed cut attempts
affect the estimate. A trigger by itself cannot limit work when no cut is
eligible, the latest eligible cut is expensive or the chain is ending.
Track those cases separately. Preserve a feasible nonzero handoff,
position, velocity and acceleration continuity, sufficient lookahead,
a proved stop from the exact boundary and ordered activation. Never force
an unproved cut to satisfy a time target.

**Measurements.** Add per-call elapsed timing at the NRT planner boundary.
The current summary reports min, mean and max for completed continuous
windows. A search returning no plan contributes to `rollingSearchSeconds`
and total planning time but can escape the window maximum. Capture those
attempts and elapsed time to the next publishable plan. Record timing
piece count, source count, markers, predicted and actual seconds, retries,
corrections, suffix proofs, compilation and materialization cost. Report
sample counts, median, mean, p95, p99 and maximum alongside total planning
and motion time, minimum remaining executable motion and missed budgets.
Separate terminal windows and measure cold startup. Keep instrumentation
off the servo thread. Existing summary logs cannot recover percentiles.

**Proposed targets for discussion.** Aim for 10 to 20 ms typical planning
time, p99 at or below 30 ms, a 50 ms window budget and under 100 ms from
an override request to the first commanded rate change. These are
experimental goals. No hard deadline or live override response has been
demonstrated. Define and test overrun behavior before relying on them.

**Later override work.** Measure planning horizon, irrevocably committed
execution time and replacement latency independently. Even a fast solve
can leave a long wait behind committed motion. Explore an immediate
constrained executor rate adjustment while the NRT planner prepares a
replacement for uncommitted motion. Existing feed hold and resume are
only a starting point. Validate coupled and per-axis limits including
jerk, arbitrary moving handoffs, queue replacement, marker and output
ownership, repeated requests, slowdowns, speedups and late replans.
Measure response onset and settling separately. Preserve the existing
proved stop and fault behavior when no valid continuation is available.

#### Shorter suffix proofs (implemented for Spatial)

Use the jerk-limited stopping time at the candidate speed cap to size the first geometry section, capped at the configured lookahead. For path acceleration A, jerk J and speed v, the estimate is `2 sqrt(v/J)` below `A^2/J` and `v/A + A/J` otherwise. The estimate only sizes the probe. Compile the section from the exact boundary to rest with all checks enabled. If it fails, retry the original lookahead section when more geometry is available before reducing speed. Keep the complete retained suffix.

On the same shortened program, three Release runs gave a median 671 ms total planning (32 ms per published horizon), down from 1,002 ms. Median suffix compilation took 62.5 ms across 56 attempts including 33 failures. Short retries increased the number of probes, while the same 40 candidate attempts yielded the same 21 published plans. All 7,778 rows in the timing export matched byte for byte. The tighter-axis regression in `testSpatialSuffixStopProof` exercises the longer retry at unchanged speed.

#### Quintic materialization

For splines, convert the two candidate endpoints from arc length to spline parameters once. During recursive proof, project the polynomial midpoint onto the reference chord to estimate a better split in parameter space. That estimate only partitions the reference interval. Both children must pass the ordered geometry and forward progress checks. If the parameter proof fails, retry the distance proof before refining the execution polynomial. Reuse shared endpoints and a bounded per-piece cache of kinematic states. These changes apply to continuous materialization in all modes.

Three Spatial Release runs on the shortened program measured median materialization of 74.38 ms (previously 215 ms) and median total planning of 517.57 ms (previously 671 ms). Mean window time was 24.62 ms in the median run. The largest observed window across these runs was 32.07 ms. Geometry preparation is separate.

Against `f1b00ff`, all 7,778 timing rows matched byte for byte and all 5,163 activations preserved their timestamps, source identities and order. The verified polynomials differ. The proof accepted longer intervals, reducing execution spans from 15,174 to 13,183. Planned motion remained 174.615290 s. Compare exports separately from performance runs because CSV output contributes to planning time.

#### Spatial solver speedup

Coupled proposals stop after five barrier reductions or 20 iterations. Straight paths retain 20 iterations. Group refinement uses one forward sweep per width with at least half overlap and reserves 20% acceleration and jerk for coupled trials. Exact checks remain unchanged. Validated trailing axes with all three derivatives zero are omitted from station arithmetic.

Three Release runs on the shortened program produced these medians. Feed changes scaled F words in simulation copies.

| Feed | Planning | Average window | Motion before | Motion after |
| --- | ---: | ---: | ---: | ---: |
| 50% | 406 ms | 9.01 ms | 257.050 s | 256.969 s |
| 100% | 390 ms | 18.56 ms | 174.615 s | 173.575 s |
| 150% | 377 ms | 28.97 ms | 164.318 s | 163.401 s |

At 100% PathTempo fell from 293 to 169 ms. All five suites passed. Standalone whole-path durations were 245.068, 160.352 and 149.569 s respectively, up at most 0.30% against the prior solver. No full-path optimality gap is established.

#### Experimental polygon seed

PathTempo commit `c7b4a49` exposes the reusable polygon implementation through
[`SpatialReachability.h`](../path_tempo/include/path_tempo/SpatialReachability.h).

The PathTempo example accepts `-m polygon`. This opt-in variation on [backward reachability](https://arxiv.org/abs/2605.19089) uses linear acceleration in distance and bounds scalar jerk using each piece's speed cap. It retains up to twelve vertices per section. The Newton solver, exact transitions, repairs and final checks are unchanged. NGC continues to use the standard seed.

Five alternating Release runs per mode on `continuous_path.txt` with inch units, acceleration 10 and jerk 500. Each pair lists Spatial then polygon. The final polygon weight was 0.4375 at each feed rate.

| Feed | Median planning (ms) | Motion (s) | Final iterations | Final repairs |
| --- | --- | --- | --- | --- |
| 50% | 112.14 / 115.05 | 245.067634 / 245.072080 | 11 / 10 | 6 / 5 |
| 100% | 166.86 / 162.84 | 160.352291 / 160.425413 | 17 / 12 | 0 / 0 |
| 150% | 182.71 / 178.69 | 149.568729 / 149.590095 | 19 / 13 | 0 / 0 |

Keep this experimental. The standalone savings were small and inconsistent. Measure moving windows separately before considering integration.

The revised [experimental API](../path_tempo/include/path_tempo/SpatialReachability.h) separates backward construction from boundary queries and forward seed selection. It clips both sides of each strip together, combines adjacent station caps and stores at most twelve vertices inline per piece. Each PathPlanner retains its own scalar suffix cache. Reuse requires matching lengths, limits and terminal state. Overlap alone is insufficient. Rebuild on feed changes and use the exact compiler to prove any candidate stop.

At 100% feed the instrumented backward pass fell from about 4.4 to 2.0 ms. Five alternating runs comparing original and revised polygon mode gave median whole-path planning times of 115.72 / 113.40 ms at 50%, 160.43 / 157.98 ms at 100% and 175.43 / 172.20 ms at 150%. Motion differed by less than 0.002 s at each feed. These are standalone measurements without cross-run cache reuse. NGC does not use the new API for cuts or feed override yet.

#### Rolling cut selection (pending)

- Inspect [TrajectoryPlanner.h](../src/include/machine/TrajectoryPlanner.h), especially `shouldPlanRollingPrefix`, candidate generation, suffix proof and prefix compilation. [PreparedTrajectoryExecutionDriver.h](../src/include/machine/PreparedTrajectoryExecutionDriver.h) drives publication.
- Use the configured lookahead. The observed local setting was 5 s and the compiler default is 2 s. The ordinary planning threshold is twice the lookahead, with terminal cases handled separately. Overlap varies with actual cuts.
- Rank eligible retained primitive sections using the ramp-distance calculation. Keep existing legal candidates and fallbacks, including cluster spline boundaries. Handle paths without suitable straight sections, short terminal paths and feed changes. Preserve geometry ownership and avoid changing Preview geometry.
- Confirm the same position, velocity and acceleration at each handoff. Replan only uncommitted motion. Exercise failed suffix proofs, speed reductions and repeated correction passes.

### 4. Validate and decide on rollout

Run PathTempo and NGC tests, then hardware-free simulations at 50%, 100% and 150% feed on the reference path and unrelated programs. Include dense splines, arcs, very short moves, exact stops, mixed feeds and unequal axis limits. Compare Zero, Optimized and Spatial on identical inputs. Report total motion time, planning median, p95, p99 and maximum, fallback frequency, retries, materialization time and stop-tail cost. Investigate the higher 150% duration penalty.

Keep Spatial opt-in until those results support changing the default. Feed override is a separate follow-up requiring arbitrary moving states, queue replacement semantics and latency measurements. A 20 ms standalone solve does not establish a 20 ms override response.

## Reproduce the checkpoint

The harness assumes the existing Windows Ninja Release build in `build`, LLVM `clang++`, `lld-link`, Python and the checked-out PathTempo submodule. The private build uses Windows object and library names. The comparison harness uses Git to read the reference planner and tests at the revision above. Run commands separately from the NGC root.

```powershell
git status --short
git submodule status path_tempo
cmake --build build --target path_tempo_tests path_tempo_continuous_path_example
./build/path_tempo/path_tempo_continuous_path_example.exe -m spatial -u inch -a 10 -j 500 path_tempo/examples/data/continuous_path.txt
python -B tools/path_tempo_experiment.py --moving
```

The moving run builds its own probe, executes the gradient and library tests, then checks lines and windows against both mode 39 and the linked library. Start there to establish the baseline. Optional comparisons use separate invocations.

```powershell
python -B tools/path_tempo_experiment.py --selective --extra
python -B tools/path_tempo_experiment.py --projected
```

The projected and offline Python tools need NumPy and SciPy. Generated probes and fixtures live under `build/path_tempo/`. The offline spline tools also expect the timing probe and active spline fixtures. Prepare those with `--selective --extra` and `--active --extra` respectively. Run `python -B tools/direct_splines.py --physical` or `python -B tools/trajectory_bound.py` only when those comparisons are needed.

After implementation changes, rebuild both library and consumers, run the relevant tests and update this handoff with the actual integration status. Keep benchmark history in the experiment notebook and durable repository rules in AGENTS.md.
