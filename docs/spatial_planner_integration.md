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

### Using the offline winners to improve Spatial

These experiments start from PathTempo 0c895ab. Apply the group patch
first, then choose one of the two alternative handoff patches.
Use an isolated checkout with the phase exporter in NGC. Rebuild the
library and consumers together after each change. Do not combine with
the earlier station cap experiment.

```sh
git -C path_tempo apply ../tools/spatial_group_search.patch
cmake --build build --target path_tempo_tests ngc_simulation_diagnostic
git -C path_tempo apply ../tools/spatial_speed_search.patch
cmake --build build --target path_tempo_tests ngc_simulation_diagnostic
```

The [offline reference](program_benchmark.md#regional-results) showed
that both ends of a junction blend can carry large accelerations while
the middle stays slow. The earlier pointwise jerk trial left curvature
and per-axis restrictions uniform. At timing piece 3060 they limited
entry to about 0.285 in/s even though the offline winner entered near
0.422 in/s. Making all these caps local in Newton improved the paired
region but increased whole-chain G64 time from 158.799000 to 159.751564 s.

The [group search](../tools/spatial_group_search.patch) keeps the original
Newton solution. After group refinement it tries a three-piece profile
with higher speed at both outer joins and rebuilds both neighboring
transitions. It varies the middle speed, accelerations, average acceleration
and jerk switch time. A trial must shorten all five pieces in aggregate
with fixed outer states. It checks the local geometric caps at stations
and bracketing phase endpoints and keeps sampled coupled checks and the
production materialization and stop proofs. It retains the corrections
on acceleration and jerk for each piece.

The [broader alternative](../tools/spatial_handoff_search.patch) varies
one shared velocity and acceleration between two curved pieces. Without
extra reserve the resulting 100% whole-chain G64 time was 158.187439 s.
Of 4,575 pieces with changed durations, 80 failed denser replay, including
73 that previously passed. The second patch reserves 0.1% on path
acceleration and local speed and 2% on coupled path jerk for those trials.
These margins are empirical. Neither patch certifies continuous feasibility.

Shortened adaptive pockets, 100% programmed feed, whole-chain Spatial,
velocity-targeted smoothing. Each duration below is G64 motion only.
The arc region extends back to timing piece 2940 because the additional
search changed the state at 2944. All listed regions have matching outer
velocity and acceleration. The table uses inclusive zero-based indices.
In these first two tables “Both” means group plus the broader alternative.

| Timing pieces | Production (s) | Group search (s) | Both searches (s) |
| --- | ---: | ---: | ---: |
| Cluster spline 282–285 | 0.091036 | 0.091036 | 0.090795 |
| Arc region 2940–2948 | 0.148105 | 0.148105 | 0.147478 |
| Paired blends 3059–3067 | 4.484827 | 4.382949 | 4.382949 |
| Entire G64 chain | 158.799000 | 158.493937 | 158.255861 |

The group search moved the first blend's entry from 0.256 to 0.423 in/s
with tangential acceleration -8.75 in/s². Its paired duration was within
0.319 ms of the grid 17 offline candidate with the extra geometric cap.
All 27 pieces with changed duration for the group search and all 4,134
pieces with changed phases for both searches passed the offline replay at
129 geometry samples per piece and 8,193 time samples per phase, including
the isolated geometric jerk term. This comparison covers changed motion
on this one whole-chain input only.

Rolling Spatial on the same shortened program, scaling F words. Total
planned seconds include G64, rapids and fixed commands and exclude probes,
waits and computation. Each experiment used three alternating Release
runs per build against its own production control, with CSV export off.
Planning columns are elapsed milliseconds, production then experiment.

| Feed | Search | Production total (s) | Trial total (s) | Saved (s) | Median planning (ms) | Slowest window (ms) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 50% | Group | 256.664054 | 256.426307 | 0.237747 | 427 / 432 | 15.4 / 16.0 |
| 100% | Group | 172.635507 | 172.342115 | 0.293392 | 434 / 423 | 28.0 / 28.0 |
| 150% | Group | 162.426589 | 162.097599 | 0.328990 | 415 / 414 | 44.7 / 41.3 |
| 50% | Both | 256.664054 | 256.299795 | 0.364259 | 434 / 472 | 15.8 / 16.8 |
| 100% | Both | 172.635507 | 172.128415 | 0.507092 | 431 / 501 | 29.6 / 34.1 |
| 150% | Both | 162.426589 | 161.886327 | 0.540262 | 411 / 505 | 45.7 / 58.6 |

At programmed feed on `g64_dense_timing_test.ngc` one rolling comparison
gave 1.773969 s total for production and group search, and 1.773967 s
with both. Both experimental PathTempo test executables passed. Keep
the broader search experimental given the higher planning cost, especially
at 150% feed, and the limited evidence for the empirical reserve.

### Lower-cost handoff search

The [speed-only alternative](../tools/spatial_speed_search.patch) keeps
the shared acceleration fixed. It tries up to five speed increases in
descending order, stopping at the first pair of valid transitions with
lower combined duration. The broader alternative tried up to 25 combinations.
Both retain the same empirical reserves. The reference for each comparison
is Spatial with directional headroom at PathTempo 0c895ab.

On the shortened adaptive pockets input at 100% programmed feed,
whole-chain G64 motion fell from 158.799000 to 158.288345 s with group
plus speed-only search. The cluster, expanded arc and paired blend regions
above took 0.090747, 0.147476 and 4.382949 s with unchanged outer states.
All 3,806 pieces with changed phases passed dense sampled replay, including
the separate geometric jerk check. The PathTempo test executable passed.

Three alternating Release runs per build with rolling Spatial, scaled F
words, velocity-targeted smoothing and CSV export off. Total planned motion
includes G64, rapids and fixed commands and excludes probes, waits and
planning. Planning is elapsed time, reference then trial.

| Feed | Reference total (s) | Group + speed total (s) | Saved (s) | Median planning (ms) | Slowest window (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| 50% | 256.664054 | 256.315543 | 0.348511 | 437 / 446 | 110.2 / 22.3 |
| 100% | 172.635507 | 172.153635 | 0.481872 | 439 / 461 | 29.7 / 29.6 |
| 150% | 162.426589 | 161.906568 | 0.520021 | 439 / 424 | 50.3 / 48.0 |

The 50% reference maximum was an outlier. These short runs do not
establish worst-case cost or a planning speedup. One rolling pair at
programmed feed on g64_dense_timing_test.ngc gave 1.773969 s total for
both builds. Validation on unrelated paths remains limited.

For independent replay of changed motion, use the same program, feed
and configuration in both builds. Save diagnostic stdout as PREFIX.log
for each export. Use `--whole-chains --mode=spatial --smoother=velocity-targeted`
and `--time-law-distribution=PREFIX` with `--geometry-divisions=128`
for the reference and 16 for the candidate. From the repository root run
`python -B tools/check_spatial_search.py REFERENCE_PREFIX CANDIDATE_PREFIX`.
The checker reads the exported axis limits and requires the fixture scalar
limits of 10 and 500. It samples 8,193 times per jerk phase. It does not
verify unchanged pieces or establish feasibility between samples.

### Rosette stress test

The original input `Rosette-1200k.nc` before adding G64 had SHA-256
`d78be3345fc64e5572c47eda929904b012bbbe26e3ea59b459b45920e0f54464`.
It contains 1,200,000 spiral moves covering 111,505.825 mm at F3600
after a plunge at F300. All runs used 100% programmed feed. The isolated
Simulation configuration allowed Y down to -3 inches (-3.1 for the
joints) and Z up to 0.25 inches to accommodate the file origin. All
dynamic limits were unchanged.

As supplied, NGC uses exact stops. A fixture-specific reader passed the
linear moves directly to TrajectoryCompiler, skipping the zero-distance
G0 X0 Y0. Planned spiral motion was 73,703.226217 s, plunge 1.824624 s,
rapids 0.686004 s and fixed commands 0 s, totaling 73,705.736845 s.
There was no G64 motion. Reading and compiling the moves took 15.738 s
elapsed, excluding normal interpretation, geometry preparation and playback.

For rolling Spatial, insert `G64 P0.005` immediately before `F3600` in
a copy. P is in millimeters. Keep the plunge exact. Use velocity-targeted
smoothing and 5 s lookahead. A separate trial with P0.0254 before the
first rapid failed initial quintic fitting. At P0.005 accelerated playback
at 1000x stopped advancing while waiting for a backend held event in both
builds. The direct benchmark instead passes GeometryStreamProducer output
to TrajectoryPlanner and discards completed plans. On the first 12,001
spiral moves plus retract the reference matched Simulation at 449.520627 s
total planned duration.

With the direct benchmark both the reference and group plus speed search
completed 188 windows before repeated local timing failures. The harness
stopped retries above 15 s of retained nominal motion. Each recorded 433
failed prefix probes. The partial planned durations are not program totals.
The last failure reproduced independently with zero endpoint accelerations,
length 0.00041010443318611225 in, entry and cap 0.21800030643535553 in/s,
exit 0.21781632982553256 in/s, acceleration limit 7.03818972773396 in/s²
and jerk limit 207.78894069280432 in/s³.

Two isolated builds retried failed scalar solves with a symmetric jerk
profile for zero endpoint accelerations and nonnegative speeds. For
positive speed sum, each phase lasts h = length / (v0 + v1), with
j = (v1 - v0) / h² followed by -j. Require both speeds within the cap,
|j| within the jerk limit and |j| h within the acceleration limit.
Keep the existing phase, endpoint and downstream planner checks.
Both builds used this fallback for the same four transitions, completed
371 windows and passed the PathTempo tests. Production remains unchanged.

One sequential Release run per build. Both include the fallback. Elapsed
planner time is accumulated inside TrajectoryPlanner. Process wall time
includes file loading, interpretation and geometry preparation. Throughput
counts spiral moves per process wall second. Peak working set covers the
entire benchmark process.

| Measure | Spatial | Spatial + group and speed search |
| --- | ---: | ---: |
| G64 spiral (s) | 30,978.681080 | 30,978.628571 |
| Exact plunge (s) | 1.824624 | 1.824624 |
| Rapids (s) | 0.686004 | 0.686004 |
| Fixed commands (s) | 0 | 0 |
| Total planned (s) | 30,981.191708 | 30,981.139199 |
| Elapsed planner (s) | 225.443 | 263.375 |
| Slowest completed window (ms) | 903 | 980 |
| Process wall time (s) | 377.578 | 415.750 |
| Spiral moves/s | 3,178 | 2,886 |
| Peak working set (MiB) | 2,167 | 2,140 |

The search saved 52.509 ms of motion and added 37.932 s of planning
on this input. The more significant finding is the shared scalar timing
failure. The direct runs do not establish continuous constraint feasibility
between samples or successful end-to-end playback.

#### Rosette Ruckig reproducer

All four failures reproduce directly in the bundled Ruckig with one
degree of freedom, default position control, initial position zero, zero
endpoint accelerations and maximum velocity equal to the faster endpoint.
Inputs are in inches and seconds. Columns give target position, initial
velocity, target velocity, maximum acceleration and maximum jerk.

```text
0.00041010443318611225 0.21800030643535553 0.21781632982553256 7.03818972773396 207.78894069280432
0.0004101006067428359  0.1580533916524308  0.15720733101607764 10               500
0.00041010415982847684 0.20216692450069243 0.20197888437465528 6.6841365453753205 182.63469653211746
0.00041009976607121046 0.15259744608314896 0.15349491791928804 10               500
```

In `PositionThirdOrderStep1::time_all_none_acc0_acc1`, the positive-jerk
NONE candidate has a positive first phase starting at the speed cap or
a positive last phase ending at the cap. With zero endpoint acceleration
its interior peak exceeds the cap by J times that phase duration squared.
All four excesses (1.03e-13 to 6.38e-13 in/s) pass `Profile::check`
with v_eps = 1e-12. This leaves four candidates including a valid VEL
profile. The NONE and VEL candidates have the same direction, so the
four-profile duplicate checks in `Block::calculate_block` fail and
Ruckig returns -110. In a diagnostic build, excluding just that
over-cap NONE candidate left three candidates and selected the VEL
profile in all four cases without the analytical fallback. This test
did not change the bundled library.

Standalone Clang Release builds of unmodified Ruckig v0.19.4 (a8db97a)
and upstream 4b30fdc both accepted all four inputs with current and target
limit checks enabled, then returned -110 from calculate in all four cases.
These reproductions use only the one-axis Ruckig API.

### Sampled speed caps within knot intervals

The [experimental patch](../tools/spatial_station_caps.patch) applies to
PathTempo 0c895ab. Production still uses uniform interval caps. In a separate
checkout, run `git -C path_tempo apply ../tools/spatial_station_caps.patch`
from the NGC root and rebuild PathTempo and its consumers together. The patch
changes private station data. Run `path_tempo_tests` and compare Release
Simulation runs against the unpatched build using the same inputs.

Only the full geometric jerk coefficient cap varies. Each differential
station uses the cube root of path jerk divided by the magnitude of the
third derivative, with no extra restriction for zero magnitude. Programmed,
static, curvature and axis caps remain uniform. Build the conservative
baseline first. With sampled corrections enabled, try the new caps on
uncorrected coupled pieces with at least three stations and more than 0.1%
variation. Newton uses one-sided endpoint caps and integrates its linear
acceleration model to each interior sample on the nearer half. No new
optimization variables are needed.

The scalar transition solver still takes one speed limit, the highest
sampled cap. Reject candidates that exceed local caps at differential
stations or either geometry bracketing a phase endpoint. Retain coupled
checks, repair, materialization and stop proofs. Sampling does not prove
the envelope between stations. The reported piece limit is now a ceiling,
so it cannot reconstruct the envelope by itself.

On shortened adaptive pockets at 100% feed, whole-chain Spatial G64 motion
fell from 158.799000 to 158.642558 s. Of 1,518 junction blend timing pieces,
468 had a reported cap increase over 0.1% and 197 had an entry or exit speed
above the old cap by more than one part per million. A separate trial using
two nearby jerk metrics for the Newton midpoint instead of the worst across
the interval saved another 0.014 s of total planned motion. It is excluded
from the patch and rolling results.

Three alternating Release runs per version on the same shortened program
with rolling Spatial, velocity-targeted smoothing and scaled F words.
Total planned seconds include G64, rapids and fixed commands and exclude
probes, waits and planning. Planning is elapsed time with CSV export off.
Paired values show production then prototype.

| Feed | Total planned program (s) | Saved (s) | Median planning (ms) | Slowest window (ms) |
| --- | ---: | ---: | ---: | ---: |
| 50% | 256.664054 / 256.522562 | 0.141492 | 411 / 418 | 13.8 / 14.4 |
| 100% | 172.635507 / 172.495124 | 0.140383 | 457 / 427 | 37.7 / 31.8 |
| 150% | 162.426589 / 162.348355 | 0.078234 | 417 / 448 | 54.8 / 64.7 |

Motion totals repeated. At 50% feed the prototype retained the baseline
on two of 45 published windows versus one in production. All published
windows accepted Spatial at 100% and 150%. A single rolling pair on
`g64_dense_timing_test.ngc` at programmed feed gave 1.773969 s total
planned motion for both. The small gains and mixed planning times favor
keeping this experimental. The old offline comparison freed blend boundary
states as well, so its gains cannot be attributed to varying caps alone.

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

**Timing-piece policy.** The production planner now targets 350 timing
pieces per rolling prefix. It counts one per spline knot interval and one
per unsplit primitive. An open chain needs 700 before the first search.
The planner looks for a retained line interior or cluster spline knot at
or beyond 350 pieces, reserving at least 350 pieces for the suffix. A
line split leaves part of the line on each side. At chain end the planner
can use a shorter suffix and drains remaining motion before reading the
next message. If no rolling cut succeeds it waits for more geometry or
compiles the ended chain to rest. The target is a workload estimate,
with no minimum execution time or guaranteed upper bound on CPU time.

The producer also publishes pending continuous geometry at an eligible
anchor after accumulating 128 timing pieces, even if nominal time is
short. This changes batching only. The stop proof still uses predicted
duration and the configured lookahead. Infinite lookahead preserves the
diagnostic whole-chain mode.

**Previous baseline.** In [TrajectoryPlanner.h](../src/include/machine/TrajectoryPlanner.h),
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

**Alternative experiment.** Keep the previous policy as a baseline. Compare it
against using accumulated predicted duration for the initial rolling
trigger, retaining the same lookahead and candidate rules. Preserve nominal
duration for diagnostics and existing proof logic. Update the estimate
after both enqueue and rolling splits. Check the retained suffix for
double counting. Start with both 30k feeds, then both adaptive programs,
shortened pockets, Rosette 100k and the full 1.2M at the original feed.
Use the [benchmark settings](program_benchmark.md#rolling-spatial-window-benchmarks).
Alternate runs, hold geometry settings fixed and record the build revision.

**Further work.** If long windows persist, compare a work budget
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

#### Shorter suffix proofs for Zero and Spatial

Zero and Spatial use the jerk-limited stopping time at the attempted cut speed to size the first geometry section, capped at the configured lookahead. Optimized starts with the full lookahead. For path acceleration A, jerk J and speed v, the estimate is `2 sqrt(v/J)` below `A^2/J` and `v/A + A/J` otherwise. The estimate only sizes the probe. Compile the section from the exact boundary to rest with all checks enabled. If it fails, retry the original lookahead section when more geometry is available before reducing speed. Keep the complete retained suffix.

On the same shortened program, three Release runs gave a median 671 ms total planning (32 ms per published horizon), down from 1,002 ms. Median suffix compilation took 62.5 ms across 56 attempts including 33 failures. Short retries increased the number of probes, while the same 40 candidate attempts yielded the same 21 published plans. All 7,778 rows in the timing export matched byte for byte. The tighter-axis regression in `testSuffixStopProof` exercises the longer retry at unchanged speed in both Zero and Spatial.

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
