# Whole-program timing benchmark

From the repository root with NumPy and SciPy installed, run

```sh
cmake --build build --target ngc_simulation_diagnostic
python -B tools/program_benchmark.py g64_dense_timing_test.ngc --mode=spatial --adaptive
python -B tools/test_program_benchmark.py
```

The script copies machine.toml, tool_table.txt and autoload into a temporary
Simulation directory. Use trusted programs that can run unattended. The
diagnostic automatically resumes pauses and uses simulated probe results.

- Rolling uses the normal lookahead with the selected mode (zero, optimized
  or spatial). Both runs use velocity-targeted smoothing.
- Whole Spatial sets infinite lookahead in a second Simulation run. The
  resulting plans are feasible references for complete continuous chains.
  This can require considerably more memory. It measures the effect of
  lookahead when the rolling mode is also Spatial.
- The lower column is a numerical lower bound for the same prepared scalar timing model.
  Each complete rest-to-rest G64 chain gets one relaxed linear program using
  programmed and static feed caps and global path acceleration and jerk.
  It omits coupled geometric and per-axis constraints. The script also applies
  a rest-to-rest S-curve bound at the fastest feed. Increase --divisions from
  its default of 1 for a finer grid at higher cost. The result uses floating
  point dual evaluation and is not a formal certificate.
- The continuous geometric result adds vector and per-axis acceleration
  and jerk constraints to the same scalar model. At each sampled station,
  acceleration is linear in squared speed x and tangential acceleration b,
  with A = tangent * b + curvature * x. For each interval of duration t,
  the change in A must have magnitude at most J * t. The solver adds
  linear projections along violated directions and checks individual axes.
  It uses actual curve derivatives on each side of a join. Motion between
  samples can still violate continuous limits, so the bound can be loose.
  More divisions sample inside each timing piece at higher computational cost.
  This bound assumes continuous pointwise jerk limits on the prepared path.
  Production uses sampled checks and allows some sub-servo exceptions.
  The geometric result therefore cannot certify a production savings ceiling.

Rapids and exact stops use individual scalar S-curve bounds. Fixed time covers
scheduled spindle command holds. Totals reconcile to planned motion seconds,
excluding triggered probes, operator waits, physical spindle delays and
planning CPU time. The savings ceiling includes slack in the relaxation.
Only a faster feasible reference demonstrates attainable savings.

The diagnostic's `planned` field and timing-piece export cover normal
routes. If the executor takes a backup stop while waiting for more motion,
use `window_motion completed_total` to compare completed trajectory time.
It sums the durations of fully executed normal and alternative packets,
including rapids and fixed commands. It excludes triggered probes, waits
and partial packets. Check `supply_rests` when comparing accelerated runs
because playback speed can affect which routes execute.

Both simulations must complete. The script compares prepared piece IDs,
lengths and original feed profiles across rolling cuts, checks single commands
and rejects moving endpoints on whole-chain plans. It does not infer a
whole-program bound from a partial run.

## Rolling Zero on 1002_3d

For solver timing within a full run, use the Release diagnostic in an isolated
Simulation directory. Copy `machine.toml`, `physical_backend.toml`,
`tool_table.txt` and `autoload` there. Use the full
[1002_3d validation fixture](../tools/atomic_planning_validation.py).
Its private copy of `1002_3d.ngc` adds `G10 L2 P1 Z-5` after `N15 G20`
and `G49` before the final `N88265 G53 G0 Z0.` so the tool change and
retract fit the Z limits. Check the resulting `1002_3d.nc` against the
[fixture hash](atomic_planning_validation.sha256). Run the following
command from that directory with the diagnostic on the executable path.

```sh
ngc_simulation_diagnostic 1002_3d.nc 10000 25 --mode=zero --smoother=velocity-targeted
```

Compare `compile all path_tempo_ms` for scalar timing across all attempts.
It excludes the materialization callbacks. The broader `planner_processing`
measurement includes rolling search, both routes and polynomial verification.
Require completion and zero supply rests for this comparison.

For a cut on a retained line, Zero can rule out high speeds before
compiling either route. Let `c` be the cut speed and `u` the lower
speed at the adjacent junction blend. The nearest knot interval supplies
an upper bound `B` on `u` from its peak full geometric jerk coefficient.
For `c > B`, the symmetric transition distance is concave in `u` on
`[0, B]`. Both the triangular and acceleration-limited formulas have
negative second derivatives and match in slope at the crossover.
The minimum distance therefore occurs at zero or at `B`. Invert both
with PathTempo's reachability function and keep the larger speed.
Including zero also covers a stop inside the line. Skip initial halvings
above that bound while retaining the normal prefix and stop proofs.

Three alternating pairs of Release runs on a Ryzen 7 7700X with Clang
22.1.8 gave the following medians. The baseline used NGC `07d4b3b` and
PathTempo `94bf251`. All six runs completed with zero supply rests.

| Measurement | Baseline | With Zero changes |
|---|---:|---:|
| PathTempo time across all attempts | 422.05 ms | 129.34 ms |
| Continuous compilation including PathTempo | 663.71 ms | 311.84 ms |
| Total planner processing | 1,001.75 ms | 602.87 ms |
| Mean planning time per window | 5.298 ms | 3.187 ms |
| Failed rolling probes | 369 | 8 |
| Completed trajectory duration | 807.379872 s | 806.654107 s |

The timing gain includes both faster solves and fewer attempts. To
separate them, a temporary harness replayed the same 742 baseline
requests with 153,521 timing pieces and 2,043,082 differential stations.
It returned the recorded callback results and timed only the in-memory
solves on one CPU. The seven-run median fell from 424.92 to 137.99 ms.
All success and failure outcomes matched. Use the full Simulation runs
for trajectory duration since the replay also includes stop proofs.

The direct three-phase solution and rolling speed bound preserved the
baseline motion time in separate runs. The small motion saving came
from using a checked lower-jerk pair on short curves. Results depend on
geometry and the active constraints.

## Adaptive refinement

Use --adaptive in place of --divisions. The scalar LP runs once on the
coarse grid. For each piece the solver compares whole-chain Spatial time
with the relaxed cell times. A positive difference suggests where more
sampling might help. Differences only guide subdivision, since a planner
can trade time between adjacent pieces.

The geometric LP gets roughly one extra interval per three pieces, with a
minimum budget of one. Each split doubles a piece's interval count up to
eight. The ranking assumes quadratic error decay, so each successive split
of a piece gets one eighth the priority per added interval. The diagnostic
exports eight subdivisions per piece to supply exact sample locations.
Only selected stations enter the geometric LP. The reported geometric solve
time excludes Simulation, geometry export and the scalar solve.

Grid selection is heuristic. The numerical bound still comes from the
LP dual. Compare the geometric totals across runs, since the adaptive
scalar column always uses the coarse grid.

## Investigating the gap

Run python -B tools/program_benchmark.py program.ngc --diagnose-gap to
compare seven LPs per whole G64 chain on the same adaptive grid. The
continuous geometric summary uses the strongest of the first three
results and the scalar bound. The scalar table is unchanged.

1. Solve the original continuous geometric relaxation.
2. Account for time spent accelerating and braking inside each cell.
   At distance s along a cell of length d, squared speed cannot exceed
   min(V^2, x0 + 2As, x1 + 2A(d-s)). Integrate the reciprocal speed and
   add supporting planes in the endpoint squared speeds x0 and x1.
3. Add the jerk-limited time envelope described below.
4. Reconstruct PathTempo's initial velocity caps from the prepared geometry
   at 16 subdivisions per knot interval, including axis limits.
5. Apply Spatial's final piece velocity caps after corrections.
6. Also apply its scalar acceleration caps.
7. Also apply its scalar jerk caps.

Stages 4 through 7 change the problem. They keep the machine vector limits
unchanged. The incremental differences depend on ordering and do not
measure recoverable savings. Local primal timing gaps can be negative
since adjacent pieces trade time. The separate straight-line check holds
Spatial's endpoint velocity and acceleration fixed and integrates the
fastest jerk-limited ramps to and from the speed cap. It skips lines
without sufficient distance for those ramps. It does not test whether
other boundary states would be faster.

### Jerk-limited time envelope

For each end of a cell, measure time s inward. The initial acceleration
B is the entry acceleration or the negative of the exit acceleration.
For a window of length h the distance traveled equals
`h sqrt(x) + integral((h-s) b(s), s=0..h)`, where x is squared endpoint
speed. The two windows together fit within a known minimum cell time,
even when the LP later changes its timing. Allow the intervening motion
to travel at the speed cap V.

The first cut bounds acceleration by B + J s up to a fixed switch, then
by A. The second accounts for the need to reduce acceleration near V.
Add the nonnegative quantity `r (V - speed(h))/2` to the distance with
`0 <= r <= h`. The acceleration weight becomes `h - r/2 - s`. On the
last r seconds it integrates to zero, and integration by parts with
jerk at least -J bounds the weighted integral by `J r^3/12`. On the
earlier portion the weight stays positive, so the first cut's acceleration
bound still works. A tangent upper bound on sqrt(x) makes both distance
inequalities linear. The trial solution only selects window lengths,
switches and tangents. These cuts need no assumed motion interpolant.

### Results with directional headroom

NGC 7951aba, shortened adaptive pockets as described below, 100% programmed
feed, whole-chain Spatial, velocity-targeted smoothing, 10,368 adaptive
intervals. All values are G64 motion seconds, excluding rapids, fixed
commands, probes, waits and computation.

| Model | G64 seconds |
| --- | ---: |
| Original continuous geometric relaxation | 147.310621 |
| Add acceleration and braking envelope | 151.324723 |
| Add both jerk cuts | 151.625053 |
| Also impose Spatial's final scalar speed, acceleration and jerk caps | 156.113830 |
| Whole-chain Spatial trajectory | 158.799000 |

The jerk cuts raised the bound by 0.300330 s. The remaining difference
is 7.173947 s under the continuous geometric relaxation and 2.685170 s
with frozen scalar caps. Neither difference measures attainable savings.
Production checks sampled geometry and permits some sub-servo exceptions.
The numerical dual for the continuous model cannot certify a production
optimality gap.

## Offline dynamic programming reference

Build the Release diagnostic with phase export. Use a trusted Simulation
program as above. The following ranges refer to the shortened adaptive
pockets input without N25870 and N25880. Each range indexes the whole
export from zero, including the first timing piece and excluding the last
index. Keep each search inside one continuous chain. Use one BLAS thread
for the small dense refinement problems.

```sh
cmake --build build --target ngc_simulation_diagnostic
python -B tools/test_spatial_dp.py
python -B tools/spatial_dp.py short.ngc 282:286 2944:2949 3059:3068 --output search.json
python -B tools/spatial_dp.py short.ngc --replay search.json
python -B tools/spatial_dp.py short.ngc 3059:3068 --geometric-cap --output capped.json
```

[The search](../tools/spatial_dp.py) fixes the two outer Spatial states.
At interior boundaries it grids velocity and tangential acceleration,
including Spatial coordinates and a second velocity grid within one eighth
of the speed cap on either side of Spatial. Sizes 5, 9 and 17 are nested.
Each edge traverses one timing piece. The choices are the actual exported
Spatial phases, analytical straight-line ramps with cruise where possible,
and pairs of constant-jerk phases switching at 20%, 35%, 50%, 65% or 80%
of the duration. For fraction f and duration T the middle acceleration is
`2(v1-v0)/T - f a0 - (1-f) a1`. Solve the resulting quadratic distance
equation for both positive times. The search enforces programmed and static
feed, scalar acceleration 10 and jerk 500, coupled path and axis limits.
It does not import Spatial's conservative corrected scalar caps.

Backward dynamic programming minimizes remaining time over those edges.
After cheap rejection tests, validate each winning path and remove failing
edges until the cheapest remaining path passes or the graph disconnects.
This finds the finite graph minimum for the sampled checks. It cannot
certify the continuous optimum. Memory grows rapidly with grid size,
especially for interior retained lines. The optional continuous SLSQP
refinement keeps the same phase counts and can fail or worsen timing.
Save only the faster validated path per grid. Each JSON phase records
duration, starting velocity, starting acceleration and jerk in that order.

Check scalar speed extrema analytically. Check geometry at phase endpoints
and 2,049 equally spaced times per phase using cubic interpolation of 65
geometry samples per timing piece. Replay uses 8,193 times and 129 geometry
samples. Neither check proves continuous feasibility or verifies production
axis-polynomial materialization, stop tails or rolling handoffs.

### Regional results

100% programmed feed, shortened adaptive pockets, whole-chain Spatial
with velocity-targeted smoothing. All values are local G64 motion seconds
with the same outer states. No rapids, fixed commands or planning time.

| Region | Spatial | Grid 5 | Grid 9 | Grid 17 | Best including refinement |
| --- | ---: | ---: | ---: | ---: | ---: |
| Cluster spline 282–285 | 0.091036 | 0.090585 | 0.090585 | 0.090585 | 0.090190 |
| Arc, junction blend, arc 2944–2948 | 0.103639 | 0.103639 | 0.100749 | 0.098850 | 0.097350 |
| Paired blends and three lines 3059–3067 | 4.484827 | 4.379204 | 4.378068 | 4.369908 | 4.369908 |
| Same pair with extra pointwise geometric cap | 4.484827 | 4.426301 | 4.398073 | 4.382630 | 4.382630 |

Every saved candidate passed denser replay. Continuous refinement failed
on the paired region. Four of its original Spatial edges failed the nominal
jerk check on the interpolated geometry, peaking around 503.225 in/s³
against 500. NGC reports a 1% dynamic tolerance. The other regions retained
all original edges. Grid 17 for the uncapped pair used 4,864 states and
933,625 candidate edges after initial screening. One search took 12.4 s
elapsed, excluding export and continuous refinement.

The grid 17 pair traversed each blend from about 0.422 in/s with
acceleration -7.5 in/s² to 0.422 in/s with acceleration +7.5 in/s².
Spatial used about 0.256 in/s at both joins. The isolated geometric
term reached about 765 in/s³ while coupled path jerk stayed below
485 in/s³ on the blends. Adding the isolated pointwise cap cost 0.012722 s
on that grid. The comparison covers one region, with no whole-program
savings estimate. Avoid adding the overlapping individual blend results.

## Reconstructing the relaxed motion

Run the following with a fresh CSV filename. The diagnostic uses whole-chain
Spatial and excludes everything outside G64 motion.

```sh
python -B tools/program_benchmark.py program.ngc --reconstruct cells.csv
```

The [reconstruction tool](../tools/reconstruct_bound.py) exports the final
LP solution on the jerk-envelope grid and then solves the same problem with
two additional necessary conditions. Each mode has one row per LP cell,
including the two extra rest-end subdivisions when present. Sum `seconds`
within one mode for the primal duration. The `piece_*` comparisons repeat
within a timing piece. Count each (plan, piece_index) once. The dual is
reported separately and the last primal may still violate pending cuts.

For each cell, fit a quintic distance polynomial through both endpoint
positions, speeds and accelerations. Sample it at 129 equally spaced times.
Use the chain rule with cubic interpolation of the 17 exported derivative
samples per timing piece. Keep both sides of joins separate. Ratios above
1.00001 count as violations. The CSV records the time of peak coupled jerk
as a fraction of cell time. These checks describe this interpolant only.
They cannot certify motion between samples or establish global optimality.

Two other checks do not depend on the quintic.

- At fixed duration T, acceleration, speed and distance determine three
  moments of the normalized jerk `(1 + jerk/J)/2` on the unit interval.
  A function between zero and one with fixed mass has extreme first moments
  when concentrated at either end. At fixed centroid its smallest second
  moment fills a centered interval. Apply the same test to the complement
  for the opposite inequality. The CSV reports the first failed condition.
- With duration free, bound the earliest possible handoff using speed,
  acceleration and jerk limits and the first-moment inequalities. Inside
  that guaranteed time, bound speed from both ends using maximum positive
  and negative jerk. Check for unavoidable overspeed or reversal, and
  integrate the positive minimum speed over disjoint end windows. If
  that travel exceeds the cell length, adding time cannot help without
  changing the boundary states. These are numerical exclusion tests
  under the scalar model. Passing them leaves feasibility undecided.

For cells still in contention, try the original time and 49 logarithmically
spaced increases from 0.0001% through 100%. The first passing quintic gives
`sampled_seconds`. Blank means no candidate found or the boundary states
were excluded. This search cannot determine minimum repair time.

The second LP reserves speed for unavoidable acceleration over fixed
windows no longer than the minimum cell time. It also tightens the mean
acceleration constraint. The acceleration is bounded above by a tent
of slopes +J and -J from the endpoint accelerations. Spatial averaging
weights time by speed/distance, at most V/d. Even concentrating this
weight around the tent peak leaves mean absolute time offset at least
d/(4V). Subtract Jd/(4V) from the peak and repeat for negated acceleration.
Neither cut relies on a failure of the chosen interpolation.

### Reconstruction results

Shortened adaptive pockets at 100% programmed feed, whole-chain Spatial
158.799000 s G64 motion only. The 10,368 adaptive intervals produced
10,370 LP cells. The failure columns overlap.

| LP mode | Numerical lower bound (s) | Fixed-time scalar jerk failures | Fixed states excluded at every duration | Sampled quintic coupled jerk failures |
| --- | ---: | ---: | ---: | ---: |
| Jerk envelope | 151.625053 | 6,548 | 6,191 | 7,908 |
| Additional reachability cuts | 151.841924 | 6,334 | 6,278 | 7,338 |

In the first LP, 4,821 cells forced overtravel and 1,710 forced overspeed,
with 340 in both sets. The time search found longer sampled quintics on
2,377 cells adding 0.745636 s. After the new cuts it found 2,530 adding
0.592863 s. These are partial searches on different subsets. Neither
sum can be added to the dual to obtain a stronger bound or a feasible plan.

| Geometry | Spatial G64 (s) | First LP primal (s) | Second LP primal (s) |
| --- | ---: | ---: | ---: |
| Junction blends | 23.682166 | 20.809833 | 20.866701 |
| Retained lines | 53.814167 | 51.758076 | 51.813488 |
| Cluster splines | 69.423699 | 67.748684 | 67.842909 |
| Retained arcs | 11.878969 | 11.308459 | 11.318826 |

On source line 2099 the first LP takes 0.047908 s less than Spatial on
retained line 666. The LP enters and leaves near 0.501 in/s while Spatial
uses 0.256 in/s. Three of the four LP cells on the line and all four
cells in the preceding timing piece have excluded boundary states.
These differences locate optimistic regions. They do not establish
recoverable savings. The additional cuts raise the bound by 0.216871 s
but the optimizer moves to other infeasible states.

## Shortened adaptive pockets results

These earlier results predate directional headroom and the jerk envelope.

The measured Simulation input was a copy of `adaptive_pockets.ngc` without
the two final retracts at N25870 and N25880. The original run encountered
a Z travel limit. This shortened input is for offline timing only.
The totals include 12.989794 s of rapids and fixed commands. Both probes
are excluded. The continuous chain has 7,776 timing pieces.

| Timing model | Planned seconds |
| --- | ---: |
| Rolling Spatial | 173.575178 |
| Whole-chain Spatial | 172.728966 |
| Adaptive geometric lower bound | 160.305541 |
| Uniform geometric lower bound, two divisions | 160.318040 |

The adaptive and uniform LP runs took about 21 and 46 seconds respectively,
including the scalar solve and excluding Simulation. Removing rolling cuts
saved 0.846212 s. The 12.423425 s between whole-chain Spatial and the
adaptive bound includes relaxation error.

| Successive diagnostic assumptions | G64 seconds only |
| --- | ---: |
| Original adaptive geometric LP | 147.315747 |
| Add acceleration and braking envelope | 151.324885 |
| Apply initial geometric speed caps | 155.202251 |
| Apply final corrected speed caps | 155.415158 |
| Apply final scalar acceleration caps | 155.559769 |
| Apply final scalar jerk caps | 155.747719 |
| Whole-chain Spatial | 159.739172 |

The envelope alone closed 4.009 s of the original gap. Initial speed caps
raised the bound by another 3.877 s and later speed corrections by 0.213 s.
All 113 retained lines with room to cruise matched the analytical time
within 1e-12 s for their fixed boundary states.

## Local direct optimization

Use --probe-line N for junction blends starting on source line N or
--probe-blends results.csv to compare every junction blend in a new file.
Rebuild ngc_simulation_diagnostic first. All three variants hold Spatial's
entry and exit states fixed and retain programmed and static feed limits,
original scalar acceleration and jerk limits, and coupled dynamics checks.

- Frozen uses Spatial's final per-interval speed caps.
- Varying enforces |q'''| v^3 <= J at sampled positions. The coupled
  acceleration check already limits normal acceleration.
- Coupled omits the separate geometric jerk cap, allowing cancellation
  between terms in the coupled jerk equation.

The probe requires the fixture path limits and nonbinding axis limits.
It interpolates path derivatives from 65 samples per knot interval and
checks 2,049 points per phase. Candidates have not passed NGC execution
compilation or continuous verification. All modes start with four
constant-jerk phases per knot interval and retry failed solves with two,
then three. Status records the successful phase count or the last failure.
Only blends solved in all three modes contribute to matched totals.

On the shortened adaptive pockets program, 499 of 506 blends solved in
all three modes. Matched durations were 23.179927 s Spatial, 22.959749 s
frozen, 22.729452 s varying and 22.633643 s coupled. A separate two-phase
comparison on 494 matched blends saved 0.226903 s from frozen to varying,
close to the 0.230297 s in the main experiment. These fixed-boundary tests
exclude changes to adjacent motion and cannot establish whole-program savings.

## Joint optimization with neighboring motion

Run `python -B tools/program_benchmark.py program.ngc --probe-regions regions.csv`
with a new output filename. Each candidate includes one junction blend and
the retained line or arc on each side, all in the same whole-chain plan.
The CSV uses half-open timing piece indices across the whole run. Outer
velocity and acceleration stay fixed. The fixed variants also hold the
blend's entry and exit states at Spatial's values. The free variants
optimize both states. All modes use two phases per timing piece, except
that cruising lines start with analytical ramp and cruise phases. The
optimizer may change their durations and states. The same fixture limits
and sampled validation caveats apply as for the blend-only probe.

On the shortened adaptive pockets program, 496 of 506 blends had two
retained neighbors. Of these, 382 solved in all five modes. Taking the
earliest finishing available region repeatedly gave 265 nonoverlapping
comparisons chosen independently of the duration gains.

| Internal states and limits | Matched duration (s) | Savings if slower candidates are skipped (s) |
| --- | ---: | ---: |
| Spatial | 35.376155 | 0 |
| Fixed, frozen | 35.534422 | 0.017256 |
| Free, frozen | 35.145743 | 0.290226 |
| Fixed, coupled | 35.321996 | 0.198778 |
| Free, coupled | 34.757304 | 0.677948 |
| Free, varying | 34.767632 | 0.667619 |

Free states beat fixed states in 261 of 265 coupled comparisons, reducing
the matched total by 0.564692 s. With free states, varying the geometric
speed cap came within 0.010328 s of the coupled result. This comparison
excludes every region where any solver failed. The two-phase model can
also be slower than Spatial.

A separate weighted interval scheduling pass maximizes the total positive
gain for each mode over its own successful regions. Free coupled solved
469 of 496 and selected 286 disjoint candidates saving 0.940587 s relative
to Spatial. Do not add those savings to the matched or blend-only totals.
The candidates still require production compilation and verification.

## Rosette short-entity streaming benchmark

On December 14, 2026, a Windows Clang Release build with bounded short-entity
reconstruction, PathTempo `55547dd` and Ruckig `1be60cc` completed the
1,200,000 relief moves in the local simulation fixture `Rosette-1200k.nc`.
The original file SHA-256 is
`d78be3345fc64e5572c47eda929904b012bbbe26e3ea59b459b45920e0f54464`.

The local metric file now includes `G64 P0.127` immediately after the
units line. Its SHA-256 is
`21e55b3ee439459f80e2834cb13ffbe434a8718ba054d8ca53f5bf4d30995f38`.
Skip the insertion below when starting from that version. The coordinate
translations are still needed for the isolated Simulation fixture.

For reproduction, copy the repository's machine.toml, tool_table.txt and
autoload directory into an isolated Simulation directory. In a copy of the
absolute metric input insert `G64 P0.127` after `G21 G17 G90 G94` for a
0.005-inch tolerance. Translate explicit Y words by +75 mm and Z words by
-10 mm to fit the configured travel, keeping the initial machine position
at zero. Leave the plunge at F300 and the relief at F3600 mm/min. Use
100% feed, five seconds of rolling lookahead and the default machine limits.
Run the following from that directory with the Release executable on PATH.

```text
ngc_simulation_diagnostic run.nc 86400 50 --smoother=velocity-targeted --mode=spatial
```

Each row is a single simulation. Prefixes keep the plunge and the indicated
number of relief moves, then retract to Z-5 mm and end with M30. Planned
time includes the three rapids. Geometry and planner columns are elapsed
processing times. Window columns measure continuous planning calls.

| Relief moves | Planned (s) | Geometry (s) | Planner (s) | Average window (ms) | Worst window (ms) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1,000 | 10.229277 | 0.047 | 0.018 | 9.080 | 17.555 |
| 10,000 | 77.598923 | 0.414 | 0.148 | 49.207 | 76.695 |
| 100,000 | 583.824635 | 4.339 | 1.447 | 57.863 | 79.733 |
| 1,200,000 | 4720.528251 | 33.071 | 13.750 | 59.524 | 83.918 |

For the full file, G64 motion including the plunge accounted for approximately
4718.602534 s. A separate exact-stop simulation of the three rapid distances
(5 mm Z, 75 mm Y and 8.4198 mm Z) measured 1.925717 s. Fixed commands
added zero time. Planned time excludes processing and diagnostic overhead.
Spatial accepted all 231 published windows, with 2,257 iterations and 3,255
repairs. All 230 rolling candidates passed both probes. The best window
took 0.442 ms. End-to-end wall time was 1083.19 s including interpretation,
presentation, accelerated playback and diagnostic output. The observed
process working set reached 5.23 GiB. Only the reconstruction window is
bounded by the source count. The interpreter and presentation history still
retain program-sized data. Other builds and tests ran during part of this
measurement, so these times are descriptive and do not establish a bound.

## Rolling Spatial window benchmarks

The December 14, 2026 runs used the Windows Clang Release working tree
based on NGC `9cf9034` **with the local short-entity streaming changes**.
Checking out that commit alone will omit the changes. The [Rosette setup](#rosette-short-entity-streaming-benchmark)
above gives the dependency pins and diagnostic command. Use the same
isolated Simulation setup, rolling Spatial, velocity-targeted smoothing,
five-second lookahead, 0.005-inch tolerance and no CSV export throughout.
The positional argument `50` accelerates simulation playback. All feeds
were programmed directly at 100% override.

Planning and geometry figures are elapsed processing times. The window
timer covers the successful continuous planning call, including candidate
search, suffix proofs, compilation and finalization. Total planner time
also includes other planning work, including unsuccessful searches that
return without publishing. Geometry preparation is timed separately.
Planned program seconds exclude planning, triggered probes, operator waits
and physical spindle delays.

### Adaptive programs

Run three repetitions of each input, substituting its filename for
`run.nc`. Both unmodified files encountered simulated Z travel limits.
Use offline copies and preserve the original inch feeds and `G64 P0.005`.

- **Adaptive** uses `adaptive.ngc` with `G10 L2 P1 Z-5` after N15 and
  `G49` before N8265. Its programmed feeds are 20 and 80 in/min.
- **Pockets** uses `adaptive_pockets.ngc` with `G49` before N25880.
  Its programmed feeds are 40, 72 and 80 in/min.
- **Shortened pockets** starts from the original `adaptive_pockets.ngc`
  and removes N25870 and N25880 only, preserving M5 and M30. This matches
  the [historical input](#shortened-adaptive-pockets-results).

| Input | Windows/run | Median planner (ms) | Mean window (ms) | Max window (ms) | Median geometry (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Adaptive | 26 | 396.214 | 15.124 | 21.160 | 333.532 |
| Pockets | 21 | 400.781 | 18.842 | 26.495 | 938.857 |
| Shortened pockets | 21 | 399.086 | 18.953 | 25.168 | 938.440 |

All nine simulations completed. Spatial accepted every published window.
Means use all windows across repeats, including terminal windows. Maxima
are the slowest observed across all repeats. The [earlier 100% run](spatial_planner_integration.md#directional-speed-headroom-in-spatial)
on shortened pockets reported 462 ms median and 52.8 ms maximum. Different
builds and run conditions prevent attribution to a single change.

### Rosette feed comparison

Use the first 30,000 relief moves from the translated Rosette copy.
Keep the initial rapids and F300 plunge, then append `G0 Z-5` and `M30`
after relief move 30,000. Change only the relief F word. Run in the order
3600, 1828.8, 1828.8, 3600 mm/min. This tests programmed feed selection
before planning. No live override occurred.

| Relief feed | Windows/run | Timing pieces/window | Mean planner (ms) | Mean window (ms) | Max window (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| 3600 mm/min (141.73 in/min) | 8 | 988.25 | 406.853 | 50.828 | 76.315 |
| 1828.8 mm/min (72 in/min) | 16 | 494.13 | 423.809 | 26.473 | 40.294 |

Each run published 7,906 timing pieces. Lowering feed nearly halved
window cost while total planning time rose about 4%. Average planning
cost per timing piece was about 51 and 54 microseconds respectively.
The higher feed saved no motion time on this prefix. Feed can also affect
velocity-targeted fitting and rolling boundaries, so equal piece counts
alone do not prove identical prepared curves or a universal cost law.

| Input | G64 (s) | Rapids and fixed commands combined (s) | Total planned (s) |
| --- | ---: | ---: | ---: |
| Adaptive | 193.555 | 14.495 | 208.050160 |
| Pockets | 160.411 | 13.734 | 174.144633 |
| Shortened pockets | 159.474 | 12.990 | 172.463981 |
| Rosette 30k at 3600 mm/min | 213.480 | 1.929 | 215.408704 |
| Rosette 30k at 1828.8 mm/min | 213.222 | 1.929 | 215.151005 |

G64 seconds sum the verified durations in the published `PLAN` lines.
The remaining planned time combines rapids and fixed commands, which
these logs did not time individually. Rosette has no fixed command holds.

### Work per published window

These means use the first full adaptive runs and the single **full**
Rosette run. The logged plan count matched the published count in each.
Timing pieces are planner inputs after spline knot subdivision. Execution
markers track command activation.

| Input | Timing pieces | Execution markers | Correction passes | Planned G64 seconds |
| --- | ---: | ---: | ---: | ---: |
| Adaptive | 185.85 | 63.12 | 6.35 | 7.44 |
| Pockets | 369.57 | 245.90 | 6.67 | 7.64 |
| Rosette 1.2M | 924.88 | 5194.81 | 8.33 | 20.43 |

The full Rosette run averaged 59.524 ms and peaked at 83.918 ms.
For similar source density, path distance can help predict work. Across
programs, measure timing pieces, markers and correction passes directly.
The [next experiment](spatial_planner_integration.md#window-latency-and-feed-override)
compares window selection policies at unchanged programmed feeds.

Local artifacts, if still present, are in `build/adaptive-spatial-check/`
(`adaptiveFull-*`, `pocketsFull-*`, `pocketsShort-*`) and
`build/rosette-spatial-005/` (`prefix1200000.log` and `compare0.log`
through `compare3.log`). The original Rosette input is untracked.

### Timing-piece window comparison

These paired Windows Clang Release runs use the same Simulation inputs
and options as the rolling benchmarks above. Each pair gives the previous
nominal-duration policy followed by the 350-piece policy, one run each.
Both builds used the working tree based on NGC `8894e17` and PathTempo
`55547dd`. Each Rosette input contains the first 30,000 relief moves
with the original plunge and a final retract. Only the relief feed changes.
The dense line fixture uses G20, G64 P0.00001 and F180, followed by
2,100 absolute G1 moves along X in 0.0001-inch increments and M30.

| Input | Windows | Mean window (ms) | Max window (ms) | Total planning (ms) | Planned program (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Rosette 3600 mm/min | 8 / 23 | 59.16 / 23.70 | 89.10 / 36.40 | 474 / 545 | 215.192 / 215.668 |
| Rosette 1828.8 mm/min | 16 / 23 | 30.51 / 22.72 | 46.60 / 27.16 | 489 / 523 | 214.934 / 215.160 |
| Adaptive | 26 / 14 | 16.73 / 29.93 | 28.26 / 44.37 | 436 / 420 | 208.050 / 207.767 |
| Pockets | 21 / 22 | 21.67 / 25.57 | 27.40 / 37.83 | 456 / 564 | 174.145 / 174.094 |
| Dense line | 1 / 24 | 228.66 / 18.49 | 228.66 / 22.84 | 229 / 444 | 1.274 / 1.044 |

Both Rosette feeds produced 22 prefixes of 350 pieces and a final 206.
Mean latency became much less sensitive to feed, at a cost of more total
planning and slightly longer motion. Adaptive reached 478 pieces and
Pockets reached 456 because eligible cuts can occur later. Both recorded
higher maximum latency. These observations do not establish a deadline.

The dense line had 23 accepted rolling cuts plus the terminal window.
The sampled diagnostic printed only 23 PLAN lines. Its middle windows
typically supplied about 42 ms of motion. Earlier trials ran out of queued
motion. The final planner estimates the distance to accelerate and stop
before trying short line handoffs, then compiles both sides for verification.
Accelerated Simulation also checks rolling supply at mid-batch refills.
Five additional 1x runs and three additional 50x runs completed without
underrun. Physical Machine performance was not measured.

### Rolling Spatial on 1002_3d.ngc

Linux Clang 22.1.8 Release on a Ryzen 7 7700X. The baseline used NGC
`bcb78e9` and PathTempo `4bc4b55`. In a temporary Simulation directory,
copy `machine.toml`, `physical_backend.toml`, `tool_table.txt` and
`autoload/`. As in the repository's validation fixture, insert
`G10 L2 P1 Z-5` after `N15 G20` and `G49` before `N88265` in a copy
of the program to keep the approach and final retract within Z travel.
Use the programmed feed, default rolling lookahead and this invocation
from the temporary directory with each build on PATH in turn.

```sh
ngc_simulation_diagnostic 1002_3d.ngc 86400 50 --mode=spatial --smoother=velocity-targeted
```

The rolling search estimates speed from the largest sampled full
geometric jerk coefficient on each adjacent junction blend. It reserves
5% of that speed for coupled motion and uses the zero-acceleration
S-curve distance inverse to estimate how fast the line can be traversed
at the cut. The reserve is empirical. The compiler still verifies the
prefix and a complete stop from the same boundary.

For short curved timing pieces Spatial can try two equal-duration cubic
phases before the general transition solver. With fixed endpoint speeds
and scalar jerk magnitude bounded by J, the speed lies below the chord
between the endpoints plus J t (T - t) / 2. The distance therefore cannot
exceed T (v_start + v_end) / 2 + J T^3 / 12. If that bound at 99% of the
trial duration falls short, a general solve with the same endpoint states
cannot save 1% of the trial time. The shortcut still requires scalar and
sampled coupled checks. The bound applies to one transition with fixed
endpoints and says nothing about global optimality.

Three alternating runs per build with CSV output off. Planning and
PathTempo times are elapsed medians. PathTempo is part of planning and
includes unsuccessful attempts. The slowest window row gives the median
of each run's maximum. Separate CSV runs split planned time by motion type.
Planned totals exclude triggered probes, operator waits and computation.

| Metric | Baseline | Updated |
| --- | ---: | ---: |
| Planning (ms) | 1,908.1 | 1,156.4 |
| PathTempo (ms) | 1,029.3 | 737.5 |
| Slowest window (ms) | 24.8 | 20.4 |
| Failed suffix proofs | 370 | 7 |
| Failed prefix proofs | 3 | 1 |
| Published Spatial repair rounds | 807 | 1,488 |
| G64 motion (s) | 765.818617 | 762.861876 |
| Rapids (s) | 19.551055 | 19.551055 |
| Fixed commands (s) | 0.000004 | 0.000004 |
| Planned total (s) | 785.369676 | 782.412935 |

The new cuts required more local repair rounds. Fewer rejected rolling
attempts, cheaper short transitions and faster polynomial extrema checks
reduced overall planning time. These results cover this Simulation
fixture only.

Adding `--time-law-distribution=run` for the separate CSV runs yielded
65,269 timing pieces per build with matching lengths, prepared kinds,
source lines, programmed feeds and static speed caps. The sum of their
durations plus the single commands matched each reported planned total
within one microsecond.
