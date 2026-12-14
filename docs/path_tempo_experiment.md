# Coordinated trajectory timing in PathTempo

For current NGC comparisons, see the [Spatial handoff](spatial_planner_integration.md)
and [whole-program timing benchmark](program_benchmark.md). The earlier
four-spline lower bounds used the planner's piecewise limits. Their small
gaps do not establish optimality on a complete G-code program.

On a 7,759-piece path at normal feed, optimizing overlapping groups of pieces
cut planning time from **395 to 293 ms** and planned motion from **164.45 to
161.78 s**. Keeping the full local search before the group pass shortened
motion to **160.76 s** at a planning cost of **467 ms**.

These results compare three experimental versions of optimized mode. The
[standalone experiment](../tools/path_tempo_experiment.py) builds a private
copy of PathTempo at revision `253c046`. NGC still uses the unmodified
submodule. The opening comparison covers one geometry dataset.
The [straight-line benchmark](#straight-line-optimality) measures the gap
to a known global optimum as subdivision increases.

## What the comparison measures

| Output label | Mode | Local refinement | Coordinated pass |
|---|---:|---|---|
| `ramp` | 8 | Up to six sweeps per stage | None |
| `group` | 11 | One sweep per stage | Yes |
| `full` | 12 | Up to six sweeps per stage | Yes |

Compare **full with ramp** to isolate the effect of coordinating boundaries.
Compare **group with ramp** to see whether the group pass can replace most of
the local search. A group must improve its incoming trajectory, but the
single-sweep variant starts from a different trajectory. It can therefore
finish slower than ramp on other paths.

## Results

Each row uses the same [continuous path](../path_tempo/examples/data/continuous_path.txt)
with a different velocity scale or limits. A is path acceleration in in/s²
and J is path jerk in in/s³. Planning times are medians of three Windows
Release runs, with the middle run reversing the order. Motion time is the
sum of the scalar cubic durations. It excludes machine and controller overhead.

| Feed scale | A | J | Ramp ms | Group ms | Full ms | Ramp motion s | Group motion s | Full motion s |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1.00 | 10 | 500 | 395 | 293 | 467 | 164.45 | 161.78 | 160.76 |
| 1.00 | 5.1 | 101 | 482 | 375 | 609 | 255.02 | 238.16 | 234.94 |
| 1.50 | 10 | 500 | 438 | 337 | 543 | 156.69 | 152.33 | 150.99 |
| 0.50 | 10 | 500 | 133 | 117 | 150 | 245.31 | 245.06 | 244.94 |
| 0.85 | 7 | 275 | 431 | 292 | 516 | 198.74 | 194.00 | 193.21 |
| 1.25 | 20 | 800 | 470 | 303 | 545 | 135.07 | 130.41 | 128.99 |
| 1.00 | 4 | 70 | 492 | 375 | 618 | 286.43 | 267.28 | 263.67 |

The largest gain came at A = 4 and J = 70. The full pass saved 22.76 s
of motion for 126 ms more planning than ramp. At half feed it saved only
0.37 s. These measurements suggest testing group timing first on paths
where jerk limits constrain motion across many short pieces.

## Why coordinate boundaries?

Local refinement changes one boundary while keeping both neighbors fixed.
A faster trajectory can require changing several boundary velocities and
accelerations together. An isolated change may violate the jerk limit even
when a coordinated change fits.

The experiment keeps the geometry and its piece boundaries fixed. It
temporarily removes the internal timing constraints, solves one scalar
motion, then recovers the internal states from that motion.

1. Visit overlapping windows of 32, 16, 8, 5, 3 and 2 pieces, largest first.
   Advance by `max(1, floor(width / 5))` pieces. For each width, sweep forward
   at the common limits and backward with an acceleration and jerk factor
   of 0.8 to leave room for geometric effects.
2. Fix velocity and acceleration at both outer endpoints. Start with the
   minimum limits across the group. Allow the acceleration bound to cover
   the fixed endpoint accelerations. For windows of six pieces or fewer,
   allow the trial speed cap to cover both endpoint speeds. Each original
   piece must still satisfy its own limits.
3. Skip the solve if even cruising at the trial speed cap cannot improve
   the current duration. Otherwise ask Ruckig for one motion across the
   sum of the piece lengths.
4. Invert scalar position at each original boundary to locate the cut time.
   Split the cubic there and preserve the original piece ID. For a cut at
   time `t` and a piece starting at group distance `s`, the new coefficients
   in local time are `position(t) - s`, `velocity(t)`, `acceleration(t) / 2`
   and the unchanged cubic coefficient. This preserves the jerk phase.
5. Check the reconstructed pieces before replacing any part of the group.
   Require a duration saving greater than `1e-8` seconds. A rejected window
   leaves the incumbent motion intact.

## Shared analytical search

All three variants use the same earlier improvements to the
[PathTempo algorithm](../path_tempo/docs/path_planner_algorithm.md).

- **Reject impossible trials early.** Integrating the acceleration envelope
  `min(A, a + J*t, b + J*(T - t))` bounds velocity gain for endpoint
  accelerations a and b. Inverting the upper or reflected lower envelope
  gives a minimum time for the velocity and acceleration change. Integrating
  lower speed bounds over the first and last halves of that minimum time
  gives a necessary distance check for monotone motion.
- **Predict a boundary change.** Integrate the two jerk ramps and any
  acceleration plateau. The plateau case reduces to a quadratic. The
  triangular case uses up to three Newton updates. If w is the predicted
  exit speed, p the peak acceleration and d the final ramp time, the
  fixed-distance sensitivity is `dw/db = d - p*d²/(2*w + J*d²)`. The
  tighter prediction from the two neighboring pieces guides the first
  trial. The solver still checks feasibility and compares durations.
- **Leave room for refinement.** Seed at 75% of the acceleration limit and
  retain 30% of a failed proposal's weight during repair. For a sampled
  correction factor f, divide acceleration by `f²` and jerk by `f⁵`.
  Reduce the speed cap by f only on the third and later violations of that
  piece. These settings are experimental tuning choices.

### Half-feed convergence

At half feed the original correction lowered the speed cap on a violating
piece. That forced a cruising neighbor to change speed and introduced a
new jerk violation. The correction moved through the path one piece per
pass. The reference hit its 128-pass limit. Raising the diagnostic limit
to 256 revealed that it needed 188 passes. Deferring speed reduction
brought this to 10 passes in mode 5. The ramp settings brought it to five,
before any group optimization runs.

## Reproduce the experiment

Use the repository's Windows Ninja Release build with Clang, Python and
the PathTempo submodule initialized. Run from the NGC root with Python
assertions enabled.

```powershell
cmake --build build --target path_tempo_tests path_tempo_continuous_path_example -j 8
python tools/path_tempo_experiment.py --extra --trace
```

The default run covers the first four rows. `--extra` adds the last three.
`--trace` writes half-feed correction traces for modes 0, 5 and 8.
`--extended` adds earlier comparison modes outside the half-feed case.
The output reports planning and motion in seconds, correction passes,
speculative solve counts and accepted groups over attempted group solves.
Overlapping windows can revisit the same piece.

The script instruments source copies under `build/path_tempo/experiment/`.
A private copy of `Planner.h` gives the experimental planner access to
assemble cut transitions. The script depends on the current C++ source
layout and Windows build artifacts. Recheck its insertion points after
updating PathTempo.

## Spatial-domain experiment

Run `python tools/path_tempo_experiment.py --spatial --extra` with the same
build. This uses `build/path_tempo/spatial/` and compares five ways to seed
the coordinated pass. All five retain baseline correction and group timing.

| Label | Local sweeps per stage | Spatial seed | Two-phase fallback |
|---|---:|---|---|
| `group` | 1 | No | No |
| `control` | 0 | No | No |
| `seed` | 0 | Yes | No |
| `pair` | 0 | No | Yes |
| `spatial` | 0 | Yes | Yes |

Compare `control` with `group` to measure the cost of local refinement.
Compare `spatial` with `pair` to isolate the spatial solve when the
two-phase fallback is available.

The following medians compare the variants in the same run. The spatial
seed itself took 19–20 ms, included in the last timing column. At normal
feed the control took 230 ms to plan 162.09 s of motion. Removing local
sweeps explains most of the planning savings. Adding the spatial seed to
the two-phase variant shortened motion in every row.

| Feed scale | A | J | Group ms | Pair ms | Spatial ms | Group motion s | Pair motion s | Spatial motion s |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1.00 | 10 | 500 | 296 | 216 | 228 | 161.78 | 161.88 | 161.08 |
| 1.00 | 5.1 | 101 | 376 | 286 | 297 | 238.16 | 239.54 | 236.53 |
| 1.50 | 10 | 500 | 337 | 254 | 276 | 152.33 | 152.43 | 151.49 |
| 0.50 | 10 | 500 | 121 | 93 | 128 | 245.06 | 245.19 | 244.92 |
| 0.85 | 7 | 275 | 310 | 228 | 245 | 194.00 | 195.52 | 193.28 |
| 1.25 | 20 | 800 | 316 | 230 | 220 | 130.41 | 130.83 | 129.31 |
| 1.00 | 4 | 70 | 372 | 285 | 295 | 267.28 | 268.85 | 265.46 |

### Global proposal

[SpatialSeed.h](../tools/SpatialSeed.h) solves for squared speed `x = v²`
and acceleration at all interior boundaries together. With distance `s`
as the independent variable, `dx/ds = 2a` and `da/ds = j/v`. The objective
approximates the travel-time integral by weighting each interior
`1/sqrt(x)` by half the sum of the two neighboring lengths. The fixed
endpoints at rest are omitted to avoid division by zero. Other endpoint
states retain the existing proposal.

For each piece of length L, freeze the speed in the jerk constraint at
the mean of the two reference speeds from the existing envelope. Use
half the available scalar jerk as a reserve against approximation error.
The following upper bound comes from integrating the acceleration ramps
between endpoint accelerations a and b, clipped at the acceleration limit A.

```text
K = 0.5 * J * L / referenceSpeed
meanAcceleration = (xEnd - xStart) / (2 * L)
excess = max(0, (K + a + b) / 2 - A)
meanAcceleration <= (a + b)/2 + K/4 - ((a - b)²/4 + excess²)/K
```

Negating both accelerations and the mean gives the other bound. A separate
constraint reserves speed headroom to bring acceleration back to zero.
Each piece touches four consecutive variables, so a Newton step uses only
the diagonal and three subdiagonals of the symmetric Hessian. Storage and
work per step are linear in the number of pieces. The experiment uses a
32-step budget, logarithmic barriers and a feasibility line search.
The resulting profile is a proposal. Frozen speeds, the time approximation
and the finite iteration budget preclude an optimality guarantee.

### Recovering time-domain motion

If an optimized trial fails its scalar solve or sampled constraints during
initial validation or repair, try two constant-jerk phases of equal duration
h. For speeds v and w and accelerations a and b, solve the distance equation
and use the velocity and acceleration changes to recover the two jerks.

```text
L = (v + w)*h + (a - b)*h²/3
j = (b - a)/(2*h)
delta = (w - v - (a + b)*h)/h²
firstJerk = j + delta
secondJerk = j - delta
```

The fallback checks scalar extrema, distance, endpoint states and the
existing coupled constraints. Failed attempts still go through local
repair. The combined search is replayed with analytical pruning disabled
and its cubic output must match exactly.

## Updating jerk constraints during the solve

Run `python tools/path_tempo_experiment.py --nonlinear --extra` for the
following comparison. All versions use the two-phase fallback and the
same coordinated pass. `spatial` is the 32-step frozen-speed reference.
`frozen20` gives it the same 20-step budget as the two new models.
`scalar` updates scalar jerk using the current speeds. `coupled` also
includes the full path acceleration and jerk vectors at curved piece
endpoints. Both new models replace the frozen envelope with a specific
acceleration profile, so compare scalar with coupled to isolate geometry.

### Nonlinear model

Assume acceleration varies linearly with distance on each half of a
piece. Integrating `dx/ds = 2a` fixes the midpoint state and the two
acceleration slopes from the four boundary variables.

```text
m = (xEnd - xStart) / (2*L)
aMid = 2*m - (aStart + aEnd)/2
xMid = (xStart + xEnd)/2 + L*(aStart - aEnd)/4
slopeLeft  = 2*(aMid - aStart)/L
slopeRight = 2*(aEnd - aMid)/L
```

Each trial requires positive midpoint squared speed, bounded midpoint
acceleration, and `x*slope² < J²` at the ends of each half, including both
slopes at the midpoint. At each curved piece endpoint, the coupled model
also bounds the squared norms of the following path vectors.

```text
acceleration = q' * a + q'' * x
jerk = sqrt(x) * (q' * slope + 3*q'' * a + q''' * x)
```

Differentiating the squared norms avoids division by speed at rest.
The solver recomputes constraint values and analytical gradients at each
iterate. It uses a positive semidefinite approximation to the constraint
Hessian and shortens a step until the nonlinear slacks are positive.
This is a bounded proposal search. It does not establish optimality.
The final time-domain motion can differ from this spatial profile, so
scalar validation, per-axis and coupled sampling, and repair remain active.

### Comparison on the example path

Each cell gives median planning time in milliseconds followed by planned
motion in seconds. The iteration budget was selected using this dataset.

| Feed scale | A | J | Spatial | Frozen20 | Scalar | Coupled |
|---:|---:|---:|---:|---:|---:|---:|
| 1.00 | 10 | 500 | 229 / 161.08 | 207 / 160.95 | 232 / 161.09 | 221 / 160.59 |
| 1.00 | 5.1 | 101 | 303 / 236.53 | 257 / 235.16 | 290 / 236.05 | 270 / 233.21 |
| 1.50 | 10 | 500 | 280 / 151.49 | 258 / 151.70 | 270 / 151.51 | 252 / 150.10 |
| 0.50 | 10 | 500 | 131 / 244.92 | 122 / 245.00 | 133 / 245.03 | 141 / 245.14 |
| 0.85 | 7 | 275 | 245 / 193.28 | 209 / 192.99 | 239 / 193.27 | 227 / 192.35 |
| 1.25 | 20 | 800 | 224 / 129.31 | 213 / 129.42 | 238 / 129.47 | 226 / 128.91 |
| 1.00 | 4 | 70 | 304 / 265.46 | 260 / 263.91 | 297 / 264.89 | 272 / 261.68 |

The coupled model shortened motion in six rows compared with either
frozen model. It planned faster than the 32-step version in five rows and
faster than the 20-step version in one. Half feed regressed on both measures.

[SpatialSeedTest.cpp](../tools/SpatialSeedTest.cpp) checks the new piece
barrier gradients against centered differences and exercises a constant-speed
case where geometric jerk alone rules out a proposal. The harness also
replays both new searches with analytical rejection disabled and compares
the emitted cubic coefficients.

## Two-phase duration experiment

Run `python tools/path_tempo_experiment.py --duration --extra` with the
same Release build. This compares the coupled proposal with three variants.
The production planner is unchanged.

* **Duration** replaces station quadrature with the exact time of the
  two-phase interpolant used during repair. It keeps 20 iterations.
* **Adaptive** stops after two consecutive accepted steps that each change
  predicted time by less than 2% and take at least 10% of the Newton step.
  The cap is 28 iterations. This heuristic measures diminishing changes,
  without certifying optimality.
* **Temporal** also replaces the spatial acceleration and jerk estimates
  with the interpolant's midpoint acceleration and two constant jerks.
  It evaluates coupled constraints at the piece endpoints and bounds
  speed throughout both halves using quadratic Bézier control values.
  This bound can exclude feasible curves.

For length L, speeds v and w, and accelerations a and b, define

```text
u = (v + w)/2
c = (a - b)/3
s = sqrt(u² + c L)
h = L/(u + s)
T = 2h
dh/du = -h/s
dh/dc = -h²/(2s)
```

Differentiating again gives the local time Hessian. Each term still
touches only four variables, preserving the banded solve. Trials with
nonpositive discriminant are rejected. This time is exact for two equal
jerk-phase durations. Ruckig, repair and group retiming can all produce
different motion. In particular the interpolant cannot represent a long
cruise between short ramps.

### Results

Totals across the seven example-path settings above, summing median
planning times from three runs per setting. Repair entries count pieces
queued at the start of each repair round, including repeat visits.

| Model | Planning (s) | Motion (s) | Iterations | Repair entries |
| --- | ---: | ---: | ---: | ---: |
| Coupled | 1.6040 | 1371.976 | 140 | 5531 |
| Duration | 1.6755 | 1375.971 | 140 | 3615 |
| Adaptive | 1.6516 | 1380.075 | 124 | 2780 |
| Temporal | 1.7680 | 1378.039 | 138 | 2004 |

Temporal reduced repair entries by 64% while increasing planning time
by 10% and motion time by 0.44%. Adaptive at half feed cut planning from
150.3 to 141.0 ms while adding 0.063 s of motion. All three variants
lengthened motion at every example-path setting.

The harness also generates two variable-feed line sequences, a circle
and a helix. All models tied on motion time for the circle and helix.
Coupled was shortest on both line sequences. Keep coupled as the
reference. A useful next measurement is the difference between predicted
and emitted time per piece, split by cruise length and retiming stage.

The standalone checks cover 384 gradient components, the duration
Hessian, and an interior speed peak. Each variant runs the core tests
and must reproduce its cubics with pruning disabled.

## Per-piece time prediction and cruise weighting

Run `python -B tools/path_tempo_experiment.py --timing --extra`. The
unpruned replay writes one CSV per path, setting and model under
`build/path_tempo/timing/`. The timed runs skip these snapshots. The
replay must emit the same cubics as the timed run. Each row describes a
piece on the last correction pass. Predictions use proposed boundary
states after snapping. The three estimates are evaluated on the same
states so their residuals can be compared directly.

* `initial` is the first accepted scalar transition, including a successful
  two-phase fallback. A value of -1 means it failed and has no duration.
* `repaired`, `grouped` and `emitted` are successive durations after
  local repair, group retiming and the whole-path baseline comparison.
  A blank repair delta means no valid initial comparison was possible.
* Errors are predicted minus emitted seconds. Categories separate initial
  failures, initially valid pieces whose time changed in repair, and the
  remaining pieces with or without a constant-speed phase at the cap.
  These categories describe the observed motion. They cannot isolate
  every cause of prediction error.

### What the coupled objective misses

At A = 10, J = 500 and full feed, the coupled solver proposes 7,759
pieces. Its station quadrature assigns each piece half its length times
the sum of inverse endpoint speeds, omitting fixed rest endpoints.

| Category | Pieces | Predicted (s) | Repaired (s) | Emitted (s) | Sum of absolute errors (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Cruise | 1835 | 121.267 | 64.075 | 63.650 | 57.853 |
| No cruise | 5849 | 98.041 | 95.624 | 94.485 | 3.677 |
| Changed in repair | 68 | 6.275 | 2.558 | 2.380 | 3.924 |
| Initially failed | 7 | 0.071 | 0.079 | 0.075 | 0.004 |

Long cruises expose the main error. Slow endpoints get charged for
distance traversed at the cap. Group retiming saved 1.747 s after repair.
The whole-path comparison left that result unchanged.

### Two alternative objectives

**Envelope** integrates the fastest speed allowed by scalar acceleration
and the speed cap alone. With endpoint speeds v and w, length L, cap V
and acceleration limit A, the accelerating and braking curves meet at
peak speed P unless clipped by V.

```text
P = min(V, sqrt((v² + w²)/2 + A L))
T = L/P + ((P-v)² + (P-w)²)/(2 A P)
dT/d(v²) = (1/P - 1/v)/(2 A)
```

The gradient is continuous at cruise onset. The Hessian changes there.
The proposal still uses the nonlinear coupled constraints. This objective
ignores jerk and boundary acceleration in its time estimate. On the
original coupled states it reduced summed absolute error from 65.458 s
to 2.345 s, yet optimizing it caused many more failures in validation.

**Weighted** estimates ramp distance from the fixed zero-acceleration
seed. For each endpoint speed u, set d = V - u. A symmetric jerk-limited
ramp takes 2 sqrt(d/J) when d J <= A² and d/A + A/J otherwise. Multiply
by (V + u)/2 and sum both distances. Add a heuristic margin of 4 V A/J,
then clamp to L to get weight W. The objective uses station quadrature
over W and assigns (L - W)/V to cruise. That constant drops out of the
derivatives. The margin was selected after exploratory trials on the
first two settings. On the original coupled states this estimate had
30.723 s summed absolute error.

### Benchmark

The seven example-path settings used 20 iterations each. Planning times
sum the medians of three runs. Repair entries include repeated visits
across rounds and passes.

| Objective | Planning (s) | Motion (s) | Repair entries |
| --- | ---: | ---: | ---: |
| Coupled | 1.6357 | 1371.976 | 5531 |
| Envelope | 1.8597 | 1379.311 | 136879 |
| Weighted | 1.6882 | 1371.767 | 70627 |

Weighted shortened motion in five settings and regressed most at 150%
feed (+0.795 s). Half feed improved from 245.141 to 245.005 s. On the
four generated geometries it saved 0.022 s on mixed-length lines and
tied on the rest.

Keep coupled as the reference. On the default path, weighted had 559
initial failures versus seven for coupled. Its 3,140 initially valid
pieces affected by repair went from 37.699 to 45.250 s, then back to
38.150 s after grouping. The next useful experiment is to separate
scalar solve failures from coupled-limit rejections and measure which
constraints would have prevented those repairs.

## Midpoint acceleration feasibility

Run `python -B tools/path_tempo_experiment.py --feasibility --extra`.
The three models are the original coupled spatial solver, cruise weighting
alone and cruise weighting with a midpoint acceleration barrier
(`midpointA`). All use 20 iterations. Logged CSV files in
`build/path_tempo/timing/` now include two rejection reasons.

* `primary` records whether the scalar solver failed, the transition passed,
  or a sampled coupled limit rejected it. If several limits fail, the
  diagnostic names the one requiring the largest time scale.
* `recovery` records whether the two-phase interpolant was unused, succeeded
  or failed. A bare velocity, acceleration or jerk label refers to a
  scalar check. A path or coordinate prefix identifies a coupled check.

The CSV describes the final correction pass before local repair.
Replays disable pruning so that a speculative rejection cannot be
mistaken for a failed scalar solve. Repair entries in the benchmark logs
include repeated visits across all correction passes.

### Standard path at full feed, A = 10 and J = 500

| Model | Planning (median of three) | Motion | Failed after interpolation |
| --- | ---: | ---: | ---: |
| Coupled | 222.6 ms | 160.589 s | 7 |
| Weighted | 250.4 ms | 160.565 s | 559 |
| Weighted with midpoint | 215.1 ms | 160.070 s | 29 |

All 7,759 initial scalar solves succeeded in each model. For weighted,
834 transitions failed the sampled path acceleration check and 1,466
failed path jerk. After interpolation, 530 still failed path acceleration.
Slowing just the endpoints of a failed piece by the measured time scale
also changes the transitions on either side. In a preliminary run this
raised the weighted motion time to 161.277 s. That approach was discarded.

Instead, the solver now has an optional constraint inside each curved
piece. Let X and Y be squared endpoint speeds, a and b the endpoint
accelerations, L the piece length and K the largest sampled curvature
magnitude on the piece. With linear spatial acceleration on each half,

```text
midpoint acceleration m = (Y - X)/L - (a + b)/2
midpoint squared speed Z = (X + Y)/2 + L (a - b)/4
slack = pathAcceleration² - m² - K² Z²
gradient = -2 m grad(m) - 2 K² Z grad(Z)
```

The two squared terms come from orthogonal tangential and normal
acceleration. K² is computed once per piece per solve. The barrier
touches the same four variables as the existing jerk constraints.
Using the largest sampled curvature can be conservative. It does not
guarantee feasibility between samples or on a different time law.
The ordinary transition checks remain active. After interpolation the
new model had 27 path jerk and two scalar acceleration failures on this
path, with no remaining path acceleration failures.

### Totals across the seven example-path settings

| Model | Sum of median planning times | Total motion | Repair entries |
| --- | ---: | ---: | ---: |
| Coupled | 1.6290 s | 1371.976 s | 5531 |
| Weighted | 1.7202 s | 1371.767 s | 70627 |
| Weighted with midpoint | 1.6087 s | 1368.873 s | 23921 |

The midpoint variant shortened motion in all seven settings relative
to coupled, by 0.025 s at half feed to 0.788 s at 150% feed. It saved
0.022 s on mixed-length lines and tied on short lines, circle and helix.
The small planning-time difference needs more runs to establish a
repeatable speedup. The midpoint variant still needed more repairs than
coupled. Across the seven final passes, path acceleration failures after
interpolation fell from 2,884 with weighting alone to eight, while path
jerk failures rose from 275 to 416. Midpoint coupled jerk is the next
constraint worth testing.

The standalone test checks 512 gradient components and includes a
curved piece whose endpoints pass while midpoint acceleration exceeds
the limit. All 11 benchmark cases passed the cubic and replay checks.

## Midpoint coupled jerk

Run `python -B tools/path_tempo_experiment.py --midpoint-jerk --extra`
to compare the midpoint acceleration model (`midpointA`) with the same
model plus a coupled jerk barrier (`midpointJ`). Both retain cruise
weighting, 20 iterations and the downstream feasibility checks.

The spatial acceleration slope can jump at the midpoint. For each side,
let r be its slope da/ds and use midpoint acceleration m and squared
speed Z from the preceding section. Scalar jerk is sqrt(Z) r. For each
sample of the piece, form a matrix M with columns q', 3 q'' and q'''.
The six distinct entries of its symmetric Gram matrix G are cached
once per sample per solve.

```text
y = [r, m, Z]
G = transpose(M) M
coupled jerk squared = Z transpose(y) G y
slack = pathJerk² - Z max_samples(transpose(y) G y)
```

Each side uses the sample with the largest value. The gradient follows
from the product rule and the vector 2 G y. At a tie the implementation
uses the first maximizing sample. The same cached products evaluate
the endpoint constraints. Sampling every geometry at the midpoint can
overestimate the jerk there. The barrier guides the proposal and cannot
certify the final trajectory between samples.

The gradient test now covers 640 components. A separate unit-curvature
case has jerk magnitude about 1.682 at the endpoints and 1.698 on one
side of the midpoint. Only the midpoint jerk model rejects a limit of
1.69, and both accept 1.71.

### Results from the paired run

| Scope and measurement | Midpoint acceleration | With midpoint jerk |
| --- | ---: | ---: |
| Standard path, median planning time | 222.9 ms | 235.5 ms |
| Standard path, motion time | 160.070 s | 159.951 s |
| Seven settings, sum of planning medians | 1.6225 s | 1.7149 s |
| Seven settings, total motion time | 1368.873 s | 1367.953 s |
| Seven settings, repair entries across all passes | 23921 | 1299 |
| Seven final passes, unresolved path jerk after interpolation | 416 | 40 |

Motion was shorter in five settings, including a 0.360 s saving at half
feed. At A = 5.1 and J = 101 it grew by 0.202 s, and at A = 4 and J = 70
it grew by 0.043 s. All four generated geometries tied on motion time.
All 11 cases passed the cubic and replay checks.

Initial path jerk rejections actually increased from 15,239 to 19,459
across the seven final passes. The two-phase interpolant recovered more
of them. The spatial solve itself grew from 324 to 456 ms summed across
settings. The reduction in repair work only partly offset this cost.
Keep both variants for comparison. A useful next test is to activate
the additional barrier only where the cheaper model approaches the
coupled jerk limit and verify any omitted constraints before accepting
the proposal.

## Selective midpoint jerk derivatives

Run `python -B tools/path_tempo_experiment.py --selective --extra` to
compare the full midpoint jerk model with selective derivatives. The
first seven settings are shared with the earlier experiments. Three
more settings follow, then the four generated geometries.

Every line-search trial still checks the full midpoint jerk constraint
on both sides. The accepted trial records which sides reached 75% of
the jerk limit in magnitude. Only those sides contribute midpoint jerk
derivatives to the next Newton system. A rejected step cannot leave
stale flags because a successful trial must visit every piece. The
selective variant also rechecks both adjacent profiles before snapping
a boundary to cruise speed. Normal transition validation still runs.

The threshold is empirical. Exploratory trials included 25%, 50%, 75%
and 90%. Dropping barrier terms changes the search direction even when
the proposed states remain feasible. Tests exercise inactive sides,
rejection with both flags off and reactivation on an accepted trial.

| Paired measurement | Full midpoint jerk | Selective |
| --- | ---: | ---: |
| Standard path, median planning time | 235.0 ms | 219.5 ms |
| Standard path, motion time | 159.951 s | 159.876 s |
| Standard path, repair entries | 95 | 182 |
| Seven settings, sum of planning medians | 1.7321 s | 1.6474 s |
| Seven settings, sum of spatial solve medians | 459.7 ms | 387.2 ms |
| Seven settings, total motion time | 1367.953 s | 1367.058 s |
| Seven settings, repair entries | 1299 | 1312 |

The spatial solve took 15.8% less time and total planning took 4.9%
less time across the seven settings. All seven trajectories were shorter,
though one improved by less than a millisecond. The four generated
geometries tied on motion duration.

### Additional settings chosen after fixing the threshold

| A | J | Feed scale | Full planning | Selective planning | Change in motion time |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 8 | 180 | 1.1 | 284.0 ms | 277.8 ms | +0.446631 s |
| 15 | 350 | 0.7 | 199.2 ms | 188.2 ms | +0.000006 s |
| 12 | 650 | 1.4 | 269.0 ms | 254.8 ms | -0.090668 s |

All 14 cases passed the cubic and unpruned replay checks. Selective
derivatives improved planning time on these three additional settings,
but the first row shows a real motion-time regression. These settings
reuse the same example geometry. Keep the full model as the reference
when testing on other paths.

## Straight-line optimality

After the same Release build, run
`python -B tools/path_tempo_experiment.py --optimality`.
The [oracle and generator](../tools/straight_line_optimality.py) write
`build/path_tempo/optimality/optimality.csv`. The zero and original
optimized controls compile the unmodified PathTempo planner. The third
planner uses selective spatial optimization with group retiming. With one
piece there are no interior states to optimize.

All three start and end at rest with zero acceleration and follow the
positive X axis. The limits are V = 2 in/s, A = 10 in/s² and J = 500 in/s³.
Each subdivision preserves direction and feed. An optimal cubic can be
split at any boundary by shifting its time origin. The global optimum
therefore stays fixed. Zero mode additionally forces zero acceleration
at every boundary, so its gap includes the cost of this restriction.

| Profile | Length (in) | Peak acceleration (in/s²) | Peak speed (in/s) | Minimum time (s) |
| --- | ---: | ---: | ---: | ---: |
| Short | 0.001 | 5 | 0.05 | 0.040 |
| Medium | 0.12 | 10 | 1 | 0.240 |
| Long | 1 | 10 | 2 | 0.720 |

### Why the reference is optimal

For a candidate duration T, averaging any feasible velocity curve with
its time reversal preserves distance and all scalar limits. The symmetric
curve has zero acceleration at T/2. Over the first half its acceleration
cannot exceed min(J t, A, J (T/2 - t)). Following that envelope and
reflecting it maximizes distance until the velocity cap binds. With a
cap, positive acceleration also requires v + a²/(2 J) <= V so that it
can unwind before overspeed. Following the fastest rise until this bound
binds, unwinding at -J and cruising gives the maximal first-half speed,
with symmetric braking at the end.

For these limits, the short profile has four equal jerk phases of length
(L/(2 J))^(1/3). Once acceleration saturates, the time to peak speed P
is P/A + A/J. Solve L = P (P/A + A/J), cap P at V and cruise over any
remaining distance. The benchmark independently integrates the phases
and verifies the peak limits, rest endpoints and distance.

### Measurement

The random layouts use integer weights from 1 through 9, seeded by
20261212 plus the piece count. Each profile reuses the same normalized
layout. The one-piece uniform and random cases coincide. For each case
the harness rotates launch order across three runs and reports median
planning time excluding file I/O and geometry sampling. It requires
identical cubic output across repeats. Duration is summed from the
hexadecimal cubic dump. Checks cover position, velocity and acceleration
continuity, every piece endpoint, interior speed extrema, acceleration
and jerk limits, and independent distance integration from velocity.
The percentage gap is 100 times (duration / minimum - 1).

### Observed segmentation penalty

All 90 cases completed in one sampled correction pass. The three
planners matched all three single-piece minimum times. The one-inch
uniform results show where subdivision starts to dominate.

| Pieces | Zero (s) | Original (s) | Selective (s) | Selective gap | Selective planning (ms) | Selective peak (in/s) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 0.720000 | 0.720000 | 0.720000 | 0% | 0.052 | 2.000 |
| 10 | 0.738320 | 0.725726 | 0.720000 | 0% | 0.163 | 2.000 |
| 100 | 1.229197 | 0.727816 | 0.720000 | 0% | 1.060 | 2.000 |
| 1000 | 2.621932 | 2.590244 | 0.850113 | 18.07% | 14.945 | 1.721 |
| 10000 | 5.646476 | 5.646476 | 2.239550 | 211.05% | 146.309 | 0.638 |

At 10,000 pieces, original optimized mode took the same motion time as
zero mode in every profile and layout. The selective solver was faster
than both in motion time, with a substantial gap still remaining.

| Profile | Layout | Zero and original (s) | Selective (s) | Selective gap |
| --- | --- | ---: | ---: | ---: |
| Short | Uniform | 0.564651 | 0.276452 | 591.13% |
| Short | Random | 0.524690 | 0.291896 | 629.74% |
| Medium | Uniform | 2.785081 | 1.186576 | 394.41% |
| Medium | Random | 2.587980 | 1.319686 | 449.87% |
| Long | Uniform | 5.646476 | 2.239550 | 211.05% |
| Long | Random | 5.246872 | 2.629548 | 265.21% |

For the one-inch randomized case at 10,000 pieces, median planning took
16.239 ms in zero mode, 244.361 ms in original optimized mode and
145.120 ms in selective mode. Selective peak speed was 0.535 in/s.

The next useful comparison is to time a whole collinear constant-limit
run and split the resulting cubics back at the original distances.
The current group search considers at most 32 pieces at a time. On the
densest uniform one-inch path that covers 0.0032 in, while the optimal
acceleration ramp covers 0.22 in. This suggests a limitation worth
isolating. The benchmark alone cannot attribute the loss to group size,
the initial proposal or repair.

## Adaptive timing grid

Run `python -B tools/path_tempo_experiment.py --mesh --extra` for the
paired selective and adaptive benchmark. Use `--mesh --optimality` for
the same straight-line oracle with an additional adaptive column in
`build/path_tempo/mesh/optimality.csv`.

The [grid experiment](../tools/adaptive_mesh.py) uses the same scalar
limits and differential samples for lines, arcs and splines. It keeps
the original conservative pass. The following steps change only how
optimized timing is proposed.

1. Try one transition with the largest velocity, acceleration and jerk
   limits on the path. This is a relaxation. Accept it only if it improves
   the conservative time and passes validation on every original piece.
2. Otherwise, build timing intervals greedily. At the first piece of each
   interval, estimate a ramp distance V (V/A + A/J). Stop growing the
   interval after one eighth of that distance, a speed cap change over
   1%, or an acceleration or jerk limit change over 10%. Original pieces
   remain indivisible during this step.
3. Merge only intervals containing at least eight pieces. Keep the
   original grid elsewhere. Try the smaller grid if this removes at least
   half the variables overall. Take the minimum scalar limits in each
   merged interval and translate all
   original station distances into interval coordinates. Solve with the
   selective spatial model. Disable further coarsening in the inner solve.
4. If the smaller grid is unavailable or rejected, run the full selective
   solve. Try longer windows on that result, splitting rejected windows
   near a conflicting piece or a speed limit change. Stop at 32 pieces,
   which the ordinary group sweeps already cover. These local splits
   operate on an existing trajectory. The prototype does not repeatedly
   rebuild and solve the coarse grid after each violation.

The [shared splitter](../tools/GroupTiming.inc) cuts each candidate back
at original piece distances. It preserves IDs, checks boundary states,
scalar extrema and sampled coupled limits, and publishes only a complete
improvement. The outer solve retains materialization corrections on the
original pieces. A successful early candidate beats the conservative
time. It may still be slower than a full selective solve, which is
skipped in that case. The grid thresholds are experimental.

### Dense 3D spline results

The first curve is a single spatial cubic with uniform knots. The second
has four distinct cubic sections with continuous first and second
derivatives and uneven knot spacing. The generator preserves each curve
at 16, 256 and 2,048 knot intervals. A fourth layout uses 16, 16, 256
and 16 intervals in successive parameter quarters. This isolates the
effect of one dense region between sparsely sampled sections.
Constant feed is 1.5 in/s. Variable
feed uses 1.4, 0.8, 1.8 and 1.1 in/s on successive parameter quarters.

| 2,048 original pieces | Timing intervals | Selective planning | Mesh planning | Selective motion | Mesh motion |
| --- | ---: | ---: | ---: | ---: | ---: |
| Uniform knots, constant feed | 38 | 110.1 ms | 31.7 ms | 1.164899 s | 0.987423 s |
| Uniform knots, variable feed | 64 | 89.6 ms | 35.7 ms | 1.344259 s | 1.258372 s |
| Uneven knots, constant feed | 33 | 111.5 ms | 28.3 ms | 1.131550 s | 0.873095 s |
| Uneven knots, variable feed | 57 | 94.7 ms | 33.0 ms | 1.290015 s | 1.118015 s |

On the 304-piece layouts only the third quarter is dense. Local
coarsening kept the other quarters intact. Planning took 4.4 to 7.7 ms
compared with 6.2 to 15.9 ms for selective. Constant-feed motion tied.
Variable-feed motion fell from 1.309150 to 1.259527 s with uniform
spacing within each quarter and from 1.171858 to 1.124253 s with
uneven spacing.

The 16- and 256-piece versions saw little change. Across the seven
settings on the existing 7,759-piece mixed path, summed planning medians
were 1.6651 s for selective and 1.6712 s for adaptive. Total motion
changed by only 0.000016 s. On the standard setting, planning took
226.9 versus 224.4 ms and both produced 159.876478 s of motion.
The circle, helix and two variable-feed line sequences also tied on
motion duration.

The standard mixed path provides a useful counterexample. On its final
correction pass the length and limit tests alone left 7,550 candidate
intervals for 7,759 pieces. The longest contained just four pieces.
Lowering only the whole-path reduction threshold cannot help here.

All 27 paired cases passed repeatability, cubic, piece-end and unpruned
replay checks. Adaptive timing matched the analytical minimum in all
30 straight-line cases. The curved tests establish improvements on dense
examples, with no certificate of curved-path optimality.

## Generating constraints during retiming

Run `python -B tools/path_tempo_experiment.py --active --extra` to compare
the previous mesh experiment with two local searches. The original
seven settings are followed by three additional settings, four line
and arc cases, and 16 spline cases. Use `--active --optimality` for
the three-way comparison against the straight-line oracle.

### Which limits are close?

The [replay diagnostics](../tools/constraint_activity.py) write a CSV
per model and case in `build/path_tempo/active/`. For each original piece
they report length, speed cap, duration, entry speed utilization, peak
scalar velocity, acceleration and jerk utilization, and peak sampled
path acceleration and jerk utilization. Utilization means magnitude
divided by the applicable limit. Scalar extrema include interior speed
peaks. The path quantities use the same differential stations and
bracketing geometry checks as transition validation. On straight sections
without coupled checks the path quantities reduce to scalar magnitudes
divided by the path limits.

The table counts pieces on the previous mesh model's final standard-path
trajectory at A = 10, J = 500 and full feed. A piece can appear in several
rows. The example's coordinate speed limits are unbounded and its
coordinate acceleration and jerk limits equal the corresponding path
limits, so the vector norm checks already bound each component.

| Quantity | At least 99.9999% | At least 99% |
| --- | ---: | ---: |
| Scalar speed | 2919 | 4576 |
| Scalar acceleration | 263 | 306 |
| Scalar jerk | 2401 | 2636 |
| Path acceleration | 225 | 1005 |
| Coupled path jerk | 154 | 579 |
| Any of these | 4694 | 6004 |

Of 7,759 pieces, 1,755 stayed below 99% on all five measures. The
longest consecutive run of those pieces contained only 14. These
measurements describe contact with the limits on one feasible solution.
They do not identify which constraints determine the global optimum.

### Search and verification

The whole-path and reduced-grid shortcuts remain available. When they
do not produce a validated improvement, the new search reuses the
selective spatial seed and repaired transitions. It changes the
subsequent group search. It does not reduce the number of variables
in the initial spatial solve.

1. [Fit an interval](../tools/ActiveTiming.inc) with fixed outer states
   using the largest V, A and J in it. Skip proposals when the incumbent
   already matches the sum of each piece's length divided by its speed cap.
2. Split the proposed time law at the original distances. On a scalar
   violation, tighten the corresponding bound to the conflicting piece's
   limit. A failed coupled check uses the local projection below.
   Try at most three scalar fits per interval.
3. If the interval does not improve, insert a timing boundary near the
   first conflict or a low speed cap in the middle half. Fit the children
   independently and revisit the pair straddling their split. This lets
   the velocity and acceleration at that split change.
4. The `polished` variant also makes reverse passes over groups of eight,
   five and three pieces with the existing 80% acceleration and jerk
   headroom setting. These choices are empirical. The `active` variant
   omits those passes.

For a rejected sample write the acceleration or jerk vector as
`B = T u + drift`, where T is the path tangent and u is the signed scalar
acceleration or jerk. Hold the other terms fixed and reduce |u| by d.
The boundary of the permitted vector norm solves

```text
E = dot(B,B) - limit²
P = sign(u) dot(T,B)
N = dot(T,T)
N d² - 2 P d + E = 0
d = E / (P + sqrt(P² - N E))
```

The [projection helper](../tools/ConstraintActivity.h) uses the smaller
root when it gives a positive remaining magnitude. The retry leaves a
1% margin on that proposed cap. The new motion can move the sample,
so the projection is a search heuristic. Every replacement must pass
the original scalar and coupled checks and shorten the interval before
publication. Tests cover both signs and an infeasible normal component.

### Standard path

| Model | Planning median | Motion | Group attempts |
| --- | ---: | ---: | ---: |
| Mesh | 225.1 ms | 159.876478 s | 36004 |
| Active | 201.7 ms | 159.848774 s | 20456 |
| Polished | 213.0 ms | 159.816173 s | 32177 |

The active search inserted 5,160 split points. Its benefit here came
from reducing group attempts by 43%. It did not compress the entire
problem to a few hundred timing points.

### Paired results across settings

The figures below sum three-run planning medians and emitted durations
for the same seven example settings used above and then for all ten
settings including the three additional cases. They are cumulative.

| Settings | Model | Planning (s) | Motion (s) | Scalar solves including groups |
| --- | --- | ---: | ---: | ---: |
| Seven | Mesh | 1.6448 | 1367.057925 | 320468 |
| Seven | Active | 1.4083 | 1370.574880 | 193560 |
| Seven | Polished | 1.5754 | 1366.935259 | 278427 |
| Ten | Mesh | 2.3773 | 1892.799656 | 462637 |
| Ten | Active | 2.0147 | 1897.577408 | 276490 |
| Ten | Polished | 2.2683 | 1892.509228 | 399563 |

The active variant reduced planning time by 15.3% across ten settings
but added 4.778 s of motion. The polished variant reduced planning time
by 4.6% and saved 0.290 s of motion. It shortened eight runs. Motion
grew by 0.031 s at A = 5.1, J = 101 and by 0.050 s at A = 4, J = 70.
At half feed, polished saved less than a millisecond of motion and took
162.2 ms to plan versus 149.9 ms for mesh. Timing differences on this
scale warrant further runs before drawing performance conclusions.

On the 20 generated geometries polished tied mesh on 12 and lengthened
eight by at most 0.002885 s. The 2,048- and 304-piece splines retained
the earlier coarse-grid results. All 30 paired cases passed the cubic
checks and unpruned replay. All three models matched the analytical
minimum in all 30 straight-line cases. The oracle uses the shared
whole-path shortcut, so agreement there tests the integration but
does not exercise the interval search on every layout.

## Validation and limits

The experiment runs PathTempo's core tests against both group variants.
It checks per-piece scalar limits, including interior velocity extrema,
and retains the coupled acceleration and jerk checks at differential
stations and the bracketing geometry at jerk-phase endpoints. The Python
checks independently reconstruct position, velocity and acceleration
from the emitted cubics and compare piece order and end distances with ramp.
Modes 13 and 14 replay the searches with the analytical rejection filter
disabled and require identical cubic output.

The coupled checks are sampled. They do not prove continuous axis-space
limits between samples. Before production integration, test unrelated
geometries, nonzero outer states and rolling horizons, then run NGC's
axis-polynomial materialization and extrema checks. No hardware timing
or machine safety conclusions follow from this benchmark.
