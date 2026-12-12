# Coordinated trajectory timing in PathTempo

On a 7,759-piece path at normal feed, optimizing overlapping groups of pieces
cut planning time from **395 to 293 ms** and planned motion from **164.45 to
161.78 s**. Keeping the full local search before the group pass shortened
motion to **160.76 s** at a planning cost of **467 ms**.

These results compare three experimental versions of optimized mode. The
[standalone experiment](../tools/path_tempo_experiment.py) builds a private
copy of PathTempo at revision `253c046`. NGC still uses the unmodified
submodule. The timings cover the scalar planner on one geometry dataset.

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
