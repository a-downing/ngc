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
