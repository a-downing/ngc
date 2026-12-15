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

Both simulations must complete. The script compares prepared piece IDs,
lengths and original feed profiles across rolling cuts, checks single commands
and rejects moving endpoints on whole-chain plans. It does not infer a
whole-program bound from a partial run.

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
compare six LPs per whole G64 chain on the same adaptive grid. This is
an offline experiment. The summary table retains the original benchmark.

1. Solve the original continuous geometric relaxation.
2. Account for time spent accelerating and braking inside each cell.
   At distance s along a cell of length d, squared speed cannot exceed
   min(V^2, x0 + 2As, x1 + 2A(d-s)). Integrate the reciprocal speed and
   add supporting planes in the endpoint squared speeds x0 and x1.
3. Reconstruct PathTempo's initial velocity caps from the prepared geometry
   at 16 subdivisions per knot interval, including axis limits.
4. Apply Spatial's final piece velocity caps after corrections.
5. Also apply its scalar acceleration caps.
6. Also apply its scalar jerk caps.

Stages 3 through 6 change the problem. They keep the machine vector limits
unchanged. The incremental differences depend on ordering and do not
measure recoverable savings. Local primal timing gaps can be negative
since adjacent pieces trade time. The separate straight-line check holds
Spatial's endpoint velocity and acceleration fixed and integrates the
fastest jerk-limited ramps to and from the speed cap. It skips lines
without sufficient distance for those ramps. It does not test whether
other boundary states would be faster.

## Shortened adaptive pockets results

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
