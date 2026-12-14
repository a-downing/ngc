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
