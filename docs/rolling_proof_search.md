# Rolling G64 proof search, Phase 1.5

[Phase 1 baseline](atomic_planning_phase1.md) · [Run comparisons](atomic_planning_comparison.csv) · [Accepted architecture](atomic_planning_windows.md)

The gentle curve exposed repeated failed planning work as geometry arrived. The revised search reduced planning from **65.452 s to 1.321 s** in the 50x comparison. Both runs published one terminal plan with 1.802713 s of motion and fingerprint d937da076503fcb2. Three additional 50x runs of the revised search took 1.624, 1.954 and 1.586 s. A single run at 1x went from 69.517 to 1.723 s of planning. Startup still waits for the chain end on this fixture.

All 793 ordered plan fingerprints at 50x and all 46 in the 1x comparisons matched the baseline, including all 611 plans in the completed 50x Rosette run.

## What changed

[TrajectoryPlanner](../src/include/machine/TrajectoryPlanner.h) retains the same candidate locations, speed sequence, minimum fraction and successful-prefix commit point.

1. For a Spatial retained-line cut whose remaining nominal duration is shorter than the full-speed stopping estimate, compare the two sides by timing-piece count, counting the split line on both sides. Try the prefix first only if it is smaller. At a tie, at cluster cuts and in the ordinary longer-horizon case, try the suffix first. Either failure skips the other solve.
2. Split the cut piece once. Construct the prefix and suffix command and piece collections only when a proof needs them. Reuse these collections across speed attempts for that cut. Preserve the original ordering, activation partition and one-sided knot samples.
3. Remember only failed prefix compilations. The exact piece index, local distance and velocity identify the same cut and boundary PVA while the prepared window is append-only. The entry state and existing command records stay fixed. An append can lengthen the suffix but cannot fix this prefix. Never reuse a suffix failure. Carry only the failed or matched keys from the immediately preceding search, bounded by eight cuts times six speeds. Clear on accepted advancement, terminal drain, reset, reconciliation, standalone advance, limit or effort replacement. Clearing counters leaves search state intact.
4. Size the short proof from the velocity actually being tried. Retry up to the original lookahead when needed before reducing speed. Every accepted moving cut still requires a compiled stop from its exact PVA under the original limits and a successful verified prefix. Phase 1.5 discarded the winning proof. [Phase 2](atomic_planning_phase2.md) retains it in the planner while preserving the existing executor and transport behavior.

The diagnostic's prefix_cache_hits counts attempts skipped on a prior failure. Candidates includes cache hits. Probe failures count actual failed compilations. Suffix calls can exceed attempts because a short failure may trigger an extended proof. The changed initial proof extent could affect which candidate wins on other inputs. Fingerprint equality is an observation on these fixtures.

## Why the proof order matters

The [same gentle curve](atomic_planning_phase1.md#why-the-gentle-curve-took-65-seconds) was run with each policy in an isolated Release build. All rows retained all 1,480 candidate attempts and the same published fingerprint. The intermediate experiments used the original eager geometry partition, one run each. The search cache in the exploratory build kept exact failed keys until advancement. The checked-in implementation bounds the retained keys to the last search.

| 50x experiment | Prefix calls | Suffix calls | Planner s |
| --- | ---: | ---: | ---: |
| Original | 408 | 1,480 | 65.452 |
| Always prefix first | 1,480 | 404 | 55.881 |
| Remember failed prefixes only | 8 | 1,080 | 8.636 |
| Size by attempted speed only | 408 | 1,592 | 40.215 |
| All three, always prefix first | 748 | 404 | 63.174 |
| Smaller side first on short lines and remember failures | 12 | 736 | 3.487 |
| Same with attempted-speed sizing | 12 | 736 | 4.219 |
| Revised search, including deferred geometry copies | 12 | 736 | 1.321 |

Always trying the prefix first spent 52.688 s compiling prefixes. The late cuts near the end of the growing chain have very long prefixes and cheap suffix rejections. Early cuts have the opposite cost. Remembering failures alone skips the repeated successes on the suffix side but leaves expensive failed suffix trials. The combined search skipped 732 previously rejected attempts and reduced the largest attempted suffix from 8,045 to 357 timing pieces. The two smaller-side experiments made identical numbers of calls. Speed sizing alone does not explain the combined speedup.

## Why no moving cut won

An isolated trace of [PathTempo's conservative velocity calculation](../path_tempo/src/Planner.cpp#L517) at the first 353-piece prefix found a forward reachable speed of about 0.0455369 in/s with zero station acceleration. The search tried 0.1875, 0.09375 and 0.046875 in/s. At the slowest of these, the short grouped connections produced no scalar proposal for widths 1, 2 and 4. The wider trials from 8 through 256 and the entire prefix failed the sampled coupled check. PathTempo then returned the original forward-reachability failure. This is a solver result under the given constraints, not a physical impossibility proof.

For a separate diagnostic I fixed that first cut and varied only its requested speed on the initial 385 prepared pieces. The three production attempts failed. Both sides passed at 0.0455, 0.045, 0.044, 0.042, 0.04, 0.0375, 0.035, 0.03125 and 0.03 in/s. The existing halving sequence jumps from 0.046875 to 0.0234375, below the 1% floor of 0.03.

**Leave the candidate sequence unchanged.** An isolated end-to-end variant tried the 1% floor once if the next halving would skip it. It completed the curve with 24 windows, 48 attempts and 0.855 s of planning at 50x (0.800 s at 1x). Motion increased to 2.280514 s, about 26.5% longer. The straight control still took 1.044271 s of motion. This is a separate tradeoff between earlier movement and total motion time. No floor change or PathTempo edit is included.

## Verification and reproduction

A clean Windows Clang Release build passed all 12 CTest entries. The clean diagnostic repeated the gentle curve in 1.572 s of planning with the same fingerprint. A separate straight-line repeat matched all 24 fingerprints.

The [regression tests](../src/test.cpp) construct the curve in memory, append another slice and verify prefix reuse with fresh suffix attempts, cache invalidation and identical terminal fingerprints with and without retained failures. A split-line test verifies that reducing speed shrinks the proof without discarding the retained suffix. The existing tighter-axis test checks extended retry at unchanged speed.

Use the [isolated Phase 1 fixtures](atomic_planning_phase1.md#reproduction) and the same machine limits, rolling Spatial and velocity-targeted fitter. Compare separate directories of baseline and revised logs using the same filenames. For the revised build use the ordinary Release diagnostic. The Phase 1 trace patch remains available for additional instrumentation in a disposable tree. The comparison helper reads the standard diagnostic summaries from either build.

~~~powershell
python tools/atomic_planning_compare.py build/atomic/before build/atomic/after
~~~

The helper requires matching status, planned duration at reported precision and ordered fingerprints, with one sampled PLAN line per published plan. A missing observation is inconclusive. The original 1x straight log captured only 23 of 24 summaries. Two fresh runs with the original diagnostic captured all 24 and matched the new sequence. The CSV uses the first complete repeat. The fingerprint covers normal polynomial data, timing and activation stations. It does not cover independent stop-tail bytes or prove real-time behavior.

Both playback rates use the Phase 1 scope. At 50x the diagnostic runs to completion. At 1x it requests Stop after 20 program seconds unless the input has already completed. Stopped rows therefore compare the planned work at that boundary. Host scheduling, concurrent builds and baseline tracing make small timing differences inconclusive. This experiment measured Windows Simulation only.
