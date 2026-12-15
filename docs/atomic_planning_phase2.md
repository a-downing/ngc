# Phase 2 owning planning windows

[Architecture](atomic_planning_windows.md) / [Phase 1.5 baseline](rolling_proof_search.md) / [Simulation comparison](atomic_planning_phase2.csv)

## What the planner owns

For prepared continuous motion, [PlannedExecution](../src/include/machine/TrajectoryPlanner.h) contains the normal execution items, input records and timed activations. Its continuous window records the epoch, monotonic window ID, optional moving predecessor, chain, last received slice, chain-end observation and emitted endpoint states. Initial entries have no moving predecessor. Terminal windows reach certified rest directly.

A moving window also owns the successful stopping route from B to S. The route contains the compiled chunks with independent tails, physical markers, timed activations and their prepared command records. The prepared geometry starts at B. The exact remainder starts at S. Together they cover the provisional suffix as it existed when the window was built. The planner separately keeps the unsplit suffix for normal continuation from B. Curves remain shared and immutable. The copied records and split pieces remain alive after the planner advances or resets.

The stop search preserves short probes, longer retries and speed reduction. An interior split saves the right piece produced by the same split that supplied the proof. Whole-piece boundaries retain the following pieces. An empty remainder on an open chain means the planner had no further geometry at that slice. It does not establish chain completion. No position lookup or interpreter replay is involved.

## Verification before advancement

- Compile the normal route with private compiler state and the suffix with local IDs. Check both with the continuous motion and independent tail verifiers. Retain the compiler's geometry, dynamic and soft-limit checks.
- Check the emitted normal entry against the preceding emitted exit. Check the prefix exit against the analytic cut and the actual alternative entry. The position tolerance is 1e-8 and the velocity and acceleration tolerances are 1e-7 by vector length.
- Evaluate the final normal polynomial at parameter one for each stationary exit. Require the prepared endpoint within 1e-8 and velocity and acceleration lengths at most 1e-10 before using the normalized branch state.
- Use the private normal compiler's next IDs for the local stop. [TrajectoryCompiler](../src/TrajectoryCompiler.cpp) translates chunk, branch, polynomial, tail and marker IDs and activation references. The normal cursor and predecessor remain at B. Check both final ID ranges, links, activation ownership and terminal policies before committing the private state. The legacy driver can see gaps in IDs.
- Failed candidates leave the compiler and prepared cursors available for another attempt. A terminal verification failure retains the chain for diagnosis.

## Regression coverage

[Planner tests](../src/test.cpp) cover multiple chunks on both routes, ID uniqueness across alternatives and successive windows, split lines, cluster knot partitions, marker ownership at B and S, planner reset, terminal windows and extended proof retry. The retry test requires exactly one successful suffix compilation for the chosen candidate.

The comparison uses the Phase 1 fixtures and the Phase 1.5 baseline at fd2a119. Run the ordinary Release Simulation diagnostic with the same machine settings, Spatial mode and velocity-targeted smoothing. Place the matching logs in separate directories with identical filenames.

~~~powershell
python tools/atomic_planning_compare.py build/atomic/phase2-before build/atomic/phase2-final --check-suffix
~~~

The comparison requires matching status, planned duration at reported precision, ordered normal fingerprints and one observation per published plan. It also compares total suffix calls and successful calls (total minus recorded failures). A successful suffix may belong to a rejected prefix. Counts therefore include discarded candidates. Fingerprints cover normal polynomial data, timing and activation stations. They exclude physical IDs and independent tail bytes.

## Results on Windows Simulation

All eight 50x fixtures completed. The 793 normal plan fingerprints matched in order, including all 611 on the 1.2 million move Rosette. Both versions recorded 1,616 suffix calls and 802 successes, with identical counts on each fixture. The additional 1x Rosette check stopped after 20 program seconds and matched all four plans and suffix calls.

The 50x Rosette log comes from the initial Phase 2 Release build. The seven other 50x fixtures and the 1x Rosette sample were repeated on the clean final build after adding window IDs and tightening final reference checks. The diagnostic samples plan summaries asynchronously. The first straight-line pass missed one summary and was repeated with complete observations. Builds and simulations overlapped during profiling, so the timing columns are descriptive only.

All 12 CTest entries passed twice on the clean Release build with benchmarks idle. During overlapping benchmark runs, one suite run failed the existing moving snapshot assertion and another failed the Preview metadata assertion. Neither test was relaxed. The cause of those intermittent failures remains unconfirmed.

## Performance follow-up

The seven smaller 50x fixtures used 6.064 seconds of planner time combined, up from 5.368 seconds. The full Rosette run used 17.209 seconds, down from 20.411 seconds, while its slowest window rose from 85.7 to 163.7 ms. These observations do not isolate the cost of retaining the proof.

Performance tuning is deferred. Once the executor supports complete windows, measure planning latency against available execution time, peak retained memory, supply interruptions and restart frequency. Use repeated isolated runs to separate verification, geometry copying and ID allocation costs.

## Scope boundary

The legacy driver still publishes normal items one at a time. The alternative is released with the owning NRT result after normal publication. There is no slot reservation, executor selection, supply hold, restart, IPC change or new hardware behavior. The extra NRT memory for retained geometry and packets has no enforced slot budget yet. The existing independent stop requirements still apply to every chunk. Phase 3 remains separate.
