# Phase 5 implementation through Stage 5.2

[Architecture](atomic_planning_windows.md) / [Protocol](atomic_planning_protocol.md) / [Coordinator](../src/WindowPlanningCoordinator.cpp) / [Tests](../src/PlanningWindowPoolTests.cpp)

## Ownership and scope

Stage 5.1 exposes `PlanningWindowBackend` on the opt-in shared Simulation executor. The publisher waits for the core to acknowledge a stationary handoff. It drains the prior owner's effects and tickets before switching paths. Supply hold retains window ownership.

Stage 5.2 adds an NRT `WindowPlanningCoordinator` for one continuous chain. The application driver still uses legacy publication. Tests exercise the coordinator directly with the shared Simulation executor. No restart admission, session recovery, presentation changes or Machine IPC are enabled.

## Using the coordinator

1. Borrow the epoch's empty trajectory planner exclusively. Pass already sequence-validated continuous slices to `append`. Keep the inspected slice on a false result and service executor observations. An error reports invalid input or exhausted capacity. The caller still owns the ordered stream, lifecycle records, barriers and feedback.
2. Call `end` for the matching continuous end, including when the selected remainder is empty. An empty open cursor waits. An empty ended cursor reports `Exhausted` once. That result describes geometry only. It cannot release a barrier.
3. Call `solve` after input or selection changes. For `Pending`, drain route decisions and dispositions and process cancellation before calling `finish`. A superseded moving result is obsolete even if compilation failed. Invalid prepared input remains an error across selection. Current candidate failures still require the later protected failure protocol.
4. Reserve the immutable `candidate()` with the backend and bind the returned handle before staging. Forward activation and final rejection dispositions to `observe`. After successful private cancellation call `cancelled` with the exact handle. The publisher remains responsible for quiescing uploads, draining tickets and retaining associations through all dependent effects.
5. Forward ordered fork decisions to `observe`. The initial window needs activation. A moving successor needs both its matching activation and its predecessor's successor decision, in either observation order. The coordinator can record the successor's own alternative selection before the activation reply arrives.
6. If the executor chooses the alternative, finish or cancel obsolete work before solving again. Only `recovery()` exposes a private candidate from predicted S. It has no restart authorization. Close the coordinator on abandonment. The session still owns controlled stopping, stationary reconciliation and epoch teardown.

## Retention and identifiers

The moving cursor owns the original unsplit prepared suffix. The stopped cursor aliases the winning stop's exact prepared remainder through the owning plan. Both retain their own emitted state and physical branch. The moving cursor also retains its analytic solver state and rolling speed hint. Later slices remain ordered until promotion. No position lookup or replay is involved.

The configurable test limits count retained slice messages, timing pieces, command records and prepared payload bytes. The accounting charges vector capacities and presentation strings, counts shared curves once and charges copied partitions separately. The caller keeps one inspection message outside the slice queue. These limits exclude allocator overhead, transient solve workspace, executable packets and downstream presentation history. They are provisional.

Physical chunk, execution span and marker counters advance independently of position and predecessor selection. A verified speculative result consumes its identifiers even if discarded. Only a new epoch resets allocation. The private solve path skips legacy publication diagnostics.

## Verification

Build the Windows Release tree and run `ctest --test-dir build --output-on-failure`. The focused `ngc_window_pool_tests` target covers handle generations, both observation orders, partial upload cancellation, stale and current capacity failures, invalid prepared input, later slices, exhausted open chains and private recovery at supply hold. The existing planner suite exercises exact line and cluster partitions and activation ownership.
