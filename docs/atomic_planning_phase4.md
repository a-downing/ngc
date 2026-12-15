# Phase 4 execution of resident planning windows

[Architecture](atomic_planning_windows.md) / [Pool](atomic_planning_phase3.md) / [Core](../src/ProductionExecutorWindows.cpp) / [Tests](../src/PlanningWindowPoolTests.cpp)

## Scope

The three-argument `ProductionExecutorCore` constructor enables window execution for a fresh nonzero session. It allocates the pool and route channel before ticking. The ordinary constructor retains the legacy item path. Neither application runtime selects window mode. No driver, session, presentation or IPC changes are required to run the tests.

Use the writer side of `windowPool()` for upload, publication and disposition polling. The core owns the consumer side. Publish lifecycle demand through the existing mailbox. This mode excludes legacy execution items, service moves and ordinary transactional controls except fault reset. Keep one publisher and quiesce the core before final pool teardown.

## Execution

The core services at most 24 ordered ingress records and one pool admission per ordinary tick before motion. A ready initial window can start under Run at matching stationary PVA. Admission alone emits no route effects. A moving successor must match the active normal exit. Feed Hold can brake across that exit with the same selected route and retiming state.

At a completed execution span the cursor evaluates parameter one. At a chunk boundary the core emits endpoint markers, a decision and retirement before outgoing acceptance and zero markers, including when the tick has no remaining time. Internal transitions read contiguous resident packets. At the moving exit the decision names the successor or selects the resident alternative irreversibly. A successor brings its own alternative. A late moving submission is stale.

The core compares reference and commanded PVA across moving seams. It checks the final normal polynomial against the certified rest, normalizes velocity and acceleration, applies the ordinary RT position checks and ends advancement without entering stationary padding. `WindowRest` and `WindowSnapshot` distinguish terminal completion and supply hold. Supply hold preserves the output state. No restart authorization exists here. Stop, disable and fault cleanup return the active cursor and revoke ready work without completing unentered chunks. An invalid current moving predecessor or discontinuity selects the independent fault tail of the trusted current chunk. Retiming retains its incompatible-tail fault.

## Bounded channels

- `tryTakeWindowEvent` drains 8,128 dedicated ordered route entries. Each chunk costs acceptance, markers, decision and retirement. One additional entry reports rest. Admission charges occupied entries plus the remaining normal effects and the larger of the possible futures. Emitted normal effects are subtracted even if already drained. A temporary shortage defers admission. If the successor is still deferred at the moving exit, the core returns it as stale in the same tick. No downstream drain is assumed.
- Pool replies and returned generations retain their Phase 3 channels. Keep associations until dependent effects have drained. A returned slot alone never establishes completion.
- `tryTakeEvent` carries lifecycle replies and faults in the existing independent ring. At 32 occupied replies the core backpressures further Resume cycles and queued control servicing, leaving space for in-flight replies and protection. Stop for the current epoch, disable and emergency stop remain available. The channels do not establish a shared session fence.
- `tryTakeWindowSnapshot` provides a latest-value observation of the execution snapshot, window ID and phase. A held snapshot alone grants no recovery authority.

The pool uses the servo period as its reference-time bound because retiming caps the rate at one. It verifies both routes, independent tails and combined successor work before activation. The tick consumes residual time through moving seams without a traversal cutoff. These provisional work counts do not certify a host deadline or stronger cross-period dynamics.

## Verification

Build with `cmake --build build` and run `ctest --test-dir build --output-on-failure`. The focused target is `ngc_window_pool_tests`. It exercises real rolling lines through starvation and repeated handoffs to terminal rest. The 1,700-line Spatial fixture generated five normal chunks and 23 stopping chunks on Windows Release. It runs with no publisher or event drain after admission, checking progress, stationary PVA and each physical marker against the selected activations. Constant polynomial fixtures isolate a 9-chunk normal route with a 4-chunk alternative, 10-microsecond endpoint effects, before/on/after admission, two moving decisions in one tick and blocked event drains. Additional cases cover retiming across the fork, Stop, disable, emergency stop, host and soft-limit faults, invalid predecessor protection and lifecycle backpressure.

Session recovery, protected planning failure, epoch fencing, Machine IPC, hardware commissioning and performance measurements remain outside this phase.
