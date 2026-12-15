# Phase 5 implementation through Stage 5.4

[Architecture](atomic_planning_windows.md) / [Protocol](atomic_planning_protocol.md) / [Coordinator](../src/WindowPlanningCoordinator.cpp) / [Tests](../src/PlanningWindowPoolTests.cpp)

## Ownership and scope

Stage 5.1 exposes `PlanningWindowBackend` on the opt-in shared Simulation executor. The publisher waits for the core to acknowledge a stationary handoff. It drains the prior owner's effects and tickets before switching paths. Supply hold retains window ownership.

Stage 5.2 adds an NRT `WindowPlanningCoordinator` for one continuous chain. Stage 5.3 connects the [prepared driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h) to that coordinator through [WindowExecution and WindowExecutionAccounting](../src/WindowExecutionAccounting.cpp). Construct Simulation with `SimulationWindowMode::Shared` to opt in. Application defaults, Machine IPC and the legacy executor are unchanged.

## Driver and execution accounting

The driver requests ownership only for executable continuous slices. Exact-stop slices also use the prepared stream and stay on the legacy path. The driver retains the first inspected slice while the servo acknowledges entry. It validates each sequence once and keeps one deferred message under backpressure. A synchronous solve yields to the session before classification. The next service pass processes lifecycle intent, pool replies and route decisions before finishing the solve. Each publisher step reserves, stages one indexed chunk or commits. An initial submission made stale by Feed Hold leaves its slices available for a fresh solve after Resume. The driver leaves accelerated rolling supply waits disabled for shared windows so the servo can acknowledge transitions.

Physical associations borrow both routes from a pinned immutable plan before commit. Pool replies are polled before draining route effects. A final reply releases a pool ticket, while accounting holds its own reference until earlier dependent effects have drained. Only the selected sequence of acceptance, markers, decision and retirement earns execution credit. Rejection, private cancellation and partial abandonment earn none. Window diagnostics retain the most recent 80 entered chunks separately from live tickets.

Prepared command IDs increase in interpreter order within the epoch. Block closures carry the latest issued ID, including when the corresponding geometry has yet to be published. A retained final section completes its source. A junction blend or cluster spline completes the represented sources through the penultimate source at its endpoint, leaving the outgoing anchor open. An interior partition transfers that endpoint to the right piece. The compiler maps completion to the packet containing the last execution span of the owning timing piece. This conservative rule can delay a cluster's block closures until its final packet. The presentation tracker applies activation at the selected marker and drains eligible closures in interpreter return order.

The driver releases the chain after terminal rest or confirmed exhaustion at supply rest, once selected effects and tickets drain and the servo acknowledges legacy ownership. The session still requires the final Idle acknowledgement. Current errors retain existing failure cleanup. Protected planning failure, epoch fencing and Machine transport remain deferred.

## Stage 5.4 stationary recovery

The [executor](../src/ProductionExecutorWindows.cpp) retains the epoch, stopped window, final alternative branch and commanded stationary PVA after returning the slot. A healthy supply hold retains the commanded spindle output indefinitely. The Simulation display warns that motion can restart automatically under Run. Stop remains available.

After alternative selection, the coordinator can solve from predicted S while the executor is moving. The driver waits for both the ordered supply rest and a matching window snapshot. It checks the final physical branch, normalized stationary state and exact prepared cursor, then uses the acknowledged position for subsequent solves. A private candidate must agree with that position and the selected branch. The driver requires the accepted Run generation to match the session demand controller. It yields after staging so the session can process operator commands and renew authorization before commit.

A restart carries a fresh window ID, the stopped window ID and the acknowledged Run generation. Its first chunk links to the last alternative branch. The plan has no moving predecessor. The pool validates the stationary boundary at admission and activation. A generation change revokes a ready restart even if the demand mailbox coalesces Hold and Resume into a newer Run. Hold requires explicit Resume. Cancellation or rejection before activation leaves S available for another verified solve with fresh IDs. Stop before activation closes recovery. Stop after activation uses the ordinary controlled stop.

Only activation consumes S and promotes the recovery plan. The driver leaves restart effects in the bounded route ring until it observes the activation disposition. Accounting resets the physical cursor while retaining logical activation, command completion and nested block progress. A recovery window may select its own alternative and repeat this process.

An empty open remainder waits for the next ordered slice or end. When the matching end confirms exhaustion, the driver checks logical completion and requests legacy ownership with the stopped window ID. The servo verifies that boundary before releasing it. Ordinary ownership requests cannot bypass supply hold. No empty window is emitted.

## Using the coordinator

1. Borrow the epoch's empty trajectory planner exclusively. Pass already sequence-validated continuous slices to `append`. Keep the inspected slice on a false result and service executor observations. An error reports invalid input or exhausted capacity. The caller still owns the ordered stream, lifecycle records, barriers and feedback.
2. Call `end` for the matching continuous end, including when the selected remainder is empty. An empty open cursor waits. An empty ended cursor reports `Exhausted` once. That result describes geometry only. It cannot release a barrier.
3. Call `solve` after input or selection changes. For `Pending`, drain route decisions and dispositions and process cancellation before calling `finish`. A superseded moving result is obsolete even if compilation failed. Invalid prepared input remains an error across selection. Current candidate failures still require the later protected failure protocol.
4. Reserve the immutable `candidate()` with the backend and bind the returned handle before staging. Forward activation and final rejection dispositions to `observe`. After successful private cancellation call `cancelled` with the exact handle. The publisher remains responsible for quiescing uploads, draining tickets and retaining associations through all dependent effects.
5. Forward ordered fork decisions to `observe`. The initial window needs activation. A moving successor needs both its matching activation and its predecessor's successor decision, in either observation order. The coordinator can record the successor's own alternative selection before the activation reply arrives.
6. If the executor chooses the alternative, finish or cancel obsolete work before solving again. Use `recovery()` for a private candidate from predicted S. Call `acknowledgeRest` with matched stationary evidence before binding the restart upload with the authorized Run generation. Close the coordinator on abandonment. The session still owns controlled stopping, stationary reconciliation and epoch teardown.

## Retention and identifiers

The moving cursor owns the original unsplit prepared suffix. The stopped cursor aliases the winning stop's exact prepared remainder through the owning plan. Both retain their own emitted state and physical branch. The moving cursor also retains its analytic solver state and rolling speed hint. Later slices remain ordered until promotion. No position lookup or replay is involved.

The configurable test limits count retained slice messages, timing pieces, command records and prepared payload bytes. The accounting charges vector capacities and presentation strings, counts shared curves once and charges copied partitions separately. The caller keeps one inspection message outside the slice queue. These limits exclude allocator overhead, transient solve workspace, executable packets and downstream presentation history. They are provisional.

Physical chunk, execution span and marker counters advance independently of position and predecessor selection. A verified speculative result consumes its identifiers even if discarded. Only a new epoch resets allocation. The private solve path skips legacy publication diagnostics.

## Verification

Build the Windows Release tree and run `ctest --test-dir build --output-on-failure`. The focused `ngc_window_pool_tests` target covers handle generations, both observation orders, partial upload cancellation, stale and current capacity failures, invalid prepared input, later slices, exhausted open chains and private recovery at supply hold. The existing planner suite exercises exact line and cluster partitions and activation ownership.

The same target drives shared Simulation through uninterrupted rolling execution, starvation with a pending solve or partial upload, delayed drains, nested closures, initial Feed Hold, moving Stop, supply Stop, cancellation and emergency stop. MachineSession fixtures run real interpreter input through exact stops, spindle commands, continuous windows, M0, a synthetic probe and final Idle. A forced supply wait in an 820-move program exercises automatic recovery and Stop queued inside a synchronous recovery solve.

Deterministic restart tests cover observed and coalesced Hold/Run changes, private cancellation, ready revocation, renewed authorization, replay rejection, invalid rest evidence, Stop on either side of activation and disable. Driver tests force repeated starvation with delayed drains, check ordered logical markers and nested completion, and deliver either more geometry or an end after an empty open remainder.
