# Phase 5 implementation through Stage 5.7

[Architecture](atomic_planning_windows.md) / [Protocol](atomic_planning_protocol.md) / [Coordinator](../src/WindowPlanningCoordinator.cpp) / [Tests](../src/PlanningWindowPoolTests.cpp)

## Ownership and scope

Stage 5.1 exposes `PlanningWindowBackend` on the opt-in shared Simulation executor. The publisher waits for the core to acknowledge a stationary handoff. It drains the prior owner's effects and tickets before switching paths. Supply hold retains window ownership.

Stage 5.2 adds an NRT `WindowPlanningCoordinator` for one continuous chain. Stage 5.3 connects the [prepared driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h) to that coordinator through [WindowExecution and WindowExecutionAccounting](../src/WindowExecutionAccounting.cpp). Construct Simulation with `SimulationWindowMode::Shared` to opt in. Application defaults, Machine IPC and the legacy executor are unchanged.

## Driver and execution accounting

The driver requests ownership only for executable continuous slices. Exact-stop slices also use the prepared stream and stay on the legacy path. The driver retains the first inspected slice while the servo acknowledges entry. It validates each sequence once and keeps one deferred message under backpressure. A synchronous solve yields to the session before classification. The next service pass processes lifecycle intent, pool replies and route decisions before finishing the solve. Each publisher step reserves, stages one indexed chunk or commits. An initial submission made stale by Feed Hold leaves its slices available for a fresh solve after Resume. The driver leaves accelerated rolling supply waits disabled for shared windows so the servo can acknowledge transitions.

Physical associations borrow both routes from a pinned immutable plan before commit. Pool replies are polled before draining route effects. A final reply releases a pool ticket, while accounting holds its own reference until earlier dependent effects have drained. Only the selected sequence of acceptance, markers, decision and retirement earns execution credit. Rejection, private cancellation and partial abandonment earn none. Window diagnostics retain the most recent 80 entered chunks separately from live tickets.

Prepared command IDs increase in interpreter order within the epoch. Block closures carry the latest issued ID, including when the corresponding geometry has yet to be published. A retained final section completes its source. A junction blend or cluster spline completes the represented sources through the penultimate source at its endpoint, leaving the outgoing anchor open. An interior partition transfers that endpoint to the right piece. The compiler maps completion to the packet containing the last execution span of the owning timing piece. This conservative rule can delay a cluster's block closures until its final packet. The presentation tracker applies activation at the selected marker and drains eligible closures in interpreter return order.

The driver releases the chain after terminal rest or confirmed exhaustion at supply rest, once selected effects and tickets drain and the servo acknowledges legacy ownership. The session still requires the final Idle acknowledgement. Machine transport remains deferred.

## Stage 5.4 stationary recovery

The [executor](../src/ProductionExecutorWindows.cpp) retains the epoch, stopped window, final alternative branch and commanded stationary PVA after returning the slot. A healthy supply hold retains the commanded spindle output indefinitely. The Simulation display warns that motion can restart automatically under Run. Stop remains available.

After alternative selection, the coordinator can solve from predicted S while the executor is moving. The driver waits for both the ordered supply rest and a matching window snapshot. It checks the final physical branch, normalized stationary state and exact prepared cursor, then uses the acknowledged position for subsequent solves. A private candidate must agree with that position and the selected branch. The driver requires the accepted Run generation to match the session demand controller. It yields after staging so the session can process operator commands and renew authorization before commit.

A restart carries a fresh window ID, the stopped window ID and the acknowledged Run generation. Its first chunk links to the last alternative branch. The plan has no moving predecessor. The pool validates the stationary boundary at admission and activation. A generation change revokes a ready restart even if the demand mailbox coalesces Hold and Resume into a newer Run. Hold requires explicit Resume. Cancellation or rejection before activation leaves S available for another verified solve with fresh IDs. Stop before activation closes recovery. Stop after activation uses the ordinary controlled stop.

Only activation consumes S and promotes the recovery plan. The driver leaves restart effects in the bounded route ring until it observes the activation disposition. Accounting resets the physical cursor while retaining logical activation, command completion and nested block progress. A recovery window may select its own alternative and repeat this process.

An empty open remainder waits for the next ordered slice or end. When the matching end confirms exhaustion, the driver checks logical completion and requests legacy ownership with the stopped window ID. The servo verifies that boundary before releasing it. Ordinary ownership requests cannot bypass supply hold. No empty window is emitted.

## Stage 5.5 protected planning failure

The coordinator captures the entry before each solve. A candidate failure names the initial entry, the moving exit of a specific predecessor, or recovery from its selected alternative. Invalid stream input and exhausted input retention capacity apply to the epoch. The publisher also classifies intrinsic reservation and work limits. Temporary backpressure leaves publication pending. A rejected moving seam keeps its original predecessor even if the route ring has already delivered the alternative decision.

The shared [window endpoint](../src/include/machine/PlanningWindowBackend.h) assigns a monotonic request ID and allows one outstanding failure. One request entry and two dedicated reply entries cover the whole transaction with no route, lifecycle or pool credits. Diagnostics remain on NRT. The servo consumes a request after demand convergence and before admission or advancement. A stale moving reply follows the ordered alternative decision. The publisher drains that decision before resuming from the exact S cursor. A concurrent stream error remains pending across a stale reply.

A current request produces `Latched`, then `AtRest` or `Interrupted`. The latch inhibits admission, activation and restart. The executor returns unentered work and continues the selected normal route through its own alternative or terminal endpoint. Feed Hold suspends this cursor until explicit Resume. Stop, disable, emergency stop and backend faults retain priority. The commanded spindle output remains in force while completing trusted motion. Failed rest establishes safe outputs even if the failure arrives during a supply wait.

The [driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h) stops the producer on confirmed failure and continues draining selected effects. A failed rest reply carries the epoch, request, window, final physical branch and commanded PVA. For entered work it must agree with ordered route completion. Before initial activation there are no selected effects. Return to legacy ownership requires all tickets and effects drained and the failure transaction settled. No barrier is released by failure. The session reports the cause when latched, retains control while moving or paused and reconciles the canonical pose after joining the producer. A failed operation can leave the backend powered and stationary. The failure reply does not provide a general epoch fence.

## Stage 5.6 epoch fencing

The shared Simulation [driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h) registers a Program or MDI epoch before requesting Run. Registration records the preceding demand generation because the power-on Idle can have the first program's epoch number. One epoch can include several window chains, exact stops, probes or no motion. Window ownership changes do not end it.

The [executor](../src/ProductionExecutorWindows.cpp) seals the epoch once. Normal completion requests Idle after the driver completes. A consumed Stop or disable closes publication while protective motion continues. A latched planning failure retains its protected route and seals at failed rest. Faults and emergency stop take priority. Feed Hold, M0, supply rest and terminal window rest produce no fence. The executor rejects fresh Run for a sealed epoch and preserves the original acknowledgement across repeated demand convergence.

One dedicated SPSC entry carries the session, epoch, outcome, demand generation, applicable failure request and any partially executed legacy cursor. The executor publishes it after final effects and dispositions, independently of ordinary ring capacity. Window tickets retain their own route cursors. During shared execution a controlled Stop returns partial and unentered legacy items without successful retirement. The remaining associations after the executed prefix are abandoned. An aborted probe cannot release its barrier. The ordinary executor retains its original retirement contract.

The driver acquires the fence before its final drain. This orders earlier writes across the independent channels. A poll that found a channel empty before acquisition cannot serve as the final drain. Continue polling failure replies, dispositions and route effects through acknowledged return to legacy ownership. Preserve earned completion, discard unresolved closures without completing them and require the matching terminal observation before returning the operation result. The [controller](../src/ProgramExecutionController.cpp) can retain the acknowledgement first or wait for it after the drain. Protected failure still needs the matched AtRest transaction and verified selected endpoint. A later Stop needs its own stationary acknowledgement even if Idle or failed rest has already sealed the epoch.

## Stage 5.7 diagnostics and Simulation acceptance

Construct `MachineSessionManager(configuration, SimulationWindowMode::Shared)` for an explicit in-process Simulation test. The default is `Legacy`. The selection only reaches the Simulation host. The application configuration, Machine transport and physical executor remain unchanged.

### Reading the diagnostics

The Simulation snapshot exposes `trajectoryPlanning.windows`. A zero epoch means shared execution was not registered. The prepared driver resets the counters at registration and preserves them across chains, including intervening legacy items. The fence field is populated after acquisition, drain and ownership return. It describes the executor seal. The session still joins the corresponding acknowledgement, including a later Stop.

| Observation | Meaning |
| --- | --- |
| Solves and solve seconds | Calls to private candidate planning and their steady-clock elapsed time, including obsolete work and retries. Input collection and publication are separate. |
| Verified candidates | Complete verified plans before resource selection. A plan can consume IDs and still be discarded. |
| Admissions and activations | Distinct pool replies. Only restart activation consumes the acknowledged boundary. |
| Successors and alternatives | Validated moving decisions. An alternative can also protect a planning failure. |
| Supply and terminal rests | Ordered stationary effects. Consult failure dispositions to distinguish protected completion. An exhausted closure needs no restart. |
| Entered normal and alternative diagnostics | Compilation, Spatial and correction totals charged once on first chunk entry for that route. An entered route can be interrupted. |
| Markers, completed chunks, execution spans and seconds | Markers count on their selected crossings. Execution spans and reference seconds count only fully retired selected chunks. A partial chunk does not earn full duration. Use Simulation servo diagnostics for elapsed motion and executed jerk. |
| Remaining motion | Match the latest window snapshot to the selected physical chunk. Show remaining normal, on-path alternative, admitted successor normal and independent tail durations separately. An unmatched sample has zero sampled chunk. |
| Peaks | Retained prepared payload under the coordinator's charging rules and live accounting tickets. These exclude temporary solver allocations and the separately bounded presentation history. |

Legacy publication counters and callbacks retain their original purpose. Shared solves accumulate scalar timing totals without retaining an epoch of speculative correction-pass records. Continuous inputs count activation-bearing records at accepted append, avoiding repeated counts when reloading a cursor. The diagnostic observations consume no additional executor channel and grant no authority.

### Closing an exhausted chain while held

An acknowledged Feed Hold at S may inspect the ordered chain end when the exact stopped cursor and later input are empty. Keep the first intervening motion record in the validated inspection slot. Require matched stationary evidence, completed obligations, drained tickets and effects, and the executor's check of the stopped window before returning ownership. At stationary closure, consume lifecycle, status, failure, M0 or program-end records only. An established M0 and operator hold can share one fresh Resume. A prior Resume cannot release a future M0. Program end can request Idle directly. A nonempty restart continues to require the exact acknowledged Run generation.

### Intrinsic capacity

The coordinator checks combined chunk and marker counts and the pool's per-tick traversal calculation using the endpoint's reference period. Include each independent tail and the predecessor's normal suffix at a moving seam. The original commit and servo admission checks remain authoritative. Event pressure and busy tickets still wait for ordinary service.

After a demonstrated excess, classify the result after ordered observations. For rolling mode, retry at most five progressively smaller workload ranges, halving the lower target down to two timing pieces. Each range uses the existing legal cuts, bounded speed attempts and full proof gates. A retry can split an ended chain below the ordinary target. Each pass yields to session service. Reload the original immutable entry and later slices, retaining consumed physical IDs. An obsolete result loses its retry state on alternative selection. Failure reports the measured resource, required and allowed counts and distinguishes bounded search exhaustion. Infinite lookahead reports the original excess immediately. These provisional search bounds do not establish that every feasible partition can be found.

### Acceptance coverage

| Area | Windows Release regression |
| --- | --- |
| Selected route totals and restart revocation | `driverTerminal`, `driverStarvation`, `driverRestartHold`, `driverProofFailure` |
| Repeated positions and mixed geometry | `mixedRecovery` compares forced starvation and uninterrupted execution on the same prepared full circle, junction blends, short-entity cluster and mixed feeds. The planner tests check exact line and cluster partitions. |
| Overlapping pauses | `driverExhaustion` tests M0, program end, deferred geometry, a Resume before M0 and a fresh Resume after visibility. |
| Pressure and reclamation | `boundedSearch` uses tighter test-only marker limits. `diagnosticReclamation` alternates private cancellations and stale dispositions for 2,000 iterations and checks eviction of normal and tail detail. |
| Scheduler | `acceleratedSupply` steps actual scheduler refill boundaries at ticks 2, 4 and 6, including cancellation and delayed drain. `testSharedWindowPlayback` checks the facade at 1x and 1000x across successive epochs. |
| Protection and cleanup | Existing protected-route, delayed fence, soft-limit, probe, emergency-stop and legacy underrun regressions remain enabled. |

These are functional tests. Host deadline certification, capacity sizing, performance comparisons and Machine IPC validation remain separate.

## Using the coordinator

1. Borrow the epoch's empty trajectory planner exclusively. Pass already sequence-validated continuous slices to `append`. Keep the inspected slice on a false result and service executor observations. An error reports invalid input or exhausted capacity. The caller still owns the ordered stream, lifecycle records, barriers and feedback.
2. Call `end` for the matching continuous end, including when the selected remainder is empty. An empty open cursor waits. An empty ended cursor reports `Exhausted` once. That result describes geometry only. It cannot release a barrier.
3. Call `solve` after input or selection changes. For `Pending`, drain route decisions and dispositions and process cancellation before calling `finish`. A superseded moving result is obsolete even if compilation failed. Invalid prepared input remains an error across selection. Send a current failure with its captured target to the executor and suspend publication until disposition.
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

Protected failure tests step the executor before and after B, during the alternative, at supply rest, before initial activation and during terminal execution. They withhold reply and route drains, revoke a ready successor, exercise protective overrides and check safe outputs. Driver tests force an infeasible continuation with a soft limit and exercise Feed Hold and Resume during protected motion. Stream failure at S cancels a private restart or revokes an admitted restart without adding execution credit. Session tests run a real interpreter error during motion through failed rest or operator Stop, check chronological reporting and canonical reconciliation, and admit a subsequent epoch.

Epoch tests deliver the terminal snapshot and drain in both orders across repeated empty, stopped, exact-stop and probe programs. Core tests withhold event and disposition drains, check the executed prefix and partial cursor against queued work, reject late commits and Run, and verify one fence for protected failure, disable, faults and emergency stop. Supply hold retains its epoch until explicit closure.
