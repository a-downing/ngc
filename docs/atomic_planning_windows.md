# Atomic planning windows and on-path stops on planner starvation

**Status — architecture accepted.** See the [Phase 1 findings](atomic_planning_phase1.md)
and [rolling proof search experiments](rolling_proof_search.md).
The [protocol specification](atomic_planning_protocol.md) and budgets are provisional.
[Phase 2](atomic_planning_phase2.md) retains both routes in the NRT planner.
[Phase 3](atomic_planning_phase3.md) implements pool admission and retirement in isolation.
[Phase 4](atomic_planning_phase4.md) executes admitted windows in an opt-in core mode.
[Phase 5](atomic_planning_phase5.md) connects opt-in shared Simulation through recovery, fencing and diagnostics. The [ordinary motion integration](atomic_planning_phase8.md) uses atomic windows in Simulation and Machine. The current packet and fault behavior is described below.

## Goal and scope

Every admitted window of continuous G64 motion should contain everything
the executor needs to reach rest on the prepared path, even if the planner
publishes nothing else. A late planner can cost machining time. It must
never require leaving the path, skipping a command or crossing an
unverified handoff.

Use a **window as the unit of admission** and **chunks as the units of
storage and execution**. Keep the existing timing-piece workload target.
Retain the on-path stopping trajectory the planner already computes.
If a valid successor is ready at the moving boundary, take it. Otherwise,
for ordinary starvation, follow the resident stopping trajectory all the
way to rest. Continue automatically from that exact point once a new
window is ready and run permission still holds.

The user accepts a full stop in this exceptional case. Do not splice a
late continuation into a decelerating stop, build a general trajectory
replacement mechanism, implement live feed override, or require a minimum
window duration as part of this change. No assumption about straightness,
CAM sampling density, or compressibility of the path is valid. A gentle
arc with thousands of very short moves must work too.

This concerns ordinary continuous motion in both Simulation and Machine.
Keep exact stops, triggered moves, probing, homing, jogging, operator Stop,
Feed Hold, emergency stop and fault handling distinct. Keep geometry
preparation shared with Preview. No PathTempo API change is assumed.

### Design decisions

- Keep prepared geometry immutable. Retain independent cursors for the
  moving exit and the stationary exit of each window.
- Allow one active window and at most one speculative successor, including
  work still being planned. Start with two fixed-capacity backend slots.
- Admit both routes together. At the moving exit the executor makes one
  irreversible choice. Both routes use the normal retimable cursor.
- Permit planning from the predicted stationary exit once the alternative
  is selected. Bind each one-use restart authorization to acknowledged
  rest and a specific acknowledged Run generation.
- On ordinary planning failure, finish the trustworthy resident path to
  rest and fail there. Inhibit restart. Operator and hardware protections
  retain priority.
- End each epoch with an ordered execution fence. Distinguish execution
  completion, abandonment, storage return and session completion.
- Preserve commanded spindle output during a healthy supply wait. Report
  the wait explicitly. Preserve existing operator and fault priorities.
- Fail explicitly if no permitted representation fits. Capacity pressure
  alone may never introduce a stationary cut.

## Implementation baseline

Read [the repository guide](../AGENTS.md) and [C++ style](cpp_style.md).
The reference checkout was NGC `8894e17` plus **uncommitted local changes**,
PathTempo `55547dd` and Ruckig `1be60cc`. Run `git status --short --branch`,
`git diff --stat`, `git log -1 --oneline` and `git submodule status --recursive`.
Preserve unrelated edits. A clean checkout of that NGC commit alone lacks
the timing-piece changes described below. Check the actual code before
assuming a feature is present.

The preceding experiment is recorded in
[Timing-piece window comparison](program_benchmark.md#timing-piece-window-comparison).
The default target is 350 timing pieces after spline knot subdivision.
An open chain normally collects 700, then searches for a legal moving cut
at or beyond 350 with at least 350 left. Geometry publication also has a
128-piece trigger at eligible anchors. These are workload estimates.
They do not bound chunk count, marker count, execution time or memory.
Predicted duration still helps size stop proofs. Infinite lookahead is
the diagnostic whole-chain mode. Ended chains drain their remainder.

On the first 30,000 Rosette relief moves, both tested feeds produced 22
prefixes of 350 pieces and a final 206. The dense straight fixture produced
middle windows with about 42 ms of execution. Early trials exhausted
queued motion. Improved speed selection and accelerated Simulation refill
coordination allowed the final trials to complete. Those trials did not
establish a worst-case throughput guarantee. Use deterministic starvation
injection even if the benchmarks never underrun again.

### Code map and current behavior

| Area | Read first | Relevant behavior |
| --- | --- | --- |
| Rolling planning | [TrajectoryPlanner.h](../src/include/machine/TrajectoryPlanner.h), `planWindow`, `splitPreparedGeometry`, `suffixStopFeasibilityPrefix`, `proveSuffixStop` | The class is named `TrajectoryPlanner` here. A temporary compiler reset to epoch 1 compiles a suffix section from exact boundary PVA to rest. The owning window retains the winning plan and its exact remainder. Both routes must pass verification before advancement. |
| Compilation | [TrajectoryCompiler.cpp](../src/TrajectoryCompiler.cpp) | Both continuous routes use verified quintics. Exact-stop commands use padded cubics. |
| Verification and publication | [TrajectoryPlanner.h](../src/include/machine/TrajectoryPlanner.h), [PlanningWindowPool.cpp](../src/PlanningWindowPool.cpp) | The writer validates the entire window before publication, including the junction between the moving exit and the on-path alternative. |
| Backend contract | [MotionBackend.h](../src/include/machine/MotionBackend.h), [ExecutionItemOperations.cpp](../src/ExecutionItemOperations.cpp) | A `PlanChunk` holds up to 256 execution spans, 256 markers and 16 scheduled events. Its exit requires continuation or declares a terminal packet. |
| Execution | [ProductionExecutorWindows.cpp](../src/ProductionExecutorWindows.cpp), [ProductionExecutorCore.cpp](../src/ProductionExecutorCore.cpp) | Two slots hold up to 40 packets each. A missing required continuation or discontinuity starts fault braking. An absent optional successor selects the on-path alternative. |
| Session and presentation | [PresentationTracker.cpp](../src/PresentationTracker.cpp), [MachineSession.h](../src/include/machine/MachineSession.h), [ProgramExecutionController.cpp](../src/ProgramExecutionController.cpp), [MachineSessionManager.h](../src/include/machine/MachineSessionManager.h) | Activation, completion, demand generations, paused state, program termination and synchronization all depend on ordered backend observations. |
| Hosts | [InProcessSimulationRuntime.cpp](../src/InProcessSimulationRuntime.cpp), [HostedExecutorRuntime.cpp](../src/HostedExecutorRuntime.cpp) | Both use the production core. Accelerated Simulation coordinates refill at batch start and during a batch. It can mask starvation. |
| Machine transport | [ExternalExecutorRuntime.cpp](../src/ExternalExecutorRuntime.cpp), [IpcProtocol.h](../src/include/machine/IpcProtocol.h), [IpcExecutorBridge.cpp](../src/IpcExecutorBridge.cpp) | ABI 16 carries one packet per indexed upload. Rebuild both endpoints together. Acceptance by a frontend ring does not establish executor residency. |

## Execution contract

PVA means commanded axis position, velocity and acceleration. A window
starts at an acknowledged stationary state or the exact moving exit of
its named predecessor. Its normal chain ends at a moving boundary B or
at a terminal stationary state. A moving window also owns a complete
alternative chain from B to a stationary point S on the prepared suffix.

```text
                  window A                      successor N
           A1 -> A2 -> A3 -> B ---- ready ------> N1 -> N2 -> ...
                             |
                             +---- no successor -> S1 -> S2 -> S (rest)
                                                               |
                                           fresh plan from S <-+
```

The normal chain and stopping chain of A must both be resident before
A1 can start. N1 is eligible only when the same condition holds for all
of window N. No ingress dequeue, frontend response, new proof or memory
allocation is needed between A1 and A2, A2 and A3, or S1 and S2. Internal
chunk boundaries still carry their ordinary ordered execution effects.

The stopping chain follows the prepared suffix under the same geometry
tolerance and dynamic verification as ordinary motion. It may speed up
locally before stopping. The requirement is a verified path to rest.
Its endpoint can lie inside a retained line, at a knot within a cluster
spline, at a prepared piece boundary or at the chain end.

### Moving seams and stationary endpoints

Verify the actual emitted polynomial on both sides of every moving seam.
The current C2 checks allow differences of 1e-8 in position and 1e-7 in
velocity and acceleration, measured by vector length. Compare reference
PVA at a retimed seam and carry the same rate and rate derivatives across
it. Check the resulting commanded state independently.

For S and terminal windows, certify the last normal polynomial at parameter
one. Require finite PVA, the intended endpoint within position tolerance
and velocity and acceleration lengths each at most 1e-10 before normalizing
both to exact zero. Reject larger residuals. Apply the usual RT position
checks. Establish rest on the final polynomial. Publish that same commanded PVA in the rest event and snapshot.
Use its position as the restart origin while retaining the precise prepared
cursor for geometry ownership. Verify the stationary restart entry against
both. A moving-seam check alone cannot authorize a stationary transition.

### One decision at the end of the normal chain

Window state is independent of lifecycle demand. Feed Hold can suspend
either route. Controlled Stop, disable, reset, emergency stop and faults
take precedence over ordinary route selection.

| Current state | Condition | Transition |
| --- | --- | --- |
| No window | Admitted initial window at an authorized stationary boundary | Start Normal under Run |
| Normal | Internal chunk ends | Advance within the resident chain |
| Normal | Terminal stationary endpoint | Complete normally and honor the next ordered boundary |
| Normal | Moving exit with a valid ready successor and no latched failure | Enter successor Normal without dwell |
| Normal | Moving exit with no ready successor and healthy supply | Close moving continuation and enter Alternative |
| Normal | Ordinary planning failure latched before moving exit | Close continuation and take the trusted Alternative, with restart inhibited |
| Alternative | Internal chunk ends | Advance within the resident alternative |
| Alternative | Reach S | Record stationary PVA and enter Supply held, or finalize a latched failure at rest |
| Supply held | Matching restart activates under its authorized Run generation | Consume restart authorization and enter Normal |
| Supply held | Ordinary planning failure | Inhibit restart and finalize failure at rest |
| Supply held | Confirmed chain end at S, no remainder or failure | Close the window and continue ordinary ordered completion |

Keep the core's servo tick order. Sample demand, converge it, process a
bounded batch of ingress, converge again, then advance motion. Today's
`serviceIngress` drains until empty. A concurrent producer can refill it.
Set a fixed per-tick service limit or capture the eligible queue boundary
at entry. Bound discard and cancellation work too. Only a
commit validated and consumed before advancement counts for that tick.
A complete upload waiting in ingress is late. Publish the branch choice
before any selected-route effects, even when the same tick crosses B
and several more execution spans. Carry unused tick time into the selected
route. Never splice late work into the alternative. A stationary exit
ends advancement for that window. Unused time cannot start a recovery.

A partial upload is ordinary lateness only while the peer and transport
are healthy. Reject obsolete work observably without faulting the current
route. A wrong predecessor or invalid seam on a current submission is a
protocol or discontinuity fault. Preserve discontinuity faults and
`PLAN_UNDERRUN_FAULT` for missing required continuations or broken
residency. Begin [fault braking](#loss-of-trajectory-integrity) from the
last trusted command. Ordinary planning failure has a separate disposition
described under [Recovery and lifecycle](#recovery-and-lifecycle).

### Identity and stale work

Assign monotonic window IDs within an epoch. Each submission declares
its entry kind (initial, moving continuation or stationary restart) and,
where applicable, its predecessor window ID. The permitted transition
depends on the core's state and that ID. Keep lifecycle demand generation
and storage generation independent. Reject exhaustion before an ID or
generation can alias a live or delayed reference.

For example, window 17 selects Alternative while 18 uploads. Moving
continuation of 17 is now permanently closed. Reject 18 even if its entry
position also happens to match S. At rest the core remembers the epoch,
17 and acknowledged PVA independently of the slot. Only a stationary
restart of 17 under the authorized Run generation can consume that
boundary. After window 19 starts, a
duplicate restart of 17 is stale. The epoch and window ID also locate
the NRT recovery cursor. No separate lineage or checkpoint ID is needed.

## Storage and publication

The initial design uses two preallocated executor-owned slots, separate
from the eight legacy slots. Each stores complete fixed-capacity
`PlanChunk` values in two contiguous ranges, normal first. The descriptor
carries epoch, window ID,
entry kind, predecessor, slot index and generation, range counts, terminal
flag, entry and exit PVAs, durations and bounded resource summaries.
For a restart, the window ID serves as the fresh submission ID and the
descriptor also carries the authorizing Run generation.
Keep source geometry, strings, presentation and diagnostic data in NRT.

```text
Free -> Writing -> Submitted -> Ready -> Active -> Free
```

1. The sole NRT writer reserves a free generation and fills it privately.
   Distinguish temporary unavailability from intrinsic capacity failure.
2. Validate counts, finite positive durations, identifiers, links, PVA,
   markers, scheduled outputs, resource budgets and proof results. Stage
   all event associations before submission.
3. Transfer ownership once through ordered ingress with release/acquire
   synchronization. The writer stops accessing submitted storage. The
   core checks the handle, epoch, transition, lifecycle and entry seam
   in bounded time. Acknowledge admission or rejection of the entire window.
4. RT traverses immutable indices and returns the slot once after its
   last read. Avoid whole-chunk copies such as the current by-value
   locals in `selectContinuationOrStop` and `completeSpan`. Never clear
   arrays, destroy containers or retire unused chunks individually in RT.
5. Allow a cancelled Writing slot, rejected Submitted slot or revoked
   Ready slot to return directly to Free after its last owner quiesces.
   Reserve a reliable return path for each slot, including rejection,
   cancellation and teardown. A cancelled writer must quiesce before reuse.
   Reject stale writes and commits by generation before accessing payload.
   Storage return alone never completes a command or frees pending event
   associations.

### Loss of trajectory integrity

An invalid moving admission interrupts the current packet immediately.
A missing required continuation or a failed continuity check interrupts
execution at the last trusted boundary. The executor freezes the selected
cursor, suppresses subsequent markers and requests safe spindle and digital
outputs. It generates a fixed-size Ruckig velocity stop from the commanded
PVA, including the current retiming. Any unused physical tick time is
available for braking. A stationary command can fault immediately.

This uses the operator Stop generator and configured physical axis limits.
The former precomputed brake capped each axis acceleration and jerk at the
smaller of the axis limit and the corresponding path limit divided by
sqrt(6). It also checked polynomial extrema before publication. The runtime
brake has no aggregate path proof, geometric constraint or advance soft-limit
proof. Both resident routes still require all their original position and
dynamic checks. A feasible route near a limit can now be admitted even if
an off-path fault stop would run out of travel.

Ruckig's velocity interface constrains acceleration and jerk. The executor
also checks fault braking speed against each configured axis velocity limit.
Check every generated position and projected limited joint before committing
a command. On a violation retain the last valid command and fault immediately
with `SOFT_LIMIT_INVARIANT_FAULT`. Invalid braking speed or generation failure
faults immediately with the original trajectory code. Neither case guarantees a ramp to rest.
Emergency stop and host protection can interrupt braking. Otherwise the
executor keeps motion enabled for braking, then faults at rest with
`PLAN_UNDERRUN_FAULT` or `PLAN_CONTINUATION_DISCONTINUITY_FAULT`.
Lifecycle demands cannot replace that outcome. Return the window with its
partial cursor and publish a fault fence. No branch decision, chunk completion,
stationary route event or controlled-stop acknowledgement is earned by the
abandoned packet.

### Storage and planning measurements for ABI 16

The Linux Release build used NGC `4fdfce5` as the baseline and PathTempo
`94bf251` for both builds. Sizes are in bytes. The two resident slots
include metadata and space for 40 packets each.

| Object | ABI 15 | ABI 16 | Bytes saved |
| --- | ---: | ---: | ---: |
| `PlanChunk` | 98,408 | 92,880 | 5,528 |
| Both resident slots | 7,874,464 | 7,432,224 | 442,240 |
| `window_transport::Channels` | 909,312 | 859,520 | 49,792 |

Each diagnostic used a fresh private copy of `1002_3d.ngc` with
`G10 L2 P1 Z-5` after `N15 G20` and `G49` before `N88265`. All four runs
used the velocity-targeted smoother at 20× and reported zero supply rests.
Motion time is `window_motion completed_total`. Planning times are per window.

| Mode | ABI | Motion (s) | Min (ms) | Average (ms) | Max (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Zero | 15 | 807.379872 | 0.205 | 5.233 | 10.107 |
| Zero | 16 | 807.379872 | 0.206 | 5.427 | 10.089 |
| Spatial | 15 | 782.972098 | 0.170 | 6.035 | 9.410 |
| Spatial | 16 | 782.972098 | 0.251 | 6.508 | 9.577 |

The old brake generation took 1.31 ms total in Zero and 1.08 ms in Spatial.
Average planning times increased in this single pair of runs per mode.
The samples establish the storage savings and unchanged motion duration,
but cannot isolate the effect on planning speed.

### Bounded resources and progress

Measure actual sizes of the chunk, descriptor, queue entries and complete
slots on supported platforms. Count normal and stopping chunks together,
including splits caused by markers, scheduled events and materialization.
Budget locked and prefaulted memory for Machine, including IPC staging.
Avoid large stack objects. A fixed pool cannot represent arbitrary paths.

For an oversized candidate, try an earlier legal cut, a lower boundary
speed or a different verified partition before committing. The 350-piece
target is soft. The current search generally starts at the target, so
earlier cuts need an explicit search path. Require positive progress,
bounded attempts and preservation of every proof. Include terminal and
unsplittable inputs. If no representation fits, return a specific capacity
failure with required counts and limits. Never retry an impossible
reservation indefinitely or discard geometry or events. If a prior
window is already executing, retain its valid stop and inhibit restart
on current planning failure. For oversized ended chains, search legal
moving cuts even when fewer than two workload targets remain. Relax the
workload target only. Distinguish failed stop proofs and bounded search
exhaustion from demonstrated capacity violations.

Preserve whole-chain diagnostic mode. If the verified whole-chain plan
cannot fit, report execution capacity failure without switching to rolling
cuts. Report candidate search exhaustion separately from a proved size
violation.

**Event capacity is an admission condition.** Assume the consumer stops
draining immediately after admission. Reserve space through the last
guaranteed rest, including outstanding events, all crossed markers,
chunk transitions, branch and rest notifications, and separate control,
fault and ownership-return reserves. Before N is admitted as A's successor,
cover A's remaining normal route plus its alternative. To admit N, cover
A's remaining normal route plus the larger event count of the two futures
(A's alternative or N's normal route and N's alternative). Release unused
credits only when the corresponding route becomes unreachable.
Maintain this invariant locally in the core, counting each event once.

```text
occupied entries + reserved future route events
    + reserved cancellation, rejection and control events
    + reserved terminal fence and fault events <= usable capacity
```

Emission converts a reservation into an occupied entry. Only dequeue
frees an occupied entry. Account separately for the bridge's pending
event and the IPC ring. The current core has 2,104 entries and the IPC
ring has 64. Never count downstream space as guaranteed core capacity.
Defer a successor lacking temporary credits and take the alternative if
it misses B. Reject an intrinsically oversized route before publication.
Bound outstanding requests and their responses, including stale attempts
and repeated Hold/Resume cycles. Backpressure ordinary requests before
they consume protection reserves. Stop, disable and emergency stop must
remain effective with a blocked consumer. Slot returns must progress
independently of the event stream.

**Servo work is a separate admission condition.** Derive a conservative
upper bound on execution spans, chunk transitions, markers and outputs
reachable in any servo period, including across both possible seams,
sub-servo motion and allowed retiming. Include ingress, cancellation and
snapshot work. Validate the bound against the host's deadline budget.
Reject or repartition before admission if it cannot be met. A traversal
cap that drops remaining tick time would change the trajectory.

One tick can finish A, enter N, reach N's moving exit, take N's
alternative and reach its S. Include both decisions, both slot returns,
all coincident effects and rest reporting. With one speculative successor
and ingress before advancement, N cannot have a ready successor in that
tick. Such short windows can force a protected stop even with ample
average planner throughput. Measure this separately from late planning.

Keep the scope of dynamic claims explicit. The current sub-servo jerk
exception bounds acceleration excursion within one quintic. It does
not prove a bound across all quintics sampled in a servo period. The
feed retimer selects acceleration authority from the starting reference
state. Exercise changing acceleration authority across seams, retain
existing retiming faults and report executed jerk separately. A stronger
cross-period or retimed dynamics guarantee requires a separate proof.

## Planning without rollback

### Immutable geometry and independent cursors

Retain ordered immutable prepared slices. A cursor identifies the chain,
slice and piece, precise curve distance or knot boundary, remaining
activation ownership, command references and boundary PVA. Reuse
`splitPreparedGeometry` and `geometryForPieces` for exact partitions.
Preserve one-sided knot samples and existing restrictions on legal cuts.
XYZ alone is ambiguous on loops and repeated positions.

For active A, retain the moving cursor B and stationary cursor S.
Compile at most one successor from B. It owns its own exit cursors.
Do not plan its successor until it becomes active. Enforce this in NRT
even when storage is free.

- On continuation, promote the successor and release A's recovery cursor.
- On alternative selection, invalidate speculative timing and permit
  planning from S. Recheck ownership before acting on either success or
  failure. Initially run one synchronous solve at a time. An obsolete
  solve must finish or cancel and release its candidate before the next
  solve starts. A cancelled upload still counts against its slot and the
  single upload limit until its writer quiesces.

For example, S can be three knot intervals beyond B inside a cluster.
A speculative successor might finish that cluster and consume two later
slices, or its own moving exit might precede S. In either case, S
identifies exactly what remains. Never rewind the interpreter, replay
parameter writes or rerun macros.

Track chain identity and receipt of `PreparedContinuousEnd` independently
of retained piece count. If S consumes all available geometry while the
chain remains open, wait for the next slice or end record. Only a confirmed
end with no selected remainder permits ordinary completion at S. The
current `endPreparedChain` accepts an empty window without recording the
end, so recovery needs explicit state here.

Validate stream sequence once. Retain later ordered messages, process
status and lifecycle records once, and keep barriers pending. Reclaim
slices only after all cursors and dependent metadata release them. Budget
pinned bytes, commands and pending messages, including shared cluster
data. Apply producer backpressure without blocking events, cancellation
or teardown. If finding a legal cut requires more history than the budget
allows and no consumer can free space, fail explicitly. At an exhausted
open chain keep enough space to inspect the next ordered message, including
an end or failure. Do not bypass intervening geometry to find an end.
If the next slice cannot fit and no progress can release space, report
capacity failure. Preserve feedback and cancellation progress independently.

### Verify and finalize a candidate together

1. Return the successful compiled suffix and exact remaining cursor from
   `proveSuffixStop` and `suffixStopFeasibilityPrefix`. Preserve the short
   proof, longer retry and reduced-speed search. Compile the matching
   prefix with private compiler state. Reuse the winning polynomials.
2. Apply `verifyContinuousPlan` to both routes. Check the actual
   materialized prefix exit against the alternative entry and any moving
   successor using existing continuity tolerances. Verify stationary
   completion, geometry, coupled dynamics, axis limits, soft limits and
   packet capacities. Preserve independent RT axis and projected joint
   checks. Retry eligible candidate failures before advancing any cursor.
3. Use temporary local IDs during compilation. After selecting a verified
   pair, assign permanent epoch-scoped chunk, branch, execution span and
   marker IDs from one allocator. Update predecessor links, activations
   and diagnostics consistently, preserving the current branch/chunk ID
   relationship. Validate final references before submission. Never reuse
   published IDs. Keep identifier allocation independent of compiler pose.

### Presentation and ordered completion

Track interpreter completion, execution activation and selected execution
completion separately. Register logical command presentation and block
lifecycle once. Map each physical marker to its logical activation in
NRT. Two alternative markers can reference the same activation. Apply
only the selected marker. Stage
physical associations without consuming deferred completions twice in
`PresentationTracker::observeCommand`. Resolve completion ownership on
the selected route, including nested blocks and commands that continue
across windows. A command active before B can extend beyond S. Retain
its completion boundary through restart without reactivation. Complete
a block only after its lifecycle closes and its last required selected
effect completes, preserving nested completion order. Discard unused
associations without completing blocks.

For an interior split, `lower_bound` assigns a station exactly at the cut
to the suffix. At B the selected outgoing route owns it. At an interior
S it waits for restart activation. Preserve stations already owned by
a whole piece at its endpoint and emit a final endpoint station on arrival
when no outgoing geometry owns it. Test both piece boundaries and interior
cuts. Preserve scheduled outputs exactly once through hold and resume.
Current spindle commands flush continuous geometry and compile separately.
Keep that ordering without introducing new in-window spindle scheduling.

When retiring an execution span, evaluate at exactly parameter one and
emit all remaining endpoint markers before advancing the cursor. Today
`elapsed * inverseDuration` can round below one even at full duration,
and the completion test uses a separate tolerance. Use a single completion
decision. At a seam order incoming endpoint effects, branch choice,
outgoing activation, scheduled outputs and parameter-zero markers in that
order, even with no tick time left. Activation owns zero markers even
if a hold prevents subsequent progress. Admission alone emits none.

The driver currently calls `releaseSynchronizationIfHeld` on chunk
retirement. Track an outstanding logical execution obligation through
branch selection, alternative execution, supply hold and recovery. Neither
zero outstanding chunks nor a returned slot proves completion. Require
ordered selected-route effects and acknowledged terminal rest before
releasing synchronization, M0, probes, tool changes or program end.
Keep the final Idle acknowledgement for program completion.

### Abandonment and the epoch fence

Today `completePlanStop` emits `ChunkRetired` even for queued work that
never ran, and `PresentationTracker::observeChunkRetired` can complete
blocks on retirement. Separate executed completion from partial abandonment,
never-activated work and superseded routes. On cancellation publish a
fixed-size disposition identifying the last executed cursor and affected
window identities. Release storage in bounded time. NRT discards unused
associations without iterating abandoned chunks in RT. Apply the same rule
to ready successors, restart cancellation, disable and fault cleanup.

For each live epoch, the executor appends an ordered terminal fence after the last
execution effects and dispositions, including on Stop and failure. Identify
the epoch and outcome. An intermediate supply rest is never this fence.
Normal completion still requests Idle after selected work completes.
That request seals normal execution and triggers the fence. Do not wait
for the fence before requesting Idle. Reject late submissions outside
the sealed execution stream and return their storage independently.
Stop and failure use their respective terminal acknowledgements. Match
the fence and the corresponding terminal observation in either arrival
order before finalizing the session operation or destroying its remaining
associations. Gate further epoch work once sealed. Continue draining
events even if `ProgramExecutionController` has observed a terminal
snapshot. Today `MachineSession::serviceProgramOperation` can return
before that drain. Never delay physical stopping or safe outputs for NRT.
If the peer is lost, invalidate outstanding ownership, mark unresolved
effects incomplete and enter Unavailable without waiting for a lost fence.

Reclaim abandoned physical mappings once their disposition orders all
earlier effects. Reclaim completed mappings after their last dependent
event and logical owner release them. Budget retained diagnostic history
separately from live recovery data. Repeated speculation must not grow
the live marker, chunk, retired-ID or execution-span diagnostic indexes
for the entire epoch.

## Recovery and lifecycle

Expose branch choice, supply rest and restart acceptance in ordered events
and current state in snapshots. Match epoch and window ID. A generic Held
snapshot, empty queue or legacy stop event cannot authorize recovery.
Keep the existing fatal default for unmatched stops with moving work.

### Planning failure

Classify a solve result against the executor's selected predecessor and
route. Discard an obsolete candidate's numerical or capacity failure just
as its success would be discarded. A stream error or invalid underlying
geometry still relevant to the selected path must propagate. Resolve
ambiguous ownership using ordered branch observations before treating a
candidate-specific failure as current.

After permitted retries fail, suspend publication and send a failure
indication tagged with the epoch and affected entry kind and predecessor.
The executor rechecks candidate ownership at consumption. If the moving
exit has closed onto Alternative, acknowledge a late failure specific to
that moving successor as stale and allow planning from S. A failure of
the selected recovery from S still applies. Epoch-wide stream failures
survive branch changes. Keep servicing controls while awaiting disposition.

Latch a current failure through epoch cleanup, independently of changing
Run and Feed Hold demand. Inhibit restart, cancel any unentered successor
and finish the trusted active normal chain and its alternative, or the
terminal normal chain. If B has already been crossed, protect the
selected route.
If already stopping on the alternative, continue it. If stationary with
no remaining active motion, fail there. Acknowledge failure at rest and
seal the epoch. Report the cause promptly, retain session ownership until
cleanup completes and reconcile the stationary backend position.

Do not route ordinary planning errors directly through today's
`beginFailureStop`, which requests an independent controlled Stop.
Feed Hold still suspends progress and requires explicit Resume to finish
the protected route. Operator Stop can abandon it. Loss of trust in the
active trajectory, emergency stop, disable, hardware fault or peer loss
overrides this disposition. Never wait for the planner to select a
resident alternative.

### Stationary restart

1. On alternative selection, NRT may compile from predicted S while the
   executor advances. Do not commit a restart during this motion.
2. At S, compare acknowledged stationary PVA with the retained exit using
   the same boundary checks. Fail closed on mismatch or missing cursor.
   If the chain is finished, close it without a zero-length window.
3. Otherwise keep the session active and service controls and faults.
   Before restart submission, service pending operator commands again.
   Planning is synchronous and the current planning progress callback
   only refreshes snapshots. Check the plan against acknowledged rest.
4. Require valid session authority. Bind the restart request to epoch,
   predecessor window, fresh submission ID and the exact acknowledged
   Run generation. The core checks the unconsumed rest boundary, entry
   PVA and matching current Run generation at admission and activation.
   Disable generic Held plus queued-work auto-start during supply hold.
   Consume the boundary exactly once at activation and report that event
   separately from admission. Never synthesize Resume.
5. A demand generation change invalidates a pending authorization, even
   if the latest-value mailbox coalesced Hold and Resume into a newer
   Run. A hold requires explicit Resume and renewed Run acknowledgement.
   A transient rejection or cancellation before activation leaves the
   stationary boundary available for a fresh submission after revalidation.
   Reject delayed duplicates. Stop, terminal failure, disable, reset or
   fault closes recovery for the epoch.
6. Executor demand consumption determines ordering. A Stop consumed
   before activation prevents it. A Stop consumed after activation invokes
   controlled stopping. Test both orders across IPC, including changes
   between admission and activation. Measure command latency during solves.

### Operator and lifecycle interactions

| Condition | Behavior |
| --- | --- |
| Feed Hold or resume retiming crosses B | Use the selected normal or alternative route and preserve retiming, marker and output cursors |
| Feed Hold reaches rest before S | Remain on the selected route until explicit Resume, then continue from the held cursor |
| S or a terminal stationary endpoint reached during retiming | Establish rest, finish retiming and preserve any operator hold until explicit Resume |
| Trajectory integrity fails during retiming | Brake from the actual commanded PVA and latch the fault |
| Operator hold at supply rest | Block automatic restart until explicit Resume and renewed Run acknowledgement |
| M0 | Expose the pause after prior selected effects complete. Require a Resume issued after the pause becomes visible |
| Controlled Stop | Abandon the epoch through existing stationary acknowledgement and cleanup |
| Current ordinary planning failure | Inhibit restart, finish the trusted resident path and finalize failure at rest |
| Disable, reset, emergency stop, fault, authority or peer loss | Prevent restart and preserve existing lifecycle, safe-output and Unavailable semantics |

Keep Feed Hold and M0 independently observable. A Resume can acknowledge
both when both are already established, consistent with the current
controller. It cannot pre-acknowledge a later M0. Never restart through
an unresolved pause. At confirmed program end without further motion,
finish ordered effects and the Idle handshake without requesting movement.

During a healthy supply wait retain the commanded spindle output for the
entire wait. Make the wait, spindle state and possibility of automatic
restart visible to the operator. Distinguish supply hold from operator
pause, idle and program completion. The wait has no duration bound and
can leave a rotating tool stationary in the cut. Keep Stop available and
measure its response. No automatic spindle timeout is introduced here.
Existing safe-output requirements
take precedence on faults, disable and emergency stop.

## Machine IPC and Simulation

Expose reservation, staging, commit, cancellation and disposition through
backend operations. Keep physical storage layout private to each backend.
Use a backend-local pool with one upload in progress. Reserve a slot
and acknowledge its generation, write indexed chunks, then commit.
Support cancellation and an explicit ownership return. A window larger
than the IPC ring must stream incrementally. The peer's NRT bridge
validates completeness and consistency before submitting the same core
descriptor as Simulation. No pointers cross IPC. Handle interrupted
uploads and producer loss. Continue servicing demand, controls, events,
returns and snapshots while waiting for storage or IPC space. Preserve
single-producer ownership and out-of-band emergency stop.

Version the ABI and validate sizes, capacities and supported features
on both ends. Rebuild both endpoints together. Preserve the existing
Machine failure and Unavailable semantics. Simulation should exercise
the same admission, branching and recovery state machine without IPC.
Ensure accelerated refill coordination can let the selected stop execute
and the session observe rest. Do not make a waiting planner and a paused
simulation clock depend on each other. Do not change physical servo
scheduling to wait for NRT work. Accelerated Simulation may wait for
refill only while the producer can progress without another executor
tick. Clear the wait when progress depends on activation, rest, demand
acknowledgement or storage return. Recheck this at batch start and
between ticks, including during cancellation.

## Deferred engineering decisions

Start with synchronous planning and two contiguous slots. Keep a single
backend publisher. Defer the final threading model, storage layout and
numerical budgets until measurements are available. If solve latency
prevents timely control service, evaluate one cancellable planning worker
returning private candidates to the session thread. If maximum-sized
slots waste excessive locked memory, compare a fixed chunk pool with
two descriptors. Preserve the same admission and ownership contracts.
The required bounds and progress rules apply to either implementation.

## Implementation sequence

Each phase should leave a buildable tree. Keep the legacy path functional
until the complete new path is tested. Never activate a partially
implemented recovery protocol on physical hardware.

1. **Characterize and specify.** Trace one normal and one extended
   suffix proof. Measure chunk, marker, event and memory high-water marks.
   Draw the slot and lifecycle transitions. Collect initial sizing evidence
   and use explicit provisional limits for tests. Add deterministic
   fixtures for today’s faulting behavior.
2. **Build an owning NRT window.** Retain the winning proof, exact
   remainder, branch metadata and unique IDs. Validate both alternatives
   offline. Compare the normal chain with the previous planner and prove
   no extra successful suffix solve is needed.
3. **Implement pool admission and retirement.** Add backend-neutral
   reservation, staging, commit, rejection and return mechanics. Test
   partial and stale publication, overflow, teardown and slot reuse in
   isolation. Preserve ordered legacy items and barriers.
4. **Execute complete windows in the core.** Implement bounded internal
   traversal, one branch decision per moving window, ordered effects, terminal completion
   and supply hold. Verify the entire chain can run with the producer
   suspended immediately after admission. Keep independent faults intact.
5. **Connect session recovery.** Update driver publication and outstanding
   accounting, branch-aware presentation, cursor selection,
   restart authorization, protected failure, epoch fencing and diagnostics.
   Exercise the real core in Simulation, including cancellation and
   repeated starvation.
6. **Bridge Machine IPC.** Implement the versioned transport, backend
   staging and acknowledgements. Run the same contract tests with the
   hosted runtime and hardware-free Linux IPC peer. Do not substitute
   Simulation for Machine validation.
7. **Enable and document.** Compare benchmarks, confirm resource bounds
   and evaluate measured control latency before enabling the new path.
   Update the relevant invariants in `AGENTS.md` only when they change
   in code. Document operator-visible supply hold and restart behavior.
   Remove obsolete paths only after proving remaining legacy and fault
   cases still have appropriate stopping coverage.

## Acceptance tests

Use deterministic tick stepping and a controllable publisher. Delay,
withhold or invalidate a successor at exact transitions. Sleeping an
arbitrary number of milliseconds is insufficient to establish ordering.

| Test | Evidence required |
| --- | --- |
| Intermediate starvation | Admit a window with more than eight total chunks and a multi-chunk stopping chain. Halt the producer. Every internal successor is available, the stop reaches S, and no extra producer action was needed. |
| Branch timing | Commit before, on and after the decision tick. Verify defined ordering, no dwell on valid continuation, irrevocable stop after selection, rejection of obsolete descendants and no duplicate restart. |
| Geometry | Use dense straight lines, a gently curving tessellated path, true arcs, junction blends, partial cluster splines, repeated positions and mixed feeds. Check path tolerance, monotone progress, seams, limits, stationary PVA and exact final endpoint. |
| Recovery | Exercise a short proof, longer retry, reduced cut speed, S before and beyond the speculative exit, stop inside a line or cluster, empty open chain followed by a slice or end, later slices already read, repeated starvation and an ended chain. Compare ordered source effects with uninterrupted execution. |
| Events and barriers | Cross multiple markers in a tick, at a split and at rest. Check scheduled spindle events, nested block completion, M0, synchronization, probe and program end exactly once. No abandoned branch effects. |
| Controls and failures | Hold, Resume, Stop, reset, disable, emergency stop, invalid PVA, missing legacy continuation, planner error and peer loss before selection, during stopping and at rest. Include Stop queued during planning, hold crossing B, hold before S, and a delayed duplicate restart. No unintended automatic restart. |
| Resources | Pool full, oversized window, partial upload, rejected descriptor, reused slot, blocked event drain through rest, worst-case sub-servo traversal, pinned-history exhaustion, stale epoch, cancellation, shutdown and repeated reuse. No leaks, unbounded RT traversal, allocations, waits or silent event loss. |
| IPC | Window larger than transport ring, interrupted upload, incompatible ABI, late commit, peer exit and fault propagation. Match in-process outcomes and lifecycle acknowledgements. |
| Endpoint precision | Use a 10 microsecond execution span with a marker at one, an outgoing zero marker and no residual tick time. Check ordering and exact-once delivery. Reject a terminal residual of 1e-8 even though it fits moving continuity tolerance. |
| Short windows | Cross both moving exits and finish N's alternative in one tick. Verify both returns, sampled acceleration, retiming behavior and all effects within the work bound. Refill ingress concurrently. |
| Restart generations | Admit under Run, then Hold and Resume before activation. Test observed and coalesced demand changes, stale retries, rejection followed by resubmission and Stop on either side of activation. |
| Failure ownership | Fail the obsolete B solve after Alternative selection. Separately fail current planning before B, during Alternative and at S. Verify protected rest, no restart on current failure and operator overrides. |
| Epoch cleanup | Deliver terminal snapshots ahead of markers and the fence, then reverse the order. Stop with partially executed and unentered work. Verify no false block completion, premature cleanup or wait on a lost peer. |
| Overlapping pauses | Reach S before M0 or program end during Feed Hold. Verify pause visibility, explicit Resume semantics and completion without unintended motion. |
| Pressure and reclamation | Admit A with insufficient remaining event credits for N. Stall draining, issue repeated Hold/Resume and stale requests, exhaust history before an end record and repeat thousands of abandoned candidates. Check reserves and live memory bounds. |
| Accelerated playback | Force waits on activation, return, rest and cancellation at batch start and mid-batch. Verify that the clock advances whenever the producer depends on a tick. |
| Fault braking | Admit a feasible on-path stop near a limit. Force a discontinuity and check the last valid command if the generated brake exceeds travel. |

Start with [test.cpp](../src/test.cpp), [ProductionExecutorCoreTests.cpp](../src/ProductionExecutorCoreTests.cpp),
[BackendConformanceTests.cpp](../src/BackendConformanceTests.cpp) and
[IpcTests.cpp](../src/IpcTests.cpp). Verify target names against the
current CMake configuration. Use these commands in an existing configured
Release tree.

```sh
cmake --build build
ctest --test-dir build --output-on-failure
```

Run Linux-only tests on the appropriate Linux host. Record missing platform
coverage explicitly. Do not perform physical motion as part of this plan.
For benchmarks use [the documented isolated fixtures](program_benchmark.md#rolling-spatial-window-benchmarks).
The local, untracked metric `Rosette-1200k.nc` already contains
`G64 P0.127` for 0.005 inches. Translate coordinates only in the isolated
Simulation copy. Run both 30k feeds, Adaptive, Pockets, the dense line,
the gentle curve, then Rosette 100k and 1.2M. Compare 1x and accelerated
Simulation separately. Measure planning and motion time, unsuccessful
searches, suffix costs, resident bytes, event pressure, minimum buffered
motion, stop frequency, restart latency and worst observed servo work.
Separate deliberately injected starvation from spontaneous occurrences.

## Evidence required before fixing capacities and enabling execution

- Measure complete slot and transport sizes, locked memory, pinned
  geometry and read-ahead high-water marks on supported hosts. Include
  simultaneous trial plans, materialization scratch space, finalization
  copies, two-slot turnover, IPC staging and presentation history. Measure
  copying time on short windows.
- Specify the event reservation arithmetic, bounded control admission
  and independent slot-return mechanism. Demonstrate progress with a
  blocked IPC event ring and no frontend drain through rest.
- Establish a conservative per-tick traversal bound and measure worst
  servo work across seams. Include cancellation and demand processing.
- Trace nested block completion across both routes and an open chain
  exhausted at S. Specify when selected presentation metadata can be freed.
- Measure worst observed Feed Hold and Stop latency during compilation,
  including obsolete solves. Separate command queue delay, demand delivery
  and executor response. Test delayed demands and
  commits independently. Confirm accelerated Simulation cannot deadlock
  while waiting for rest or ownership return.
- Check generated fault stops near soft limits.
  Retain all current protection pending separate review.
