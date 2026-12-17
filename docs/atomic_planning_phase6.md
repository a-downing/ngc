# Phase 6 Machine IPC integration

[Architecture](atomic_planning_windows.md) / [Protocol](atomic_planning_protocol.md) / [Phase 5](atomic_planning_phase5.md)

[Stage 6.8a](#stage-68a-live-linux-machine-connection) introduces live ABI 13. [Stage 6.8b](#stage-68b-hardware-free-machine-manager) exercises it through the Linux session manager. [Stage 6.8c.1](#stage-68c1-ordered-delivery-under-pressure), [6.8c.2](#stage-68c2-private-upload-and-finish-interruption) and [6.8c.3](#stage-68c3-protected-failure-interruption-and-shutdown) exercise delivery, upload and protected failure interruptions across processes. [Stage 6.8d.1](#stage-68d1-configured-shared-rt-execution) verifies shared execution under configured Linux RT hosting. [Stage 6.8d.2](#stage-68d2-configured-rt-deadline-fault) verifies a deliberately missed deadline during shared motion. Earlier sections describe the boundaries at their respective stages.

## Stage 6.1 portable transport contract

[WindowTransport.h](../src/include/machine/WindowTransport.h) defines a proposed ABI 13 extension. The [portable transport tests](../src/WindowTransportTests.cpp) and the Stage 6.2 pool use its records and transfer rules in process. The running Linux region remains ABI 12. Adopt the new layout together on both ends when the proxy and peer implement it. Keep legacy execution the default. Shared Simulation has its own selection.

The following rules apply when integrating the extension.

### Connection and channels

Use a fresh mapping for each connection. Keep one frontend identity issuer across runtime restarts. Bind both endpoints to the same nonzero session, explicit mode and independently resolved Machine servo period. Check the existing base identity, fingerprint, region and layout plus the extension contract on both ends before Running. Reject unsupported shared mode. The native fixed-size records assume both endpoints are built together. Initialize the snapshot mailbox after clearing mapped memory.

The session thread owns publication on the frontend and the peer bridge owns publication into the production core. The regular backend snapshot service retains its own consumer. Window snapshots belong to the window endpoint. Channel records without a session field are confined to their original mapping. Never retain pending bridge records across connection lifetimes.

### Publication

1. Register each Program or MDI epoch with the preceding demand generation before forwarding its Run. Preserve independent protective demand and emergency stop. Use the legacy item and control counts to keep a handoff behind prior ingress, including bridge-held records. Wait for servo ownership acknowledgement.
2. Reserve one peer slot. Match request, epoch and session. The frontend keeps the immutable plan and both physical association sets. The peer assigns the handle. Check return acknowledgement before the pool reissues a slot. The transfer guard checks the resulting generation again.
3. Stream indexed packets through the eight-entry upload ring. Validate the handle and index before writing resident storage. Count consumed records across the connection. The sole writer stops sending before posting Finish with the absolute number of uploads sent. Wait for that count even for cancellation. Do not start another upload during this interval.
4. Transfer completeness permits peer verification only. Validate the executable ranges and independently recompute resource bounds before submitting the descriptor to the core. A transport reply grants no admission, activation or restart authority.
5. After the last access, mirror the exact returned generation independently of event forwarding. Acquire each cell once before reuse. Retain associations until the corresponding disposition and dependent effects settle. A returned generation gives no execution credit.

### Delivery dependencies

Progress counts legacy events, route effects, dispositions and failure replies separately from zero for the lifetime of the mapping. Reject exhaustion before wrap. A through count names earlier records only. Never include a record in its own prerequisites.

The bridge needs an authoritative boundary for each dependency. A count of records already forwarded when polling a disposition is insufficient. Capture source publication counts at the producer or establish an equivalent ordered drain after acquisition. Include pending bridge records. For example, with 64 route effects forwarded and one earlier effect pending, retirement must cover all 65. Continue draining while a dependency is missing. Do not gate restart activation on its own subsequent route effects.

Preserve the core fence acquisition before the final drain. Join the drained effects, dispositions, ownership and terminal acknowledgement before releasing an operation. Peer loss instead invalidates the connection and leaves unresolved obligations incomplete. Preserve terminal Unavailable. No bridge wait may delay physical protection.

### Verification boundary

Run `cmake --build build` and `ctest --test-dir build --output-on-failure`. The portable target `ngc_window_transport_tests` checks negotiation, transfer bookkeeping, bounded rings, independent returns and delivery comparisons with manually supplied counts. It does not execute a window or demonstrate cross-process ordering. Stage 6.2 covers the next verification step inside the pool.

## Stage 6.2 peer-owned pool staging and common executable validation

[PlanningWindowPool](../src/PlanningWindowPool.cpp) accepts two mutually exclusive publication paths. Both use the same two resident slots, reply tickets, SPSC ingress and consumer. Window execution remains opt-in. Live Machine IPC stays at ABI 12.

### Publication and ownership

The existing Simulation writer uses `reserve`, `stage`, `commit`, `cancel` and `poll`. The frontend retains the Phase 2 geometry proof, exact prepared remainder, normal and alternative command records and logical activations. Local commit checks the associations against the validated resident markers and execution spans. The frontend must retain and validate those associations when sending packets to a peer. No geometry, plan pointer or logical completion authority travels in a packet.

For a peer, bind a fresh pool once with `bindPeer` on the sole NRT publisher. Supply the connection's return cells, independently resolved trajectory limits and a pool constructed with the Machine session identity and servo period. Keep the return cells alive through publisher shutdown. The peer stores the limits and period without constructing a planner.

1. `reservePeer` takes a Phase 6.1 Reserve record. The pool checks the submission identity and range counts. A free slot needs both its exact local return and the previous mirrored return acknowledgement. The transfer guard checks generation before issuance. A blocked slot does not prevent use of the other slot.
2. `stagePeer` checks the handle and index through Transfer before copying an Upload into private resident storage. Normal packets precede alternative packets in storage. Writes may arrive in any order. Duplicate or stale writes cannot overwrite a packet.
3. `finishPeer` checks Finish against the connection's absolute consumed upload count, including rejected records. The caller supplies that count. Both publication and cancellation wait for prior writes. Missing packets or failed verification leave the writer private. Supply missing indices or cancel after drain. A successful cancellation releases the slot without a disposition. Close the writer only after transport access has quiesced.
4. Successful publication enqueues one handle. Admission, activation and retirement remain consumer decisions. `pollPeer` returns value dispositions. A ticket is occupied by its handle generation even without an owning plan. It remains occupied through the final disposition. Independently mirror every exact local return, including cancellations, through Returns. Neither return nor ticket release earns execution credit.

### Common checks

Both writers verify the staged bytes against a local [packet verification policy](../src/include/machine/TrajectoryPlanner.h). Simulation takes its limits and sub-servo jerk period from the originating planner. The peer uses its bound settings. The verifier checks packet structure, quintic normal motion, each independent cubic stop tail, dynamic and position limits, branch links, endpoint PVA, moving continuity, stationary rest, marker ordering and physical identifier uniqueness. Continuous packets exclude scheduled outputs. The pool advances its per-epoch physical identifier high-water marks only on successful publication, including the unselected route and independent tails. The frontend allocator still consumes IDs for discarded speculative plans.

The pool recomputes marker totals, durations, normal exit branch, incoming work and normal suffix work from resident packets. It checks per-tick work through each independent tail. The consumer still checks the authorized boundary, combined moving seam work and route event credits. All packet scans and validation allocations remain on the NRT writer.

### Verification boundary

The portable [pool tests](../src/PlanningWindowPoolTests.cpp) compare descriptors for a real rolling plan and a 33-packet terminal plan. They exercise source destruction before commit, partial and duplicate uploads, stale handles, delayed cancellation, blocked returns, reuse, outstanding dispositions, malformed packets, inconsistent seams, ID reuse, independent tail limits and resource exhaustion.

The Windows Release build passed all 14 tests twice consecutively with `ctest --test-dir build --output-on-failure` (30.36 s and 28.71 s).

These tests use an in-process pool and explicit transfer counts on Windows. No live bridge, Linux hosted runtime, cross-process ordering, peer-loss handling or physical hardware was exercised. Linux Machine acceptance still requires the hardware-free production IPC peer. Simulation results provide no Machine validation.

## Stage 6.3 portable peer publication bridge

[PeerBridge](../src/include/machine/WindowPeerBridge.h) connects the proposed [transport channels](../src/include/machine/WindowTransport.h) to a fresh shared production core in process. The [implementation](../src/WindowPeerBridge.cpp) owns the NRT publisher side of the peer pool. Construction checks shared mode, session, reference period and layout against the core and binds the peer verification limits once. The core and initialized channels must outlive the bridge. Use a new set for each connection.

### Service and ownership

Call `service` from the sole peer publisher. Each pass handles at most one upload, one request, one reply, one route effect, one disposition, one snapshot and both return cells. Finish can run the full bounded NRT verification of a resident window. A full output ring retains one pending value for that channel. A blocked reply prevents the next request from taking effect. It never repeats a reservation, publication or cancellation. False signals a terminal transport error. Ordinary backpressure requires another service pass.

The host still owns demand, emergency stop, legacy ingress and legacy events. Keep protective demand independent of publication and reply progress. Register before Run using the core's preceding published demand generation. Cancellation of registration is available only before demand advances. Supply absolute counts of legacy items and controls accepted by the core, excluding pending ingress. Stage 6.5 counts legacy events at publication in the core, including any record pending at the host. Enter and Leave wait for prior ingress and the servo's actual ownership decision. Leave also checks pending route and disposition delivery. The frontend must still drain through the acknowledged counts.

### Transfers and delivery

- Use increasing, nonzero request IDs per connection. Reserve requires the registered, open epoch and acknowledged window ownership. The bridge tracks the issued generation independently for each slot.
- Every dequeued upload advances the absolute count, including stale records. A stale handle cannot alter another transfer. A duplicate or invalid index on the current writer retains its first error until cancellation. A missing index alone permits another upload and Finish. Finish waits for the advertised count and rejects an overrun. Cancellation waits for the same drain and remains available after epoch closure.
- A successful non-cancelling Finish means the pool verified the executable and submitted its handle. Only the core admits and activates it. An upload already staged at the moving exit can still miss that exit. The bridge never chooses a route, consumes a stationary authorization or awards logical completion.
- The core captures the cumulative route count in its private fixed-size pool report at disposition production. The bridge forwards that count and the number of earlier dispositions. Retirement covers earlier effects even when the route ring and the bridge's pending entry are full. Activation excludes the new route's subsequent effects. The frontend must join these counts with actual delivery before releasing associations. Latest snapshots, transport replies and independently mirrored returns carry no execution credit.
- After input access stops, `closeWriter` abandons unfinished requests and releases private storage. Call `quiesce` only after the last core access to return active, ready or submitted slots. For a connected drain, keep servicing outputs until `drained`. This reports transfer to the rings only. It cannot replace an epoch fence, frontend drain or terminal acknowledgement. Discard pending values with a lost connection.

### Verification boundary

The [pool test target](../src/PlanningWindowPoolTests.cpp) exercises the portable bridge with a manually stepped production core. Cases cover a 33-packet transfer, delayed Finish and cancellation, malformed executables, stale requests and generations, blocked acknowledgements and dispositions, slot reuse, protective Stop, interrupted teardown and both sides of the moving exit. A blocked 64-entry route ring retains the full 166-effect retirement dependency.

The Windows Release build passed all 14 tests twice consecutively with `ctest --test-dir build --output-on-failure` (29.05 s and 28.30 s).

Live Machine IPC remains ABI 12 and applications retain legacy publication by default. Frontend proxy integration, protected failure and fence transport, host wiring and Linux process tests remain separate. Windows in-process results do not validate Machine, cross-process ordering, process loss, realtime deadlines or physical hardware.

## Stage 6.4 portable protected planning failure transactions

[PeerBridge](../src/WindowPeerBridge.cpp) services the dedicated failure channels against the shared [production core](../src/ProductionExecutorWindows.cpp). This stage ends at delivery of ordered failure replies to the transport rings. A failure can occur before publication or during either route. Its disposition needs the core's branch decision and the earlier execution effects. Epoch closure additionally needs legacy event ordering across ownership changes and a terminal observation. Fence forwarding, the remaining delivery dependencies and the frontend proxy are separate work.

### Transaction ownership

- The sole frontend publisher suspends publication and sends one failure at a time. Use increasing nonzero failure request IDs across the connection, independent of ordinary requests and demand generations. The fresh mapping supplies session identity. The peer preserves the ID through the core, including the existing local failed-rest fence. Simulation continues assigning its own IDs.
- Each service pass takes at most one failure request and forwards at most one failure reply. A blocked ordinary reply or a Finish waiting for uploads cannot hold up the failure transaction. A blocked failure reply retains one pending record. The core's dedicated two entries cover the latch and terminal result without spending route or disposition credits.
- A replay, wrong epoch, missing ownership, closed publication or epoch-wide request carrying a predecessor receives a transport Stale reply with window zero. It has no branch authority. The servo decides candidate freshness. A moving failure after alternative selection returns Stale with the selected window. Drain the ordered decision before considering recovery. A selected restart failure or current stream error remains effective.
- While a failure is outstanding, Reserve and non-cancelling Finish cannot publish. Continue draining private uploads and cancel at the exact upload count. A latch keeps publication closed for that epoch. The core protects the selected route through AtRest unless interrupted. Protective demand and emergency stop remain independent. Leave waits for the failure ticket and pending reply, and its acknowledgement includes the forwarded failure count.

### Ordering and teardown

The servo copies cumulative route and pool disposition counts into each fixed-size failure report at production. This includes earlier records still in the core or pending at the bridge. Each wire reply also names the number of preceding failure replies. A transport rejection depends only on preceding failure replies. The counters cannot wrap. No planner work or allocation enters the servo path.

AtRest carries the core's commanded state and branch. Match them to the selected effects before settling execution. Neither a failure reply nor storage return awards logical completion or substitutes for an epoch fence. After input closure and the last servo access, quiescence returns resident work and resolves an accepted but unconsumed or still latched failure as Interrupted. Drain queued replies while connected. A lost connection grants no completion.

### Verification boundary

The [portable pool tests](../src/PlanningWindowPoolTests.cpp) step the shared production core in process. They cover stale identities, the moving decision and selected restart, initial failure under ordinary reply pressure, private cancellation during a pending Finish, blocked failure replies through Stop, and teardown before and after latch. With route and disposition forwarding blocked, the latch covers 82 effects and two dispositions. Failed rest covers 166 effects and three dispositions. Stage 6.5 extends these tests to inspect the forwarded fence.

The Windows Release build passed all 14 tests twice consecutively with `ctest --test-dir build --output-on-failure` (29.83 s and 28.82 s).

Window execution remains opt-in and live Machine IPC remains ABI 12. Windows verification does not exercise Linux hosted execution, the hardware-free cross-process IPC peer, process loss, realtime deadlines or physical hardware. Simulation provides no Machine validation.

## Stage 6.5 portable peer epoch fences and delivery dependencies

The [peer bridge](../src/WindowPeerBridge.cpp) forwards the [core](../src/ProductionExecutorWindows.cpp) seal through the proposed one-entry fence ring. This completes the peer side of ordered publication in the portable harness. The frontend must still consume these dependencies, retain associations and join the terminal observation. The host retains the sole legacy event reader and services demand independently.

### Source ordering

- The core captures cumulative legacy event, route effect, disposition and failure reply counts at each ownership decision, disposition, executor failure reply and fence. Counts cover the connection across handoffs and epochs. Count successful legacy publications including direct fault events. The host must forward each event once in order, including one held outside the core. The bridge takes only accepted item and control counts from the host.
- Each report excludes itself and later effects. For example, a retirement during protected completion can depend on the latch. AtRest can then depend on retirement. Activation never depends on the effects of the route it starts. The servo publishes the ownership counts before releasing its handoff decision.
- Rejected transport failures share the failure sequence with executor replies. Only the holder of the single failure ticket advances it. The peer records a rejection before forwarding it. The servo can sample the atomic count while producing other reports. A transport rejection itself depends only on preceding failure replies. Saturation invalidates delivery without wrapping or interrupting protection.

### Seal and teardown

Acquire a core fence before the pass drains effects. Forward its session, epoch, result, generation, failure request and partial legacy cursor unchanged. Keep one pending copy under ring pressure and refuse new registration while it is pending. Continue servicing the other channels, private cancellation and independent storage returns. A later Stop or fault cannot rewrite an earlier seal. Supply and terminal window rests alone produce no seal.

A fence can arrive before any of its prerequisites. Continue draining through the captured counts and settle outstanding transactions and ownership. Require the matching terminal acknowledgement before releasing the operation. Neither the seal nor transport delivery earns logical credit. After quiescence, bridge drain includes both an unread core fence and a pending wire fence. The host must drain its own legacy path separately. Interrupted teardown cannot manufacture a missing seal. Discard undelivered state on connection loss.

### Verification boundary

The [portable tests](../src/PlanningWindowPoolTests.cpp) manually step a shared production core. They cover mixed legacy and window ownership, a held legacy event and partial Stop cursor, repeated registration and stale identities, blocked route, disposition, failure and fence rings, interrupted Finish and protected motion, direct host fault and quiescence. Under pressure the failed-rest fence covers 166 effects, three dispositions and two failure replies before full delivery.

The Windows Release build passed all 14 tests twice consecutively with `ctest --test-dir build --output-on-failure` (29.55 s and 29.20 s).

Window execution remains opt-in. Live Machine IPC stays at ABI 12. Frontend proxy integration and coordinated Linux endpoint adoption remain separate. Windows in-process tests do not validate Linux hosted execution, hardware-free cross-process Machine IPC, process loss, realtime deadlines or physical hardware. Simulation provides no Machine validation.

## Stage 6.6 portable asynchronous frontend proxy

[FrontendProxy](../src/include/machine/WindowFrontendProxy.h) is the sole frontend publisher and window reader for one explicitly shared connection. The [implementation](../src/WindowFrontendProxy.cpp) uses the proposed channels with [PeerBridge](../src/WindowPeerBridge.cpp) in process. It ends at ordered delivery to an NRT caller. No application selects the proxy. Live Machine IPC remains ABI 12.

### Publication and interruption

- Construct the proxy with the independently expected connection and peer handshake. Keep the initialized mapping alive until the last call. Register before Run and wait for the matching successful reply. Supply cumulative legacy item and control counts at registration and entry, including ingress still pending at the peer. Stop legacy publication during handoff. Keep demand, emergency stop, legacy event delivery and the ordinary snapshot reader independent.
- A successful post queues one request. Wait for its reply before issuing another ordinary request. A full ring leaves the operation unposted. The independent failure ticket can progress during a transfer or a delayed Finish. Continue servicing while blocked.
- Reserve pins the immutable candidate in one of two tickets. The frontend shares the [pool's](../src/PlanningWindowPool.cpp) plan description and checks both physical marker association sets before posting. The peer assigns the storage generation. Stage one indexed packet per call and count successful writes across the connection. A full upload ring permits retry at the same index. Finish freezes the writer at the exact count.
- If Stop or failure intervenes, resolve any pending reservation or Finish. Cancel a remaining private writer even after sealing. Successful non-cancelling Finish means peer verification and submission. Only a subsequent admission and activation permit entry. A committed writer must settle by disposition. Cancellation consumes its reserved window ID. Preserve the planner's independent physical ID allocator.

### Delivery and cleanup

Call `service` with the cumulative number of legacy events already delivered by the host. Apply each returned observation before calling again. Each pass checks the seal first, services both return cells and holds at most one record per ordered channel. It delivers at most one observation. A monostate means no delivery this pass. A missing optional signals terminal connection failure.

Acquiring a fence closes publication immediately. Delivery waits for its source counts. Handoffs, dispositions and protected failure replies also wait for their own prerequisites. The proxy counts records only as it hands them to the caller. Early dispositions wait for Finish, and route effects wait for the corresponding activation. Retirement can depend on a failure latch while failed rest depends on that retirement. A disposition carries the original plan through delivery even when the peer has already returned storage. Only the caller's selected execution accounting can award logical credit.

`drained` requires fence delivery, settled requests and tickets, acquired returns and acknowledged legacy ownership. The session must separately join the matching terminal observation and reconcile any partial work. On loss call `disconnect`, abandon unresolved work without credit and preserve terminal Unavailable. Disconnect never reports a successful drain.

### Portable boundary at the end of Stage 6.6

The [prepared driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h) at Stage 6.6 registers and requests Run in one call. [WindowExecution](../src/WindowExecutionAccounting.cpp) treats cancellation as synchronous and handles commit immediately. A pending Finish may already have transferred ownership when cancellation arrives. Treating enqueue as success or waiting inside those calls would break ownership or control servicing.

A separate portable integration step must adapt the driver and session to pending transactions, connect ordered delivery to existing branch accounting and recovery, and join drain with terminal acknowledgement. Exercise that path against the portable peer before coordinating both Linux endpoints. Keep the exact prepared cursor, matched stationary evidence and current Run generation with the existing recovery authorities. The proxy grants no restart permission.

### Verification boundary

The [portable pool tests](../src/PlanningWindowPoolTests.cpp) manually step a shared production core and both transport endpoints. They cover delayed legacy delivery, on-time and late successors, upload pressure, stale identities, rejected executables, Stop during Finish, cancellation, epoch rollover, interrupted failure, connection invalidation and plan lifetime. With Finish delayed and the route ring full, the proxy observes storage return independently, delivers the latch after 82 effects and waits for all 166 effects before retirement, failed rest and the fence.

The Windows Release build passed all 14 tests twice consecutively with `ctest --test-dir build --output-on-failure` (28.88 s and 28.60 s).

Windows exercises the platform-independent code in process. Linux hosted execution, hardware-free cross-process Machine IPC, process loss, realtime deadlines and physical hardware remain unverified. Simulation provides no Machine validation.

## Stage 6.7 portable driver and session integration

The accepted [Machine IPC design](atomic_planning_windows.md#machine-ipc-and-simulation) puts publication behind backend operations. Stage 6.7 covers two connected parts, pending transactions and ordered session execution. Both run through the same portable endpoint. The tests exercise their interaction through operation release, so neither needs another portable implementation stage. Coordinated Linux host and peer adoption remains separate. No application selects the new endpoint. Live Machine IPC remains at ABI 12.

### Pending transactions

Construct [FrontendBackend](../src/include/machine/WindowFrontendBackend.h) with a fresh legacy endpoint, initialized channels, expected connection and peer handshake. The adapter owns one [proxy](../src/WindowFrontendProxy.cpp). Route all legacy publications, control submissions and event reads through the adapter for the connection lifetime. It counts successful ingress and delivered events. The peer host must count accepted ingress independently. Preserve the separate snapshot consumer, demand mailbox and emergency stop path.

- [Driver](../src/include/machine/PreparedTrajectoryExecutionDriver.h) begin accepts a pending registration. Defer Run and all prepared publication until the matching reply. A queued Feed Hold starts held. Stop can overtake registration. If the peer registered first, wait for the ordinary Stop fence. If the preceding generation is already stale, no epoch was registered. Require the matching stationary Stop acknowledgement without inventing a fence. A rejected initial demand requests registration cancellation.
- Enter and Leave retain the previous owner's obligations through the peer's ordered reply. The session keeps servicing commands and observations. The local shared endpoint still completes registration and private publication inline.
- [WindowExecution](../src/WindowExecutionAccounting.cpp) distinguishes Busy, which permits retry, from Pending, which owns one reply. Retain the immutable candidate and original identity while reserving. Stage by index. A full upload ring leaves the index unchanged. Resolve an outstanding Finish even after interruption. Success transfers responsibility to the peer and requires a disposition. A private writer still requires acknowledged cancellation. A moving reservation that arrives after alternative selection is cancelled without restoring the obsolete cursor.
- Verification and submission, admission, activation and retirement remain distinct. A return frees storage independently. Only ordered selected execution effects advance logical activation and completion. The adapter holds one delivery between proxy service and application, with no new history or servo work.

### Recovery, failure and release

Service the proxy once per driver pass. Apply the delivery before the next pass. An acquired seal closes publication even while its dependencies delay delivery. The existing coordinator retains the exact prepared remainder and allocates fresh physical IDs. Automatic restart still needs ordered supply rest, matching stationary window snapshot, branch and PVA, and a current acknowledged Run. Recheck after yielding to controls. A superseded private restart is cancelled. An already submitted restart awaits the core's decision.

The independent failure transaction can proceed while an ordinary request is pending. Keep the selected associations through failed rest, check the reported branch and position, and reconcile only after protected completion. The [program controller](../src/ProgramExecutionController.cpp) joins the terminal observation with the driver drain in either order. Drain requires the matching delivered fence, settled tickets, acquired returns and acknowledged legacy ownership. On connection invalidation the driver drops unresolved ownership, emits BackendUnavailable to the session host and reports no successful drain.

### Verification boundary

The [portable tests](../src/PlanningWindowPoolTests.cpp) step the production executor core, peer bridge and frontend together. A MachineSession test runs Program and MDI epochs across legacy motion, continuous windows and M0. Driver and controller cases cover Stop on both sides of registration, initial Hold, both terminal observation orders, moving continuation, delayed Reserve across alternative selection, restart cancellation and fresh recovery, protected stream failure, interrupted Finish and stale connection teardown. With a successful Finish reply withheld through supply rest, independent return and stationary Stop acknowledgement precede delivery. Releasing the reply settles only the executed prefix.

The Windows Release build passed all 14 tests twice consecutively with `ctest --test-dir build -C Release --output-on-failure` (29.14 s and 28.69 s).

Windows verification is in process. It provides no Linux hosted scheduling, cross-process Machine IPC, process-loss, deadline or hardware evidence. Machine acceptance still requires the hardware-free Linux IPC peer. Simulation results do not validate Machine.

## Stage 6.8a live Linux Machine connection

The [accepted Machine boundary](atomic_planning_windows.md#machine-ipc-and-simulation) requires one publisher per side, executable verification in the peer and the same core selection rules used by the portable path. Wiring just the new rings or just a hosted core would leave no way to verify the ownership transfers. This part therefore runs from a real [external runtime](../src/ExternalExecutorRuntime.cpp) through an independent [hardware-free process](../tools/ngc_ipc_test_peer.cpp) to a ticking [hosted core](../src/HostedExecutorRuntime.cpp). It includes direct MachineSession Program and MDI operations. Application selection, broader fault injection and configured RT acceptance remain separate.

### Connection and lifetime

- Rebuild both endpoints. [ABI 13](../src/include/machine/IpcProtocol.h) includes both channel sets in every mapping. The peer checks the backing object size before mapping. Both endpoints check the base layout, capacities and identity, then compare the offer or answer against their own contract, connection ID, mode and servo period. The frontend issues a fresh ID even across failed starts. Both snapshot mailboxes are initialized after clearing storage.
- Legacy is the default. Set `ExternalExecutorRuntimeConfiguration::mode` to `window_transport::Mode::Shared` with the Machine servo period for the hardware-free peer. The peer requires machine configuration and binds its own trajectory limits. The physical peer advertises no shared support and rejects that request before invoking its runtime factory. No application or physical configuration opts in.
- MachineSession takes a reference to the motion endpoint before power-on. Its address stays fixed. The driver obtains the current window interface at epoch start. The frontend destroys its adapter before unmapping. Never carry a window interface, generation or in-flight reply into a new mapping.
- The session publisher uses the adapter for all shared-connection wire items, controls and legacy events. Local interrupted-Resume refusals stay outside both transport counts. The regular observation consumer reads only execution snapshots. The window proxy reads its separate stationary evidence. Demand and emergency stop bypass both publication and ordered delivery.

### Peer service and teardown

The [host bridge](../src/IpcExecutorBridge.cpp) services ordinary outputs, demand and bounded legacy ingress, then one [window bridge](../src/WindowPeerBridge.cpp) pass. It counts successful core ingress independently of frontend enqueue. A pending item still blocks a later handoff. If Stop seals first, the host can discard a rejected item from that closing or sealed epoch. The bridge accounts for its wire index separately so the next registration can progress. Injecting a synthetic rejection into the core event sequence could satisfy a later dependency early. An unexplained shared ingress rejection invalidates the connection.

Only indexed packets and fixed records cross the mapping. The frontend retains exact geometry, associations and planner IDs. Finish confirms verification and submission. Core admission, activation, selected effects, retirement and independent storage returns retain their separate roles. Existing recovery and protected failure rules apply. The host adds no servo work beyond selecting the existing shared core mode.

The session joins terminal acknowledgement and ordered drain before normal release. Connection shutdown closes the writer, disables and stops the runtime, then quiesces remaining pool ownership after the last servo access. A checked safe shutdown cannot settle missing logical effects. On process loss the frontend invalidates the proxy without waiting for a fence. The driver reports BackendUnavailable and the Machine session retains terminal Unavailable.

### Linux regression coverage

Run `ctest --test-dir build -R '^ngc_ipc_window_tests$' --output-on-failure`. The [Linux cases](../src/IpcTests.cpp) use the non-realtime hardware-free peer in another process. They check period and connection disagreement, default legacy mode, Stop overtaking legacy ingress, registration after abandonment, Program and MDI rollover, M0, power cycling, pending publication interruption and loss during motion. A single 1,100-marker window exceeds the eight-packet upload ring. The test withholds ordered reads through stationary observation, then requires every logical activation and completion through the 64-entry route ring. A separate starvation case requires supply rest, restart activation and the final commanded endpoint. Stream failure must finish the selected route and reconcile the failed rest before releasing the epoch.

The portable pool and transport tests still supply deterministic interleavings, including blocked individual channels and both terminal observation orders. These in-process tests and Simulation provide no Linux process or scheduling evidence.

### Remaining Stage 6.8 boundaries after 6.8a

- Exercise the manager's asynchronous snapshot owner and complete service lifecycle with explicit shared selection in a hardware-free host. Include homing, jogging, probes, queued Hold and Resume at restart, and terminal Unavailable during a paused operation.
- Add deterministic cross-process interruption points around Finish, failure latch and fence forwarding. Cover frontend disappearance during private upload, backend loss with blocked delivery and shutdown during active protection. Verify independent return observations and both terminal observation orders under forced pressure.
- Separately validate the shared path on a configured Linux RT host, including locked memory and deadline faults. The existing optional `--realtime` run exercises the configured legacy manager path. Ordinary Linux success makes no realtime or physical hardware claim. Keep physical selection disabled.

### Linux Release results

A fresh Clang/Ninja Release build at `201b3bb` passed 16 of 19 permitted CTest entries before implementation. After the change, two consecutive runs passed 17 of 20 each (60.14 s and 60.19 s). Both runs passed the portable window tests, the legacy Linux IPC suite (42.71 s each) and the new hardware-free cross-process suite (9.64 s each).

```bash
ctest --test-dir "$build" -E '^ngc_mesa_backend_configuration$' --output-on-failure
```

The excluded test invokes the physical Mesa executable even with configuration-only arguments. No physical executable was launched for Mesa. The sandbox initially denied the simulated UDP responder socket. The baseline and both reported runs used loopback access. No optional configured RT run, hardware operation, commissioning or deadline qualification was performed.

The same three failures occurred before and after the change. The suites stop at their first failing assertion within each affected executable. Later cases in those executables remain unverified.

- `ngc_tests` stops observing Simulation once the first continuous horizon appears. A temporary isolated diagnostic saw active motion at X = 0.00106667 at that point and X = 0.01215 later. The assertion requires X above 0.01 during its observation interval. This result depends on relative planning and motion timing.
- `ngc_mesa_tests` expects a following-error fault immediately after changing the output command. The fixture supplies no intervening feedback sample after the stationary rebase. The adapter compares the sampled target, which still reflects the rebased position.
- `ngc_physical_backend_tests` expects a fake startup Stop reply with control status 1 to fail. The current Huanyang write-control path checks transaction success and payload length without testing that status byte. Device semantics were not validated.

These failures remain open. No existing assertion, physical behavior or Simulation timing was changed to obtain the IPC results.

## Stage 6.8b hardware-free Machine manager

The manager lifecycle forms one independently testable boundary. The same [MachineSessionManager](../src/include/machine/MachineSessionManager.h) owns command admission, asynchronous observations and operation release across service motion, timed programs and power transitions. These cases use the existing ABI 13 peer. Forced transport interleavings and configured RT scheduling need separate fixtures.

### Selection and observation

Construct the Linux manager with `SharedMachinePeerForTesting` and a loaded Machine configuration. Supply the explicit path to `ngc_ipc_test_peer.exe`. This constructor replaces the physical executable, omits the physical configuration and selects shared mode with ordinary scheduling. It retains the configured Machine file, fingerprint calculation and servo period. Select Machine control authority before power-on. Ordinary construction keeps Machine on legacy execution. Simulation selection remains independent.

During a timed operation the manager's observation thread alone drains the execution snapshot mailbox and timing ring. The program thread services ordered window delivery and the separate stationary evidence. A live position or a stopped sample alone cannot release an epoch. After peer loss the final observation drain can still return the last moving sample. The manager preserves that historical observation and suppresses the active-motion flag whenever power is Unavailable. This does not certify stationary motion or successful shutdown.

### Cross-process regression coverage

Run `ctest --test-dir build -R '^ngc_ipc_window_manager_tests$' --output-on-failure`. The [tests](../src/IpcTests.cpp) launch independent hardware-free processes.

- A Program with 1,000 source lines uses G64 P0.0001 so the planner receives enough retained primitive sections for a moving cut. After the first commit a test callback sets the prepared pump budget to zero. Demand, commands, ordered observations, timing and the peer servo continue. The test requires a partial supply rest, queues Feed Hold, restores the planning budget and checks that the acknowledged hold prevents restart. Queued Resume must produce restart activation, the final endpoint, a completed fence and no live tickets.
- During MDI the asynchronous motion snapshot must match the new planning epoch. Continuous execution then hands off to the peer's triggered probe. A subsequent Program receives queued Stop during motion. Its partial endpoint and stopped fence must settle before power-off. After power-on the new peer homes all joints, runs a leased jog through renewal and requested stop, then completes another shared Program. The jog fixture derives its lease ticks from the Machine servo period.
- Two peers exit on a timer. Each test first observes active shared motion. One also requires acknowledged Feed Hold before loss. Both reject Resume, reset and power transitions, retain Unavailable through join and receive no successful fence. The active case reproduced a stale active-motion flag after the final drain before the snapshot fix.

### Remaining Stage 6.8 boundaries

1. Add deterministic cross-process interruption points around Finish, the failure latch and fence forwarding. Exercise frontend disappearance during private upload, backend loss with blocked delivery and shutdown during active protection. Force independent return progress and both terminal observation orders under pressure. The manager's planning pause and timed peer exits do not control those transport interleavings.
2. Validate shared execution separately on a configured Linux RT host, including locked memory and deadline faults. The optional legacy `--realtime` run cannot establish shared acceptance. Keep physical selection disabled.

### Linux Release verification

Two consecutive final Clang/Ninja Release runs passed 18 of 21 permitted entries each. Run the following command twice with loopback access for the simulated UDP responder.

```bash
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure
```

| Test | First run | Second run |
| --- | ---: | ---: |
| `ngc_ipc_window_manager_tests` | 50.26 s | 50.27 s |
| `ngc_ipc_window_tests` | 9.66 s | 9.65 s |
| `ngc_ipc_tests` | 42.70 s | 42.70 s |
| Complete permitted suite | 110.36 s | 110.40 s |

All three IPC suites passed both times. The failures matched the Stage 6.8a assertions in `ngc_tests` (Simulation snapshot timing), `ngc_mesa_tests` (following-error fixture) and `ngc_physical_backend_tests` (Huanyang startup Stop response). Those executables still stop at their first failure. No new failures appeared. These runs used ordinary Linux scheduling. No configured RT run, physical Mesa execution, hardware operation or commissioning was performed.

## Stage 6.8c.1 ordered delivery under pressure

The first subdivision covers the part of [Stage 6.8](#remaining-stage-68-boundaries) that the frontend can control by choosing which channels to service. The [Linux tests](../src/IpcTests.cpp) drive a real ExternalExecutorRuntime, prepared driver and program controller against a separate [hardware-free Machine peer](../tools/ngc_ipc_test_peer.cpp). No production hook, ABI change or servo cooperation is required.

### Observation and interruption

For these tests only, the shared non-realtime peer writes its mapping name once to an inherited nonblocking pipe before the handshake. After startup the test opens the same mapping to inspect the connection identity, atomic ring indices and return generations. It never pops a record, acknowledges a return, changes a counter or consumes a mailbox through that view. The regular frontend retains all those responsibilities. Deadlines bound test failures. Observed state determines when to interrupt.

Each case uses a fresh connection and one terminal window with 1,100 source lines. After the first chunk enters, the frontend withholds ordered service through stationary motion. The test requires a full 64-entry route ring, a released but unacquired storage generation, a live logical ticket and an empty fence ring. At this point execution has reached the endpoint but the driver still lacks selected effects.

- Queue Stop through the controller while delivery remains blocked. Require the peer to forward a fence while the route ring is still full. On the first ordered service pass the proxy must acquire both the seal and the returned generation. The driver must still have an outstanding ticket and incomplete command accounting. It cannot yet observe the fence.
- In one run deliver the stationary Stop acknowledgement to the controller before resuming ordered service. In the other withhold execution snapshots until the driver has drained. Check that the operation remains active after either first observation. Both orders must end in StopComplete at the executed endpoint with a Stopped fence, all 1,100 commands accounted for, no live tickets and checked shutdown.
- In three separate runs terminate the live child before requesting Stop, after the fence reaches the wire but before the frontend reads it, or after proxy seal acquisition with dependencies outstanding. Wait for process loss before resuming driver service. Require BackendUnavailable, controller error, incomplete command progress, no driver fence, no successful drain and no verified shutdown.

These cases exercise the existing ownership and lifecycle rules. The application still defaults to legacy execution. Shared Machine tests use ABI 13 and ordinary Linux scheduling.

### Remaining Stage 6.8 boundaries

1. **Private upload and Finish.** Control publication before Finish and after peer submission with the reply pending. Exercise Stop, private cancellation and submitted disposition ownership. Run the frontend as a disposable process so its disappearance during partial upload exercises actual parent loss. Observe peer shutdown and private storage release from a surviving test supervisor.
2. **Protected failure and shutdown.** Control failure-latch acknowledgement independently of Finish and ordered delivery. Interrupt before and after acknowledgement, including shutdown with a protected route still active. Check Interrupted versus verified failed rest, return progress, failure dependencies and the resulting fence. The pressure cases above bracket wire forwarding and proxy acquisition. They do not pause the peer between core fence capture and forwarding.
3. **Configured RT host.** Verify shared execution separately with the required host policy, locked memory and deadline faults. The optional legacy realtime run cannot qualify shared execution. Keep physical selection disabled.

The first two boundaries need control over private peer or frontend lifetime and specific transaction stages. Keep those controls confined to hardware-free infrastructure. Do not suspend protective demand, lifecycle service or the servo while delaying an individual transaction.

### Linux Release verification

The focused `ngc_ipc_window_tests` run passed in 29.36 s. Two consecutive Clang/Ninja Release runs with simulated UDP loopback access each passed 18 of 21 permitted entries.

```bash
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure
```

| Test | First run | Second run |
| --- | ---: | ---: |
| `ngc_ipc_window_manager_tests` | 50.27 s | 50.26 s |
| `ngc_ipc_window_tests` | 29.38 s | 29.37 s |
| `ngc_ipc_tests` | 42.70 s | 42.70 s |
| Complete permitted suite | 130.13 s | 130.10 s |

Both logs matched the 6.8b baseline after removing elapsed times. The same first assertions failed in `ngc_tests` (Simulation snapshots), `ngc_mesa_tests` (following error) and `ngc_physical_backend_tests` (Huanyang startup Stop). Later cases in those executables remain unverified. No new regression appeared. No configured RT test, physical Mesa execution, hardware command or commissioning was performed.

## Stage 6.8c.2 private upload and Finish interruption

These cases share one publication sequence and need no further subdivision. The [Linux tests](../src/IpcTests.cpp) use the same prepared driver, program controller and ABI 13 connection as 6.8c.1. Each runs a fresh, explicitly shared, ordinary-scheduler [hardware-free Machine peer](../tools/ngc_ipc_test_peer.cpp). Legacy selection remains the default.

### Deterministic interruption points

The observer now also copies published records after acquiring the ring head. The frontend controls the next request and leaves the corresponding reply unread. No slot being inspected can be overwritten during inspection. The observer never advances a ring, acknowledges a return or reads a mailbox. Only the frontend pauses publication or ordered consumption. The peer continues to service protective demand, uploads, replies, returns and motion. Deadlines only bound failed waits.

- **Stop before Finish.** Send one packet of a multi-packet reservation and wait for the peer to consume it. Queue Stop and observe stationary acknowledgement at the origin before servicing cancellation. The live private writer still owns its generation. Check that cancellation names that handle and exactly one upload. The peer must release the generation independently while the successful cancellation reply remains unread. The frontend retains the ticket until acknowledgement. Require one cancellation, acquired storage, a Stopped fence and checked shutdown with no commit, disposition, route effect or command credit.
- **Stop with submitted Finish pending.** Stop ordered consumption immediately after posting Finish. The 1,100-command terminal window exceeds the eight-packet upload ring. Wait for successful submission, a full route ring, independent storage return and all three dispositions on the wire. The retirement depends on more than 64 effects. Request and acknowledge Stop with the Finish reply still unread and no frontend commit or command credit. The first ordered pass must acquire the return and seal and resolve Finish before admission. Require one admission, one activation, all selected commands through the executed endpoint, ticket retirement, the Stopped fence and checked shutdown. No private cancellation is permitted. This exercises pending delivery at terminal rest without relying on a race with a servo tick.
- **Frontend process loss.** A Linux child subreaper supervises a disposable frontend that starts its own peer. After the first packet is consumed the frontend reports the mapping name and waits. The supervisor opens the mapping, verifies the live identities and private reservation, then kills the frontend with SIGKILL. It reaps both processes and checks the peer's parent-loss exit, PeerLost, the exact released but unacquired generation and absence of route effects, dispositions, fences and a terminal stop report. For observed loss the test peer also requires the hardware-free I/O safe-output call to succeed after the servo joins. This local check grants no frontend acknowledgement.

### Orphaned mapping cleanup

The first parent-loss run returned storage and reaped the peer, but the supervisor could still open the POSIX shared-memory name. The killed creator could never run its unlink operation. The [peer](../src/IpcExecutorPeer.cpp) now remembers the validated parent and assumes [name cleanup on close](../src/IpcPlatform.cpp) when it detects reparenting. The ordinary shutdown sequence still closes the writer, disables and stops the runtime, then quiesces the pool. Existing mappings survive unlink until their owners close them. The supervisor requires a fresh open to fail with ENOENT while it still holds its observation mapping. A rejected handshake or a bridge failure alone leaves cleanup with the creator. This does not cover simultaneous loss of both processes or death before parent validation.

### Remaining Stage 6.8 boundaries

- **6.8c.3** covers interruptions on both sides of protected failure-latch acknowledgement and shutdown during active protection. Check Interrupted versus verified failed rest, independent returns, ordered dependencies and fencing. Pausing a peer between core fence capture and forwarding remains separate from withholding frontend reads.
- **Configured RT-host verification** remains a later stage. Ordinary Linux tests provide no evidence for locked memory, RT scheduling or deadline handling. Keep physical selection disabled.

### Linux Release verification

The focused `ngc_ipc_window_tests` run passed in 33.58 s. Two consecutive Clang/Ninja Release runs with simulated UDP loopback access each passed 18 of 21 permitted tests.

```bash
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure
```

| Test | First run | Second run |
| --- | ---: | ---: |
| `ngc_ipc_window_manager_tests` | 50.27 s | 50.26 s |
| `ngc_ipc_window_tests` | 33.59 s | 33.59 s |
| `ngc_ipc_tests` | 42.71 s | 42.71 s |
| Complete permitted suite | 134.48 s | 134.31 s |

After removing elapsed times, each complete log matched its corresponding 6.8c.1 log. The first failures remain Simulation snapshot timing in `ngc_tests`, the following-error fixture in `ngc_mesa_tests` and Huanyang startup Stop response validation in `ngc_physical_backend_tests`. Later cases in those executables remain unverified. No new regression appeared. No configured RT test, physical Mesa execution, hardware command or commissioning was performed.

## Stage 6.8c.3 protected failure interruption and shutdown

The five [Linux cases](../src/IpcTests.cpp) share one entry sequence and cover the remaining ordinary-scheduler interruption points together. Each starts a fresh ABI 13 connection to the explicitly shared [hardware-free Machine peer](../tools/ngc_ipc_test_peer.cpp). Legacy execution remains the default.

### Controlling the interruption

The prepared driver submits one terminal window with 1,100 commands. After observing chunk entry, the frontend withholds ordered reads until the route ring fills and uses Feed Hold to suspend the active cursor inside the route. A prepared stream failure now has a stable selected window, more than 64 earlier route effects and two earlier dispositions. The test checks that the latch identifies the same request, epoch, window and held position. The frontend can keep servicing snapshots and protective demand independently.

Only the test peer builds the [NRT bridge](../src/WindowPeerBridge.cpp) with capture notifications. Two optional delays require the non-realtime shared observer. After the mapping announcement, the inherited nonblocking pipe signals capture of the requested record. The bridge retains its existing pending copy and continues the rest of each service pass. No test control crosses the shared ABI or enters the servo. The observer reads stable published records and atomic counters through the second mapping. The runtime remains the only frontend consumer.

### Outcomes and dependencies

- **Stop before latch acknowledgement.** Hold the core's Latched reply in the peer before wire publication. Request Stop only after the capture signal and verify the reply ring is empty at that point. Capture of the Stopped fence releases the pending latch. Stationary Stop acknowledgement at the held position precedes ordered consumption.
- **Stop after latch acknowledgement.** Require the frontend to drain the earlier effects before reporting the cause. Resume and observe acknowledged forward motion, then request Stop. The executor abandons the remaining route and stops short of its endpoint.
- **Shutdown during protection.** After the same acknowledged Resume and moving observation, stop the external runtime directly. Require a checked, fault-free Disabled result at rest short of the endpoint and PeerStopped. The observation mapping retains the exact released, unacquired generation. The frontend still has an unresolved logical ticket and no verified failed position or epoch drain. Connection shutdown does not promise delivery of pending records.
- **Verified failed rest.** Resume through the selected endpoint with ordered reads suspended. Check the matching AtRest transaction, all 1,100 activations and completions, the failed position, original cause and PlanningFailed fence.
- **Loss between capture and forwarding.** Retain the captured PlanningFailed fence in the peer. Drain through verified failed rest, independent return acquisition and acknowledged handoff to legacy ownership. The controller still owns the operation. Kill the peer before it forwards the fence. Require BackendUnavailable, controller error, no delivered seal, no successful drain and no verified shutdown.

Both Stop cases require Latched followed by Interrupted, partial command progress and a Stopped fence without a failed-rest request. Interrupted depends on the latch and precedes retirement. At verified failed rest, retirement depends on the latch and AtRest depends on retirement. Both fences cover three dispositions and two failure replies. The tests check the exact storage generation independently before the frontend resumes service. The proxy acquires the return and seal while a logical ticket remains outstanding. Final release requires ordered delivery and the matching terminal observation.

### Remaining Stage 6.8 boundary

No further ordinary Linux subdivision is needed for these interruption points. The pre-acknowledgement delay occurs after core latch and before forwarding. The manually stepped portable tests continue to cover teardown before servo consumption. The validated-parent cleanup rule and the disposable frontend regression from 6.8c.2 remain unchanged. Configured RT-host acceptance of shared execution, locked memory, scheduling and deadline faults remains separate. Keep physical selection disabled.

### Linux Release verification

The focused `ngc_ipc_window_tests` run passed in 45.84 s. Two consecutive Clang/Ninja Release runs with simulated UDP loopback access each passed 18 of 21 permitted tests.

```bash
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure
```

| Test | First run | Second run |
| --- | ---: | ---: |
| `ngc_ipc_window_manager_tests` | 50.26 s | 50.28 s |
| `ngc_ipc_window_tests` | 45.85 s | 45.84 s |
| `ngc_ipc_tests` | 42.71 s | 42.70 s |
| Complete permitted suite | 146.60 s | 146.58 s |

After removing elapsed times, `/tmp/ngc68c3-release1.log` and `/tmp/ngc68c3-release2.log` each matched the corresponding 6.8c.2 log in full. The first failures remain Simulation snapshot timing in `ngc_tests`, the following-error fixture in `ngc_mesa_tests` and Huanyang startup Stop response validation in `ngc_physical_backend_tests`. Later cases in those executables remain unverified. No new regression appeared. No configured RT-host test, physical Mesa execution, hardware command or commissioning was performed.

## Stage 6.8d.1 configured shared RT execution

Stage 6.8d has two independent checks. The first requires uninterrupted timing evidence and fault-free hosted shutdown, including when the planner fails. The second must deliberately violate a deadline and observe the executor fault and immediate output response. A planning failure is a controlled route to verified rest. It cannot stand in for a servo deadline fault.

### Host and startup

Use the [Linux instructions](linux_build.md#shared-planning-windows-on-a-configured-rt-host) for the opt-in `--windows-realtime [host.toml]` command. The [IPC tests](../src/IpcTests.cpp) run against a separate hardware-free peer through ExternalExecutorRuntime with shared ABI 13. The handshake covers the generated Machine fixture, host file and Machine servo period. The test omits `--non-realtime` and uses neither the observer pipe nor capture delays. The legacy `--realtime` command, ordinary CTest and application defaults remain independent.

The test inspects the sole child of the launching thread through procfs and Linux scheduling queries after each power-on. It requires a locking policy, VmLck at least as large as the IPC region, exactly one FIFO servo pinned to the requested CPU at the configured priority and exclusion of that CPU from peer housekeeping. The host uses `mlockall(MCL_CURRENT | MCL_FUTURE)` before creating the thread. VmLck measures the locked total. It cannot establish which stack addresses the startup code touches.

Inspection of the original Clang Release peer found that the fixed-stride volatile writes in [RealtimeHost.cpp](../src/RealtimeHost.cpp) had become adjacent stack bytes. Startup now uses the runtime Linux page size and touches the last byte as well, covering an unaligned 128 KiB region. Check the optimized peer with the following command.

```bash
objdump -Cd build/ngc_ipc_test_peer.exe | grep -A70 '^0.*<ngc::configureCurrentRealtimeThread('
```

On this x86-64 build the function reserves 0x20088 bytes, calls getpagesize, stores at the indexed stack address up to the 0x20000 bound and writes the last byte at stack offset 0x2007f before pthread_setschedparam. Successful startup passes that code before the servo signals readiness. This is build-specific evidence. There is no added servo-cycle instrumentation.

### Shared execution and timing evidence

- Two power cycles each run Program, M0, Resume and MDI. M0 requires acknowledged legacy ownership. Both epochs require their own completed fence, drained delivery, terminal rest and programmed endpoint. Power-off removes the connection-specific endpoint.
- The pressure case withholds ordered reads after entry, then reconciles all 1,100 commands in one window. The recovery case withholds service through a supply rest and requires restart activation and all eight commands through X = 1.2.
- A prepared stream failure after entry requires one verified failed rest, the original cause, matching stationary position, partial command completion and PlanningFailed. A separate Stop follows observed forward motion and requires a partial stationary position and Stopped.
- The driver cases check active window ownership, epoch drain, zero live tickets and return to legacy ownership. Each connection closes through checked Disabled shutdown. The timing reader checks consecutive summaries from tick one and waits for a further publication after motion drains. Gaps, failed publications, I/O faults, negative slack, missed deadlines and skipped periods fail verification. Timing covers the reported intervals through motion, excluding any unreported shutdown remainder.

The test host ran `6.18.40-rt6-arch2-3-rt-lts` with PREEMPT_RT active, an RT priority limit of 98, unlimited memlock and no effective capabilities. CPUs 6, 7, 14 and 15 were isolated. The generated peer fixture names housekeeping CPU 3. A temporary copy selected isolated CPU 15 with sibling 7 also isolated, FIFO 98 and locking enabled. The Machine period was 1 ms. No persistent host settings changed.

```bash
./build/ngc_ipc_tests ./build/ngc_ipc_test_peer.exe --windows-realtime /tmp/ngc68d1-host.toml
```

All six connections passed. The peer locked 30,156–30,160 KiB. Across 9,800 reported ticks there were zero misses and zero skipped periods. The run log is `/tmp/ngc68d1-rt.log`.

| Connection | Ticks | Maximum wake lateness (ns) | Maximum execution (ns) | Minimum slack (ns) |
| --- | ---: | ---: | ---: | ---: |
| Program and MDI, first | 1,400 | 16,017 | 5,059 | 982,225 |
| Program and MDI, second | 1,400 | 12,536 | 4,409 | 983,147 |
| Ordered pressure | 4,200 | 16,277 | 4,398 | 982,210 |
| Supply recovery | 1,800 | 11,934 | 4,549 | 987,304 |
| Protected planning failure | 900 | 16,021 | 3,888 | 982,146 |
| Moving Stop | 100 | 12,666 | 6,772 | 982,795 |

The default invocation without a host argument also passed all six connections on CPU 3 at FIFO 98 with 30,156–30,160 KiB locked. Its 9,800 reported ticks had zero missed deadlines, zero skipped periods and a minimum slack of 754,981 ns. CPU 3 is in the housekeeping set. See `/tmp/ngc68d1-rt-default.log` for this separate run.

Two negative launches used process-local `prlimit --memlock=0:0` and `prlimit --rtprio=0:0` separately. Both returned exit 1 at the first power-on. The peer reported failure of memory locking and FIFO setup respectively. These observations qualify the exercised paths on this host only. They do not establish a worst-case execution bound.

### Deadline fault boundary after Stage 6.8d.1

Induce a missed deadline during confirmed shared motion using hardware-free test infrastructure only. Require negative timing slack and skipped-period evidence, the specific hosted deadline fault, immediate application of the safe output image before another ordinary tick, no catch-up motion or false successful epoch, and checked teardown with the appropriate fault disposition. Distinguish the immediate output observation from the later shutdown safe-output acknowledgement. Preserve the ordinary-only restriction on the 6.8c.3 capture delays. Full RT acceptance remains open. Physical selection stays disabled for shared windows.

### Ordinary Linux Release verification

Two consecutive Clang/Ninja Release runs with simulated UDP loopback access each passed 18 of 21 permitted tests.

```bash
ctest --test-dir build -E '^ngc_mesa_backend_configuration$' --output-on-failure
```

| Test | First run | Second run |
| --- | ---: | ---: |
| `ngc_ipc_window_manager_tests` | 50.26 s | 50.28 s |
| `ngc_ipc_window_tests` | 45.86 s | 45.85 s |
| `ngc_ipc_tests` | 42.71 s | 42.71 s |
| Complete permitted suite | 146.62 s | 146.58 s |

After removing elapsed times, `/tmp/ngc68d1-release1.log` and `/tmp/ngc68d1-release2.log` matched the corresponding 6.8c.3 logs in full. The first failures remain Simulation snapshot timing in `ngc_tests`, the following-error fixture in `ngc_mesa_tests` and Huanyang startup Stop response validation in `ngc_physical_backend_tests`. Later cases in those executables remain unverified. No new regression appeared. No physical Mesa execution, hardware command or commissioning was performed.

## Stage 6.8d.2 configured RT deadline fault

### Injection and observation

Run `--windows-deadline-fault [host.toml]` separately from `--windows-realtime` using the [Linux instructions](linux_build.md#shared-planning-windows-on-a-configured-rt-host). Both commands use the same Machine fixture, ABI 13 handshake and live checks of peer memory locking, FIFO scheduling and affinity.

The [driver test](../src/IpcTests.cpp) requires window ownership, an entered chunk and a Running snapshot with positive X velocity before X reaches 0.05. The [hardware-free peer](../tools/ngc_ipc_test_peer.cpp) delays the first enabled, moving X output at or beyond that position. It calls `clock_nanosleep` once for 3.5 ms inside `applyOutputs`. The delay is part of the measured tick. No thread waits for a frontend signal. The peer rejects this mode without locked shared RT hosting and a 1 ms period. It excludes simulated UDP and the ordinary-only observer and capture delays.

The [hosted loop](../src/HostedExecutorRuntime.cpp) samples inputs once per ordinary tick. The test I/O boundary counts those samples and records the delayed output and every later output in fixed storage. The first subsequent output must have the same sample number, disabled execution, required safe outputs, spindle off at zero speed and clear digital outputs. Every later output must remain safe at exactly the delayed X. The expected count is one immediate application plus one per later sample. A safe image first applied on the next tick fails this check.

After the servo joins, `establishSafeOutputs` supplies the separate shutdown acknowledgement. Only after peer service returns does the NRT test peer send the [observation record](../src/IpcDeadlineTest.h) over a private inherited pipe. Neither the shutdown callback nor the pipe can satisfy the same-tick check. Production code, scheduling, protective demand and IPC layout are unchanged.

### Fault and ownership

The frontend requires exactly one `BackendFault` carrying `PRODUCTION_EXECUTOR_DEADLINE_MISS_FAULT` (0x52540001). The first command activates and earns no completion. The driver drains a Faulted fence for epoch 1 with no live tickets, acquires all returns and completes the handoff to legacy ownership. Both driver and controller report error. There is no supply rest, terminal rest, protected failed rest or acknowledged Stop position.

A fresh post-drain snapshot and the checked `ExternalExecutorRuntime::stop()` result must retain the fault and the exact interrupted position. The peer verifies safe shutdown and the frontend drops its window endpoint. The test does not request fault reset. Faulted command data can retain the last moving derivatives. The unchanged position and disabled output image demonstrate no further commanded motion, without asserting physical rest or a fault-free Disabled outcome.

### Configured RT evidence

On the Stage 6.8d.1 PREEMPT_RT host, both the temporary CPU 15 policy and the generated CPU 3 policy ran at FIFO 98 with locking enabled. Each summary sequence started at tick one with no gaps, failed publications or I/O faults. For each deliberate overrun, the worst tick matched both the delayed and immediate safe output ticks. The skipped count matched one plus the whole periods in the magnitude of the negative slack.

| Deliberate fault | Locked KiB | Reported ticks | Delayed and safe tick | Max wake ns | Max execution ns | Min slack ns | Misses | Skipped |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| CPU 15 | 30,160 | 200 | 169 | 12,715 | 3,514,380 | -2,525,059 | 1 | 3 |
| CPU 3 | 30,164 | 200 | 170 | 11,638 | 3,503,108 | -2,505,141 | 1 | 3 |

Both peers held X = 0.050345245441623436 through 32 subsequent ticks and acknowledged safe shutdown. The I/O counts include the final partial reporting interval. See `/tmp/ngc68d2-fault.log` and `/tmp/ngc68d2-fault-default.log`.

The separate successful shared RT reruns each passed all six Stage 6.8d.1 connections with 30,160–30,164 KiB locked. See `/tmp/ngc68d2-rt.log` and `/tmp/ngc68d2-rt-default.log`.

| Uninterrupted hosting | Reported ticks | Max wake ns | Max execution ns | Min slack ns | Misses | Skipped |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| CPU 15 | 9,800 | 16,411 | 6,913 | 981,585 | 0 | 0 |
| CPU 3 | 9,800 | 155,851 | 7,855 | 843,358 | 0 | 0 |

With process-local `prlimit --memlock=0:0` or `prlimit --rtprio=0:0`, the deadline command exited 1 at startup on the corresponding policy failure. Direct peer argument checks rejected injection in legacy mode, under ordinary scheduling and with a latch delay. Both Stage 6.8c.3 observer delays were rejected under configured RT scheduling. No persistent host configuration changed.

### Ordinary Linux Release verification

Two consecutive Clang/Ninja Release runs with simulated UDP loopback passed 18 of 21 permitted tests each. Both excluded `ngc_mesa_backend_configuration`.

| Test | First run | Second run |
| --- | ---: | ---: |
| `ngc_ipc_window_manager_tests` | 50.25 s | 50.25 s |
| `ngc_ipc_window_tests` | 45.85 s | 45.84 s |
| `ngc_ipc_tests` | 42.71 s | 42.70 s |
| Complete permitted suite | 146.57 s | 146.57 s |

After removing elapsed times, `/tmp/ngc68d2-release1.log` and `/tmp/ngc68d2-release2.log` matched their respective Stage 6.8d.1 logs in full. No new regression appeared. The [three known failures](#linux-release-results) remain open in `ngc_tests` (Simulation snapshot timing), `ngc_mesa_tests` (following-error fixture) and `ngc_physical_backend_tests` (Huanyang startup Stop response validation). Later cases in those executables remain unverified.

### Phase 6 disposition

**Phase 6 is complete for the opt-in hardware-free Machine IPC scope.** The Linux cross-process tests cover the remaining configured RT execution and deadline-fault checks alongside the earlier transport, ownership, interruption and lifecycle results. ABI 13 and legacy defaults remain unchanged. Only the hardware-free test peer accepts shared windows.

The deadline case exercises a moving output overrun on this host. It does not establish a worst-case scheduling bound, test every cause of lateness or qualify physical output behavior. The [resource, control-latency and enablement checks](atomic_planning_windows.md#evidence-required-before-fixing-capacities-and-enabling-execution) remain separate. Phase 7 has not begun. No physical Mesa process, hardware operation or commissioning was involved.
