# Phase 6 Machine IPC integration

[Architecture](atomic_planning_windows.md) / [Protocol](atomic_planning_protocol.md) / [Phase 5](atomic_planning_phase5.md)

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
