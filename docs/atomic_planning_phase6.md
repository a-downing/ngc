# Phase 6 Machine IPC integration

[Architecture](atomic_planning_windows.md) / [Protocol](atomic_planning_protocol.md) / [Phase 5](atomic_planning_phase5.md)

## Stage 6.1 portable transport contract

[WindowTransport.h](../src/include/machine/WindowTransport.h) defines a proposed ABI 13 extension. Only the [portable tests](../src/WindowTransportTests.cpp) use it. The running Linux region remains ABI 12. Adopt the new layout together on both ends when the proxy and peer implement it. Keep legacy execution the default. Shared Simulation has its own selection.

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

Run `cmake --build build` and `ctest --test-dir build --output-on-failure`. The portable target `ngc_window_transport_tests` checks negotiation, transfer bookkeeping, bounded rings, independent returns and delivery comparisons with manually supplied counts. It does not execute a window or demonstrate cross-process ordering. Peer-side executable verification, actual boundary capture, the hosted core, process failure and end-to-end Machine execution remain outstanding. Linux Machine acceptance requires the hardware-free production IPC test peer.
