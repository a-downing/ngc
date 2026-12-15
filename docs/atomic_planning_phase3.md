# Phase 3 pool admission and retirement

[Architecture](atomic_planning_windows.md) / [Protocol](atomic_planning_protocol.md) / [Implementation](../src/PlanningWindowPool.cpp) / [Tests](../src/PlanningWindowPoolTests.cpp)

## Ownership

`PlanningWindowPool` is a standalone backend component. Construct it with a fresh nonzero session identity and an upper bound on reference seconds advanced per tick. One NRT publisher and one consumer own opposite ends. The production core, driver, both runtimes and IPC still use the existing individual items and ordered barriers. No production session allocates the pool.

1. Reserve an immutable Phase 2 result and its submission identity. Keep the source immutable through disposition. One writer stages indexed chunks in any order, normal first in storage. Only that writer may cancel, after any stage call has finished. No writable slot address escapes.
2. Commit checks completeness, packet validity, both routes, independent tails, position limits, activation references, physical IDs and resource bounds. Use the originating planner and its unchanged verification settings. The Phase 2 result supplies the geometry proof. The pool does not solve or reconstruct geometry. A failed commit retains private ownership for correction of missing indices or cancellation.
3. Successful commit publishes one handle through SPSC ingress. The consumer supplies the current authorized boundary at admission and again when taking read ownership. A closed transition is stale. Protocol and discontinuity results are distinct so a future host can apply its fault policy. Only the active reader may borrow immutable chunk addresses, ending before retirement. Activation grants read access without advancing a trajectory.
4. A final disposition carries identity and a value cursor. The consumer release-stores the exact generation to the slot's return cell after its final access. The publisher acquires it before reuse. A returned slot can be reused while its earlier disposition is pending. Two bounded tickets keep the owning plans and their associations alive until the writer polls their final dispositions. Neither return nor retirement completes a command.
5. For shutdown, finish the writer's last call, close the writer, drain the consumer after its last read, then poll remaining dispositions before destroying the pool. Closing cancels a private upload. Draining handles submitted, deferred, ready and active ownership in constant work.

## Provisional limits

The two slots each hold 40 chunks and at most 4,096 markers combined across the two ranges. A size failure reports required and allowed counts. The caller retains the original plan. This isolated API does not change planner cut selection or introduce a stationary cut.

Admission uses the protocol's 8,128 route credits. The consumer supplies occupied entries and already emitted active normal events. Temporary shortage retains the submission for revalidation on the next admission call. The isolated reply ring has eight usable entries. Each of two tickets can produce at most three records before polling its final disposition releases the ticket. Blocked polling therefore stops new transactions without blocking either return.

The writer counts every touched execution span and charges all its markers and ending chunk transitions. Rounded-down elapsed times include incident endpoints. Independent tails are checked at each fork. Adding a full tick on either side of a moving seam conservatively bounds combined work and can reject a tighter fit. Continuous packets still exclude scheduled outputs. These counts do not establish a host deadline. Live route event emission and control reservations belong to executor integration.

On Windows x64 Release, a chunk measured 98,408 bytes, a descriptor 576, one complete slot 3,936,912, an ingress handle 24 and a disposition 96. The two slots total 7,873,824 bytes excluding queues and NRT plans.

## Verification

Run `cmake --build build` and `ctest --test-dir build --output-on-failure`. The focused target is `ngc_window_pool_tests`. It uses real rolling plans and synthetic resource fixtures. The 33-chunk, 2,100-marker terminal case fits with 5,928 occupied entries and defers at 5,929. Separate cases cover partial and duplicate uploads, malformed packets, stale transitions, changed Run generation, simultaneous slot ownership, blocked replies, teardown and 2,000 two-thread reuse cycles.

This phase does not execute windows, select a route, authorize automatic restart, change session accounting or bridge the pool over IPC. Linux and physical hardware are outside this Windows verification.
