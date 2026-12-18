# Phase 1 protocol specification for review

This companion to the [accepted architecture](atomic_planning_windows.md) specifies test oracles and deliberately provisional budgets. Nothing here changes an ABI, runtime or production limit. See the [baseline](atomic_planning_phase1.md) for the measurements and counterexamples. [Phase 2](atomic_planning_phase2.md) implements planner-side ownership and route verification. [Phase 3](atomic_planning_phase3.md) implements isolated slot admission and retirement. [Phase 4](atomic_planning_phase4.md) implements core execution through terminal or supply rest. [Phase 5](atomic_planning_phase5.md) implements opt-in shared Simulation session integration.

## Storage ownership

~~~text
                 reserve        commit        admit         activate
Free(g) --------> Writing(g+1) -> Submitted -> Ready -------> Active
  ^                  |               |           |              |
  |           cancel + quiesce     reject     revoke       last read
  |                  |               |           |              |
  +---- acquire -----+---------------+-----------+--------------+
         returned generation         (release by final owner)
~~~

- Use two backend slots in addition to legacy storage. One NRT publisher, one upload, at most one speculative successor including a solve in progress. Only activation permits planning the next descendant. Do not recycle a cancelled writer's slot until its last access finishes.
- Reserve by slot index and fresh generation. Validate handle before payload access. Transfers carry session identity, epoch, monotonic window ID, entry kind and predecessor, plus acknowledged Run generation for a restart. Reject exhaustion before wrap. Demand, slot and submission generations are independent.
- The writer validates both complete contiguous ranges, proofs, motion and event bounds, and stages immutable physical-to-logical associations before release. Submitted means no further writer access. The core acquires and validates the current transition and seam. Only Ready is eligible. Reject a stale arrival observably, fault an invalid current predecessor or discontinuous seam. An incomplete upload has no motion authority.
- Each slot has a dedicated monotonic returned-generation cell. The final reader release-stores the exact generation once. The single allocator must acquire the matching return before reissuing the slot. No second return can overwrite an unobserved one. Hand back cancelled private writes locally after quiescence. Reject duplicate and older returns. Across IPC mirror each return independently of ordered event traffic. A full event ring cannot delay storage return. A return gives no logical completion credit.
- Keep the ordered execution identity and cursor in the disposition, never a pointer into released storage. Cancellation costs at most one compact disposition per owned slot and no walk over its payload. Seal and drain live epochs before normal teardown. On peer loss invalidate the whole session identity, mark unresolved effects incomplete and enter Unavailable.

## Execution and lifecycle

~~~text
authorized rest + Run -> Normal A
                           |-- B, ready N ------> Normal N (repeat)
                           |-- B, late or failed -> Alternative A -> S
                           |                                        |
                           |               failed at rest <---------+
                           |               Supply held <------------+
                           |                    |-- restart once -> Normal
                           |                    |-- end confirmed and empty
                           |                                        |
                           +-- terminal rest -----------------------+
                                                                    v
                                                     effects -> Idle requested
                                                                    |
Stop -> controlled stationary acknowledgement ------------------> seal
current failure -> trusted route to rest -> acknowledgement ------> seal
                                                                    |
                                   ordered fence AND terminal observation
                                                                    v
                                                          session cleanup
~~~

For N the alternative is N's own, never A's. A current planning failure latches independently of demand and suppresses successor entry and recovery. If stationary, fail there. Once B has been crossed, preserve the selected route. An obsolete moving solve's success or candidate-specific failure is stale after Alternative selection. Epoch-wide stream failures remain current. Loss of trajectory trust or a hardware fault overrides ordinary protected completion.

1. Sample demand, converge, process the bounded eligible ingress batch, converge again, then advance. A commit consumed in that batch is on time. An upload, frontend enqueue or unconsumed commit is late. At each seam finish the incoming polynomial at one, emit endpoint markers, publish the irreversible branch choice, then activate the outgoing chunk, apply scheduled outputs and emit zero markers even at zero residual time. Retain remaining tick time through moving seams only.
2. Verify emitted PVA by vector length at moving seams, position within 1e-8 and velocity and acceleration within 1e-7. Preserve the rate and derivatives through retiming and check commanded PVA separately. At S or terminal completion check finite endpoint and velocity and acceleration each within 1e-10 before zeroing. A 1e-8 velocity residual fails. Report the same stationary state in the event and snapshot. Preserve RT axis and projected joint checks.
3. Feed Hold and Resume are an overlay on either route. A hold before S suspends the selected cursor until explicit Resume. Completing at S during retiming preserves the hold. If trajectory integrity fails, [brake from the retimed command and latch the fault](atomic_planning_windows.md#loss-of-trajectory-integrity). Supply hold retains spindle command and session ownership. Surface the possibility of automatic restart, including an indefinitely rotating stationary tool. Stop remains available. No automatic spindle timeout.
4. Compile from predicted S only after Alternative selection. Service pending commands again after the solve. To submit require matched rest event and stationary PVA, valid authority, exact prepared cursor, no pause or failure and acknowledged Run. Check epoch, predecessor, fresh submission, unconsumed rest and exact Run generation at admission and activation. A coalesced Hold/Run invalidates the old generation. Rejection or revocation before activation leaves S available to a fresh request. Only activation consumes S. Report it separately. Never infer permission from Held or synthesize Resume.
5. Stop consumed before activation closes restart. After activation it brakes the active motion. Disable, reset, emergency stop, fault and authority loss prevent restart. Continue servicing lifecycle and events while waiting for storage or supply. Accelerated Simulation may wait for refill only if NRT can progress without another tick. Recheck at batch start and mid-batch. Physical scheduling never waits.
6. Keep one outstanding logical obligation through rest and recovery. M0, probes, synchronization, tool changes and program end wait for selected effects and stationary acknowledgement. M0 becomes resumable only after it is visible. A Resume may clear an already established Hold and M0 together. Normal completion requests Idle before waiting for the fence. After sealing, reject further epoch work, keep draining and join matching outcome and fence in either order. A supply rest never seals the epoch.

## Proposed resource tests

Use these as **test inputs only**. A test over a limit must have an explicit outcome. No claim that these limits are sufficient for production follows from the samples.

| Resource | Provisional fixture | Boundary to exercise |
| --- | --- | --- |
| Slots | 2, 40 chunks total per slot across both ranges | 33-chunk terminal fits, 41 fails, one unfinished upload prevents a second |
| Markers | 4,096 combined per slot, still 256 per chunk | 4,097 fails even with spare chunks |
| Pinned input | 16,384 timing pieces and 16,384 commands, 64 MiB deep retained budget, 64 pending messages plus one inspection slot | Count shared curves once, include both cursors and later slices. Force exhaustion before end |
| Publication attempts | 64 distinct cut/speed pairs per search, up to two suffix probes per pair | Report search exhaustion distinctly. Revisit on the gentle curve before choosing policy |
| Core events | 8,192 usable including 64 protected entries | Block bridge and consumer, deny progress-dependent admissions |
| Ingress | capture at most 24 entries at tick start, at most 16 ordinary control tickets | Concurrent refill cannot extend a tick |
| Tick traversal | 64 execution spans touched across the selected route, 8 chunk transitions, 256 markers, 32 scheduled outputs | Include zero-time effects, both decisions and returns. Test one over each limit |

Count every interval intersecting a closed reference-time interval of one servo period times maximum allowed rate, rounded outward for timing error. Include incident endpoints, coincident effects and the already-active interval. Maximize over every start, the two paths at B, and the concatenation of remaining A, N and N's alternative. Include the protected route to rest. Fault handling can require one fixed-size brake calculation and sample in the same tick. Precompute conservative summaries on NRT and recheck combined seams before accepting N. Include a fixed allowance for two decisions, two releases, demand processing, bounded ingress and cancellations, one snapshot and fault handling. No third descriptor can activate in the same tick. This is a work count, not a time proof. If any budget fails, reject before activation. Never truncate a tick. Measured completions per tick understate intervals touched.

On intrinsic excess try a legal earlier cut, reduced boundary speed or another proved partition within budget. Preserve minimum progress and the complete on-path stop proof. For an ended chain allow an earlier moving cut even below the normal two-target threshold. A failed solve, no legal cut within search bounds and a demonstrated count violation are distinct outcomes. Report required and allowed counts. Whole-chain diagnostic mode rejects excess without rolling. Never introduce a stop solely to fit capacity.

### Local event ledger

For this test model charge each chunk one acceptance, one branch or completion decision and one retirement, plus each marker. The last branch record includes the window choice. Allow one extra stationary notification at the end. Scheduled outputs do not currently generate execution events. If separate notifications are introduced charge them before admission. Count outstanding emitted events exactly once.

~~~text
C(range) = markers + 3 * chunks
R(A) = C(A remaining normal) + C(A alternative) + 1
R(A,N) = C(A remaining normal) + max(C(A alternative) + 1,
                                     C(N normal) + C(N alternative) + 1)
occupied + reserved route + outstanding nonroute reservations <= 8192
~~~

For a terminal range omit its alternative. For an already active range subtract effects already emitted, including acceptance. During Alternative reserve only its remaining events through S. The CSV adjacent column conservatively charges all of A normal plus all of N through rest. Take the maximum of that column and the single route column to cover both futures. With the six-chunk extended Pockets pair, 473 + 18 + 1 = 492. For the gentle curve, 2,100 + 99 + 1 = 2,200. With 5,928 occupied, 64 reserved for nonroute traffic and this terminal plan, admission fits exactly. At 5,929 defer. The observed 5,214-event adjacent maximum leaves 2,914 usable entries after the 64-entry reserve. Two individually legal marker-rich slots may still fail joint admission. A clean ring cannot fit more than 8,128 route events under this partition.

Partition the 64 nonroute entries as 32 for 16 ordinary requests with at most two replies each, eight for two window transactions with up to four events each (admit or reject, activate, cancel disposition, failure disposition), eight for a latched fault, terminal outcome, fence and protective dispositions, and 16 held unused. Dequeue replenishes the corresponding class. Reserve before accepting a request, including stale retries. Never reuse a ticket simply because a reply was emitted. A response requiring more entries must obtain them first. Backpressure new ordinary Hold/Resume cycles when their reply credits are gone. Stop, disable and emergency stop use the independent protective path, coalescing duplicate intents into the same latched outcome. No ordinary request can spend that reserve. Distinguish authoritative latest-demand snapshot acknowledgements from ordered events.

Emission converts reserved to occupied. Release unused route credits only at irreversible selection or ordered abandonment. With a full 64-entry IPC ring and one pending bridge event, assume zero further core dequeue. Each already authorized effect can still convert one reservation through rest. Both slot returns use independent cells. NRT can observe rest via snapshot but must wait for ordered evidence to restart or complete. This is a progress argument for the specification. The legacy blocked-drain regression demonstrates why it needs a future executable IPC test.

## Presentation and open-chain example

Consider outer block O calling inner block I. I owns command X whose activation precedes B and whose geometry extends beyond S. A separate presentation effect Y activates exactly at an interior S. Interpreter closure records arrive I then O while A is executing.

| Observation | Continue to N | Select Alternative |
| --- | --- | --- |
| Before B | Activate X once. Keep I and O pending | Same |
| At B | Promote N, discard the unused alternative associations | Close the moving entry. Discard N after its disposition |
| After B | Activate Y at its station and finish X at its selected boundary | At S retain X and both pending closures. Interior Y still belongs to the outgoing remainder |
| Completion | Close I then O only after their last selected effects | On restart activate Y once at departure, finish X without reactivation and close eligible blocks in nesting order |

At an interior split, equality belongs to the suffix. Preserve an endpoint station already owned by a whole incoming piece. If S exhausts available geometry on an open chain, keep chain ID and pending closures, inspect the next ordered message and wait for a slice or explicit end. No empty restart. If end confirms completion, resolve final endpoint ownership and release eligible barriers. Do not bypass a slice to find an end. Account for producer backpressure without starving cancellation or feedback.

Keep each physical association until all earlier dependent events are drained and a selected completion or explicit abandonment settles it. Keep logical metadata until all cursor and block dependencies release it. Neither retirement of unentered work nor slot reuse closes a block. Evict bounded diagnostic history separately. A Stop disposition distinguishes executed prefix, partial command and never-entered work. The fence closes remaining obligations without manufacturing completions.
