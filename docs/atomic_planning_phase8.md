# Phase 8 — One ordinary execution path

## Scope and review baseline

The Linux Release build includes the configured physical Machine executable.
Machine remains available through the existing configuration. Only Simulation
and hardware-free tests, including the ordinary Linux IPC test peer, ran.
There was no physical launch, commissioning, configured RT run, deliberate
deadline experiment or host change. Rebuild both IPC endpoints together.
Physical validation remains outstanding.

The review base is NGC `5b909926298105a9a770aa6a776924cf1ec2a404`.
PathTempo stayed at `4bc4b5547e739d1179bc384a86f1f16d60ad0b10`.
The [7.9 results](atomic_planning_79_coverage.csv) remain frozen. Historical
mode names in that file and archived experiments identify the old runs.
There is no product mode switch or executable reference planner.

| Change from the review base | Added lines | Removed lines | Net |
| --- | ---: | ---: | ---: |
| Production source, including the application and Mesa executable | 600 | 805 | -205 |
| Tests, two new test headers and IPC test peer | 1,056 | 2,172 | -1,116 |
| Diagnostic and analysis tools including the new comparator | 281 | 184 | +97 |

Counts use Git line counts under src plus tools/ngc_mesa_backend.cpp for
production, separating *Tests.cpp, test.cpp and the test helpers. The tools
row excludes both peers. The guide, this report, CSV data, local operator files
and private trees are outside these counts. Most of the deleted test code
constructed raw ingress sequences. The production reduction is smaller because
verification, handoff, selected-effect accounting and transport still need to
cover both exact and continuous motion.

## Publication and retirement

1. GeometryStreamProducer still supplies the same prepared geometry for
   Preview and timing. PreparedTrajectoryExecutionDriver retains bounded
   pumping, command checks and a pending probe. It no longer maintains a
   second ordinary publication queue. Program and MDI register an epoch,
   acquire the connection's window endpoint and await registration before Run.
   There is no separate rolling refill wait. Simulation retains accelerated
   batch pacing, refill opportunities and service when another tick is needed.
2. WindowPlanningCoordinator handles successive exact commands in a slice
   individually. Each initial terminal window carries one rapid, line, arc
   or ordered spindle command. A trial spends physical IDs and restores the
   retained compiler boundary. The input stays at the front until activation.
   Promotion also gates diagnostic callbacks. A revoked or obsolete candidate
   cannot consume input or report selected motion. Direct planning APIs remain
   for compiler clients, tests and probe preparation.
3. Continuous chains still use the prepared-window solver with independently
   proved moving exits, stop routes and exact remainders. Optional worker
   scheduling applies to continuous solves. The session owns all publication
   and collects one private job at a time after ordered observations, retaining
   inputs through quiescence. Physical allocation advances even on obsolete
   results. Exact commands run synchronously under both schedules.
4. The local and peer writers check the resident payload before publication.
   Only an initial, single-packet terminal route can use padded cubics.
   It requires a single entry marker at parameter zero and a constant
   single execution span for the stop tail. An optional spindle command
   requires one constant normal execution span, ordinal zero and valid spindle
   data. Continuous normal routes still require quintics without events.
   Bounds checks precede indexing. Traversal charges scheduled outputs along
   with markers, transitions and execution intervals. Finish counts, capacity,
   outward rounding, seam checks, independent tails and axis limits still apply.
   NRT computes remaining duration separately for each route so the servo can
   report it with a fixed lookup.
5. The same executor cursor advances all ordinary motion. Selection, entry,
   marker and completion records drive WindowExecutionAccounting and
   PresentationTracker. Spindle presentation follows entry. Hold cannot
   replay an output and cancellation cannot activate an unentered packet.
   Logical completion retains separate alternative coverage, zero-coverage
   records, nested returns and modal-only blocks. A returned ticket releases
   storage only. Completion waits for ordered effects, terminal acknowledgement,
   the epoch fence and transport drain.
6. A supply stop keeps ownership. Restart requires the ordered rest, matching
   cursor and stationary position, velocity and acceleration, acknowledged
   current Run and explicit Resume following Hold. Activation consumes that
   permission once. A matching exhausted chain can close without a restart.
   Terminal packets may finish at rest. Incomplete mandatory continuations
   cannot be published as terminal work. The executor retains protective
   faults for broken continuations.

### Service and IPC boundaries

The separate ingress carries only axis and joint triggered moves. Raw
PlanChunk submission is rejected. Probes still sample inputs and reconcile
the stopped position. Homing and executor-owned jogging use their service
controls outside active epochs. Stationary handoff and drain prevent them
from acquiring a supply-held program. Demand and E-stop remain independent.
The resident test adapter exposes the same pool for deterministic tests.

ABI 14 removes the old ordinary item transport and mode selection. The
frontend and peer agree on connection identity, configuration fingerprints
and period, and the peer verifies uploads with its own resolved limits.
The Mesa bootstrap supplies the connection session to HostedExecutorRuntime
and the trajectory configuration to the bridge, as does the hardware-free
peer. Startup rejection, peer loss, disabled shutdown checks and terminal
Unavailable retain their separate lifecycle consequences. There is no
Simulation fallback for Machine.

## Regression assessment

The [executor tests](../src/ProductionExecutorCoreTests.cpp) and
[pool tests](../src/PlanningWindowPoolTests.cpp) exercise different
boundaries. The former raw-queue tests cannot inject a ninth packet after
a moving horizon has started. The replacement admits nine resident packets,
withholds NRT service through completion and checks every rounded endpoint
marker, decision, retirement and rest in order. A direct raw submission must
fail. Bad predecessor, position, velocity, acceleration, missing required
continuation and illegal scheduled output cases fail atomic validation before
entry. A mismatched initial pose still faults at the executor. The independent
moving-seam fault test checks the protective stop and discontinuity fault.
The internal underrun guard and retiming-at-missing-tail fault are defensive
paths. There is no production API for making an admitted resident packet
disappear to force either fault.

Further checks include the following.

- Local and transferred exact packets cover malformed markers, output
  placement and payload, degree, stationary tails and limits. A real
  start-spindle, line, stop-spindle sequence checks held entry, Resume,
  actual output against presentation and diagnostic counts, Stop and Disable.
- The five-line modal reduction runs as a program and again as preserved-state
  MDI on both schedules. The test checks ordered block IDs and lines in both
  histories. Forced 1002_3d recovery holds N84270 active and incomplete at
  rest, then requires its retained completion. The independent station check
  works from the original unsplit geometry. Mixed exact and continuous
  recovery, nested closures, marker pressure, abandoned suffixes, failed
  restarts and exhausted-chain closure remain covered.
- Service tests retain triggered sampling, braking, stopped probe position,
  homing and token-matched jog updates and cancellation. The ordinary IPC
  peer exercises home, jog, renew, stop and G64 in one session. Transport
  tests exercise stale identities, startup mismatch, blocked replies,
  interrupted uploads, peer loss and fences.

### Problems found during migration

- A nonlinear Resume case exceeded the acceleration bound at the end of a
  tick even though the start-of-tick interval allowed the step. The retimer
  now checks the advanced reference state too, clamps within that interval
  and updates scalar jerk. The original test tolerance remains. This adds a
  bounded calculation and gives no new coupled jerk guarantee.
- Both early full runs in build/release8-NoJtbh passed 18/21. The additional
  failure was ngc_emergency_stop_tests. A private diagnostic identified a
  residual endpoint acceleration of about -1.66e-10 on a slow Z line.
  Subtracting nearby absolute positions magnified roundoff. The first and last
  constant-jerk line phases now use the solved velocity directly for the
  endpoint cubic. The timing law, curved construction and 1e-10 rest check
  remain in place.
- Recovery also exposed an intermittent early exit when the GUI published
  Error immediately on E-stop. The host continues servicing the epoch through
  the terminal fence and ownership release while preserving the visible error.
  Five consecutive standalone emergency-stop runs passed in the final Release
  build before the suites.

## Validation evidence

The [32 positive trials](atomic_planning_8_coverage.csv) cover both schedules
at 50x on 1001, section, 1002_3d, adaptive, adaptive_pockets, linear, gentle,
3600, 100k and full. Section, linear and gentle also ran at 3x and 1x. The
[fixture manifest](atomic_planning_validation.sha256) matched byte for byte.
No separate 1001_3d file was available. Private transformations retain the
7.9 offsets and tool-length cancellation, section extraction, synthetic lines
and translated Rosette coordinates. Full uses the entire 1.2M input.

The [private oracle](../tools/atomic_planning_oracle.py) observes command
ownership and nested source returns independently of selected presentation.
[ValidationProbe](../tools/ValidationProbe.h) fails on overflow of its
1,500,000-record buffers, wrong activation ID or owner, invalid completion
progress, missing closure, early closure or wrong return order. The runner
resumes only after a visible program pause and stops and joins on timeout.
The [comparator](../tools/atomic_planning_compare8.py) checks each row
against both its corresponding 7.9 schedule and the frozen Legacy logical
outcome. It compares all six final coordinates within 1e-8 and checks the
order hash, counts, status and rest. Physical IDs, route choices and timing
can vary. Focused tests cover individual barriers and output effects that the
aggregate CSV cannot prove.

All 32 matched, with 2,748,112 activations of logical commands, 2,748,404
block closures and 14 M0 resumes. All finished stationary with zero queued
motion, no live tickets, equal entered and completed counts and a Completed
fence. There were 1,130 supply rests, 1,128 restarts and 87 obsolete
candidates. Neither schedule needed a revocation in these trials. Separate
tests force cancellation.

| Schedule | Sum of trial wall seconds | Sum of simulated seconds | Full Rosette wall seconds | Full Rosette simulated seconds | Supply rests | Restarts |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Synchronous | 288.508 | 7,104.660 | 131.198 | 4,799.550 | 541 | 540 |
| Worker | 288.981 | 7,111.538 | 131.533 | 4,805.514 | 589 | 588 |

Trial groups overlapped on the same host. The wall column sums process
observations through visible completion, including polling but excluding join. These are correctness runs
without timing thresholds. Both full trials checked 1,200,004 activations.

The [separate negative controls](atomic_planning_8_controls.csv) used
the offset-only and original 1001 inputs at 50x, with the frozen reduction
hashes. Both exited 1 with a Z range above 0.001, a PlanningFailed fence,
zero velocity and acceleration, zero queued work and zero tickets. Their
incomplete coverage is intentional. Neither counts as a successful program.

### Release suites and remaining limits

The final Release tree is build/release8-csQIIZ. The focused suite passed
7/7. A duplicate invocation was interrupted during the focused run. Only the
completed CTest log was compared. The full suites ran consecutively with
benchmarks idle and each passed 19/21. All three logs matched their respective
7.9 references after normalizing only the private project path and elapsed
seconds. The physical configuration launch was excluded throughout.

Two hardware-free suites fail at the same first assertions as 7.9.

- ngc_mesa_tests expects an immediate following-error fault after a stationary
  coordinate rebase and a new position command. MesaProductionExecutorIo
  compares the sampled accumulator to the sampled feedback target at the latch
  offset. The fixture changes the output and calls applyOutputs without a new
  sample for that command. This does not establish that later sampled motion
  would be protected correctly.
- ngc_physical_backend_tests supplies status 1 for the startup Stop.
  HuanyangSpindleHardware::writeControl checks the transaction and one-byte
  payload length but does not test the returned status byte. The rejected
  startup Stop is accepted in the fake transport test. This is an unresolved
  physical-backend concern.

Neither assertion nor hardware implementation was changed. Later assertions
in suites that stop on failure are unverified. No physical readiness or RT
deadline conclusion follows from this work. Windows was not exercised.
Historical replay scripts pinned to older commits and instrumentation belong
with those source revisions. The Phase 8 comparison uses the frozen CSV
directly and needs no historical executable.

## Reproduction

From the NGC root with the original inputs present, use fresh private paths.
The validation build instruments NRT code in a copy. The Release build below
uses the working tree directly. Do not run the physical executable.

```bash
set -e
d=$(mktemp -d build/validation8-XXXXXX)
python3 tools/atomic_planning_oracle.py --root "$d"
cmake -S "$d/source" -B "$d/bin" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
python3 tools/atomic_planning_validation.py --root "$d" prepare >"$d/hashes"
diff docs/atomic_planning_validation.sha256 "$d/hashes"
cmake --build "$d/bin" -j2 --target ngc_simulation_diagnostic
cp "$d/bin/ngc_simulation_diagnostic" "$d/probe"

for mode in sync worker; do
    python3 tools/atomic_planning_validation.py --root "$d" run --modes "$mode" --fixtures full >"$d/$mode.full" 2>&1 &
    python3 tools/atomic_planning_validation.py --root "$d" run --modes "$mode" >"$d/$mode.fast" 2>&1 &
    for fixture in section gentle linear; do
        python3 tools/atomic_planning_validation.py --root "$d" run --modes "$mode" --fixtures "$fixture" --rates 3 1 >"$d/$mode.$fixture" 2>&1 &
    done
done
python3 tools/atomic_planning_validation.py --root "$d" controls >"$d/negative.log" &
wait
python3 tools/atomic_planning_validation.py --root "$d" collect >"$d/results.csv"
python3 tools/atomic_planning_compare8.py "$d/results.csv" --controls "$d/negative.log" >"$d/controls.csv"
```

The retained private run is build/validation8-hUCGs2. Its probe was rebuilt
after refreshing the two uninstrumented compiler and manager files for the
recovery fixes. The separate control runner is included as the controls action
above. Collection checks individual trials and comparison requires the complete
set of keys. Compare the private logs on the host retaining the reference logs.

```bash
b=$(mktemp -d build/release8-XXXXXX)
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$b" -j8
set +e
ctest --test-dir "$b" -R '^ngc_(tests|window_pool_tests|window_transport_tests|production_executor_tests|ipc_window_tests|ipc_window_manager_tests|ipc_tests)$' --output-on-failure --output-log "$b/focus.log"
for i in 1 2; do
    ctest --test-dir "$b" -E '^ngc_mesa_backend_configuration$' --output-on-failure --output-log "$b/release$i.log"
done
set -e
python3 tools/atomic_planning_compare8.py "$d/results.csv" --release "$b"
```

The comparator normalizes only CTest elapsed seconds and the private test
project directory in /tmp/ngc79-{focus,release1,release2}.log and the new logs.
