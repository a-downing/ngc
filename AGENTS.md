# NGC Repository Guide

## Communication and document scope

Never use LaTeX in responses for this repository because the Codex UI does not render it. Write equations and mathematical notation as plain text or in plain-text code blocks.

Keep this file focused on durable repository-wide constraints. Do not turn it into a changelog, benchmark notebook, dated checkpoint, or task backlog. Verify implementation claims against current code and tests, and update this guide when an architectural invariant changes.

For general exploratory bug hunts, do not select the absence of a frontend
heartbeat or liveness lease for the external Machine executor as a finding.
Live-but-unresponsive frontend supervision is explicitly deferred and is not a
current project concern. Investigate it only when the task specifically asks
about IPC liveness, frontend hangs, or communication-timeout behavior. Continue
to treat actual frontend process loss, backend-process loss, hardware transport
failure, and the existing external-enable/E-stop paths as safety-relevant.

For general exploratory bug hunts, treat the machine and physical-backend
configuration as trusted operator input that is required to be correct. Do not
select behavior caused only by an incorrect or intentionally unsafe
configuration as a program finding, including programmable digital-I/O
mappings that synthesize or bypass a configured safety signal. Investigate
configuration provenance, misuse resistance, or fail-safe schema constraints
only when the task specifically asks for configuration validation or hardening.
Continue to report code that fails to honor the valid loaded configuration or
that behaves unsafely with the repository's configured mappings.

For C++ changes, follow the repository's dedicated [C++ style guide](docs/cpp_style.md). Treat it as the formatting authority for new and modified C++ code.

## Continuous-path terminology

Use these names consistently in code, diagnostics, research notes, and discussion:

- **Source entity**: one canonical CAM line or arc.
- **Retained primitive section**: the untrimmed middle of a sufficiently long source line or arc.
- **Junction blend spline** (short form: **junction blend**): a local spline joining two retained primitive sections. It replaces only the trimmed ends near their junction. The current construction uses six-control cubic splines.
- **Short-entity cluster**: consecutive short source entities selected for replacement as one group.
- **Short-entity cluster spline** (short form: **cluster spline**): one variable-control spline that reconstructs and replaces an entire short-entity cluster. It does not merely connect the entities.
- **Execution span**: one timed axis-space cubic polynomial emitted by the trajectory planner. Reserve the word "span" for this meaning; do not use it for a group of source entities or a spline knot interval.

Use these geometry and jerk terms distinctly:

- **Normal sharpness**: `|kappa'|`, the normal component of the arc-length curvature-vector derivative. It omits the tangential `-kappa^2 T` component.
- **Full geometric jerk coefficient**: `|q'''|`, the complete arc-length third derivative of path position. For a planar curve, `q''' = kappa' N - kappa^2 T`.
- **Coupled path jerk**: the complete time-domain path jerk `q' j + 3 q'' v a + q''' v^3` used for trajectory feasibility and limits.

The two replacement structures are `retained primitive section -> junction blend -> retained primitive section` and `short-entity cluster -> cluster spline`.

## Architecture

NGC is a C++23 non-real-time CNC front end. Its interpretation pipeline is:

```text
lexer -> parser/AST -> InterpreterSession/evaluator -> modal Machine -> MachineCommand stream
```

`InterpreterSession` incrementally evaluates a program and emits one `MachineCommand` at a time. During Preview and Simulation, `GeometryStreamProducer` owns interpretation and constructs the shared prepared geometry before any trajectory timing:

```text
GeometryStreamProducer
    -> Worker / PreviewGeometryCollector                  (geometry-only Preview)
    -> PreparedTrajectoryExecutionDriver                 (timed Simulation)
       -> BoundedLookaheadTrajectoryPlanner
       -> ExactStopTrajectoryPlanner
       -> MotionBackend
```

`Worker` retains immutable prepared curves and presentation metadata as Preview's sole toolpath representation. `MachineSessionManager` owns the persistent Simulation session that consumes the same prepared stream through `PreparedTrajectoryExecutionDriver`. Ordinary motion becomes timed axis-polynomial `PlanChunk` values in atomic planning windows; probes and homing/service moves use executor-owned triggered moves. Before publication, the NRT trajectory compiler proves the per-axis position range of every execution span on both resident routes against configured soft limits and validates triggered-move endpoints. The RT executor independently checks each current commanded axis position and projected limited-joint position before committing it; a violation faults motion and preserves the last valid command.

`InProcessSimulationRuntime` owns the persistent `SimulationExecutor`, its
sleeping servo-scheduler thread, accelerated-playback coordination, synthetic
input policy, and Simulation-only timing and jerk diagnostics. The executor is
a thin non-RT adapter around `ProductionExecutorCore`; Simulation and Machine
therefore use the same execution and lifecycle state machine.
`MachineSessionManager` delegates Simulation runtime responsibilities to that
runtime. The runtime and executor survive individual program epochs; timed
scheduling is activated only for an active program epoch, while homing and
jogging currently use runtime-owned synchronous service stepping.
`ProductionExecutorCore` is the initial platform-independent, fixed-period,
allocation-free execution core for normal `PlanChunk` motion, axis-space
triggered moves, joint-space triggered moves, on-path alternatives, markers,
retirement, snapshots, faults, scheduled spindle-output events,
ordinary-plan controlled stop, and executor-owned jogging.
Only triggered service moves use the ordered SPSC execution-item queue.
Ordinary Program and MDI motion uses atomic resident planning windows. Lifecycle intent
uses a separate generation-tagged, three-slot SPSC latest-value demand mailbox;
the executor acknowledges the consumed generation in its snapshots and gates
plan activation on the current epoch's persistent demand. A single
`ExecutorDemandController` owns generation assignment for each NRT session, so
session, program, homing, and jogging code cannot construct or replay raw
lifecycle demand. `BackendLifecycleController` owns runtime start/stop,
power-demand convergence, and backend-fault reset for each session. Power On
succeeds only after the backend acknowledges the requested idle demand and
reaches its non-faulted held state. A timed-program backend fault from a live
executor faults the session. Reset first establishes persistent disabled demand, submits an
acknowledged ordered fault-reset transaction, stops the runtime, and leaves the
session Off; out-of-band emergency-stop reset converges through the same
disabled finalization. `BackendRuntime::stop()` returns one checked terminal
result containing the final post-shutdown executor snapshot; success means the
runtime is quiescent and its physical safe-output operation was acknowledged.
The external IPC peer publishes the same checked result before reporting its
terminal connection state. Only a successful, fault-free Disabled result may
place a session Off. External executor process loss and any startup or
power-off failure whose safe backend state cannot be verified instead place the
session in terminal Unavailable state. Unavailable is not resettable or
powerable within that session; it requires application/session reconstruction,
and it must never be relabeled Off or Faulted. Successful live fault and
emergency-stop recovery also resets
the interpreter's transient modal state while retaining the physically mounted
tool and synchronizing its canonical position from the exact recovered
stationary backend snapshot returned by lifecycle convergence; backend
coordinates are never replaced with frontend state. Stationary coordinate
transactions and token-matched jog updates and stops remain acknowledged
ordered controls. Exactly one NRT thread at a time owns publication, demand
publication, and transactional control submission; ownership can transfer
only after the prior owner has quiesced. Emergency stop remains out of band.
Spindle events execute once at entry to a stationary terminal packet.
Hold preserves the cursor, Resume cannot replay events, and Stop suppresses
future events on the abandoned route. Disable, Reset, Abort, and faults
establish the safe spindle output. The hosting servo thread reads the latest
fixed-size output state directly after each tick. Ordinary controlled stop
generates a fixed-size axis-space velocity-stop trajectory from commanded PVA
under configuration-carried physical velocity, acceleration and jerk limits.
It returns the abandoned horizon with its partial cursor, suppresses future
markers and permanently rejects resume for that epoch. A verified terminal
route ends at rest. An absent optional moving successor selects the proved
resident on-path alternative. A missing required continuation, discontinuous
seam or invalid moving admission instead freezes the cursor, requests safe
outputs and uses the same fixed-size stop generator from the actual commanded
PVA, including during retiming. No precomputed axis-space stop is stored.
This fault stop has no advance path or position proof. Check axis speeds,
axis positions and projected joint positions on every sample. Fault immediately
if generation fails or a sample violates a limit. Otherwise latch the
trajectory fault at rest, return the partial cursor without completion credit
and never acknowledge a hold or operator Stop. Emergency stop and host
protection remain independent.
Continuous and incremental jogs use a fixed-capacity
logical-axis-to-joint mapping,
jerk-limited scalar trajectories, token-matched velocity updates and stops,
bounded dead-man leases, travel limits, and physical stop limits. Its hosting
servo thread supplies sampled digital-input levels before each tick; the core
detects configured levels or edges and generates jerk-limited independent
triggered stops without importing hardware
acquisition or synthetic input policy. The core also provides the executor
mechanics needed by homing: same-epoch resume between triggered joint moves,
stationary masked joint-coordinate assignment, and constrained controlled-stop
cancellation of axis- and joint-space triggered moves. For ordinary
`PlanChunk` motion, it executes bounded on-path feed hold and resume by
retiming the existing polynomial cursor, intersecting aggregate and per-axis
acceleration authority while using configured tangential jerk to shape the
scalar rate profile, and preserving ordered marker progress. Full coupled and
per-axis jerk remain diagnostic rather than feed-hold feasibility limits.
For axis-space triggered moves, feed hold generates a constrained stop while
retaining the target and input condition, continues sampling during braking,
and regenerates the remaining approach on Resume. A sampled trigger during braking supersedes
only the Feed Hold generation that initiated braking. A delayed probe result
must preserve a newer Hold.
Homing joint moves carry executor-checked absolute position envelopes derived
from each phase's actual starting position and resolved target. After the
fixed backoff, homing samples the opposite switch level at zero motion before
starting the slow search; it does not require an arbitrary minimum travel
before accepting the slow-search trigger. A required homing trigger that is
not reached before its move target latches a backend and session fault,
establishes safe outputs, and prevents another motion attempt until reset.
`HostedExecutorRuntime` is the production-shaped `BackendRuntime` host for
the core. It derives fixed-capacity executor mappings and limits from typed
machine configuration, owns fixed-period ticking and stopped-state synchronous
service stepping, samples a fixed-size digital-input image before each tick,
and applies the fixed-size output state afterward through an injected I/O
boundary. After its servo thread quiesces, runtime stop faults any executor
that remains enabled and synchronously establishes the composed I/O safe state;
Mesa commits a final zero-output cyclic exchange and the spindle worker
reports either acknowledged safe stop or a latched stop failure before
shutdown returns. Those results are returned directly through the runtime stop
contract rather than inferred later from executor events or snapshots. The
physical Mesa
integration slice exposes unmodified board input levels through globally
unique bare field-input names and executes an
NRT-compiled, fixed-capacity double-register program. In addition to Boolean
`mov`, `not`, `and`, `or`, `xor`, and stateful `debounce`, the program provides
`sub`, `abs`, `le`, `ge`, and integral-mask `test`. Before input sampling, it
can read the executor's fixed-size motion context through `motion_flags`,
`move_joints`, `trigger_joints`, `apos_*`, `astart_*`, `atarget_*`, `jpos_*`,
`jstart_*`, and `jtarget_*`; uppercase probe, homing, and joint-mask constants
are compile-time values. It atomically supplies its logical-input image to the
executor. The same program maps the executor-carried `outN` logical-output
image into `fieldoutN` outputs staged for the configured HostMot2 SSR bindings.
Configured field-input names and logical input/output names share one global
namespace and appear as bare assembly operands; NRT compilation resolves them
to fixed numeric IDs. Numeric `fieldinN`, `inN`, `outN`, and `fieldoutN`
aliases remain available for low-level programs and tests. Field-input and
logical-output operands are read-only, while logical-input and field-output
operands are write-only. Every configured logical input and field output must
be assigned exactly once, and
debounce durations written as time are rounded up to fixed servo ticks during
NRT compilation. The physical backend program maps the prior LinuxCNC input
semantics directly: active-low INPUT1 supplies shared X/Y1/Z home, active-high
INPUT2 supplies external-enable permission, active-low INPUT3 and INPUT4 are
ANDed and debounced for 10 servo ticks to supply the probe, and active-low
INPUT5 supplies Y2 home. Its bounded adapter stages
commanded joint velocities as StepGen rates, requires
the watchdog for enabled motion, and converts any invalid cyclic exchange into
an executor host fault and safe output image. Its optional HostMot2 DPLL path
reads the firmware-reported phase-accumulator width during safe initialization,
programs one selected StepGen accumulator-latch timer relative to the servo
period, holds nonzero StepGen rates until the observed phase error converges
within a configured guard band, and latches a fault if a ready DPLL later
leaves that band. The Mesa executor adapter aligns returned accumulator
subcounts to commanded joint coordinates only while stationary, rebases
stable stationary coordinates after emitting the final feed-forward interval,
and otherwise applies bounded
proportional position correction on top of position-difference feed-forward. At a
stationary target, it commands zero StepGen rate because accumulator feedback
counts generated steps rather than physical motion, and stationary correction
could only produce persistent forward/reverse dithering. To preserve the
LinuxCNC `error-previous-target` loop semantics, the adapter tracks the target
associated with each staged StepGen command and compares the latched
accumulator position with the target that was actually active during that
latch interval, extrapolated to the DPLL latch time. As with LinuxCNC's
unconnected `command-deriv` input and `FF1 = 1`, feed-forward is the commanded
position difference over one servo period, not endpoint instantaneous
velocity. Because the combined cyclic exchange stages newly calculated rates
until the following exchange, its extra correction delay requires
`position_gain * servo_period < 1`; the production physical configuration uses
500 per second, for a dimensionless gain of 0.5 at its one-millisecond period.
The independent generated-step following-error monitor remains active. A zero
maximum generated-step error disables that
monitor only for explicit commissioning diagnostics. It holds
motion until DPLL-backed feedback is aligned and faults on moving alignment or
following-error violations. A locally detected alignment or following-error
fault stages the complete safe output image and attempts exactly one cyclic
exchange on the next servo tick even though the diagnostic fault is already
latched. A failed safe exchange falls back to the hardware watchdog and is not
retried by ordinary cyclic service. Disabled and faulted executor
states suppress the watchdog, StepGen motion, and digital outputs.
`HostedExecutorRuntime`, the external IPC backend, the Mesa stack, and all
physical-backend programs are Linux-only. For RT hosting, the runtime
excludes the calling NRT thread from the selected CPU and locks process
memory when configured. Its servo thread pins itself to that CPU, prefaults
128 KiB of stack at the host page stride, enters `SCHED_FIFO` and sleeps to
absolute monotonic deadlines. Host setup failure is fatal rather than falling back to ordinary
scheduling. A missed hosted deadline faults the executor and reapplies safe
outputs instead of issuing catch-up ticks. The servo thread aggregates
fixed-size timing summaries and publishes them through a bounded SPSC
diagnostic channel; the NRT peer bridges those summaries through a separate
versioned IPC ring into Machine session snapshots. Diagnostic backpressure never
blocks motion. Hardware acquisition and synthetic-input policy remain outside
the runtime. The runtime is the second backend-conformance target and is paired
end-to-end with `HomingController`. It is hosted by the physical Machine process
and by a hardware-free external test peer. There is no HAL component.
`ngc_mesa_backend` is the initial physical executor process: its NRT bootstrap
loads and cross-validates the typed machine and physical-backend
configurations. The physical-backend configuration owns the executor host
policy and composes independent Mesa motion and optional spindle roles;
`MesaBackendConfiguration` remains limited to Mesa motion hardware. The checked-in
`physical_backend.toml` enables the Huanyang spindle role. `PhysicalExecutorIo` composes motion I/O with
an optional `SpindleHardware` behind a bounded RT-to-NRT `SpindleWorker`;
serial communication never runs in the servo cycle, and worker shutdown or a
latched spindle communication fault requests the spindle safe stop. The worker
publishes success only when the hardware acknowledges that request and latches
a distinct fault on failure. Safety stops bypass and discard the ordinary
ordered spindle-command queue, and the worker rejects further commands until a
successful stop and explicit executor rearm with a complete desired state. One
atomic safety state owns request, safe-stop success or failure, and rearm;
compound hardware commands recheck it between
serial transactions so a superseded frequency write cannot be followed by Run.
The Huanyang spindle hardware uses an NRT Linux serial transport with bounded
transaction timeouts and the device's proprietary RTU packet shape and Modbus
CRC. Startup establishes stop before reading and validating PD004, PD005,
PD011, and PD141 through PD144. Commands write bounded frequency before
forward/reverse control, status polling reports scaled speed and current, and
response validation must cover slave, function, payload length, echoed selector
or frequency, control-status acknowledgement, and CRC. A valid control response
length alone does not establish that the spindle accepted a Stop.
`ngc_huanyang_spindle_diagnostic` is the standalone NRT
commissioning boundary. Its default operation establishes Stop, reports the
validated setup parameters, and polls status without commanding Run. Only the
explicit `--command-test-speed` path performs bounded CW, Stop-to-zero, CCW,
and Stop-to-zero phases. Signal interruption, normal destruction, and failures
attempt the safe spindle stop.
`ngc_mesa_backend` discovers and validates the 7I96, compiles the bounded digital-I/O
program, constructs `MesaProductionExecutorIo`, then starts
`HostedExecutorRuntime` and bridges it over the existing production IPC
rings without synthetic triggered inputs.
When `motion.safety` identifies a verified external-enable logical input and
its explicit `high` or `low` active polarity, loss of that level latches a
backend fault and safe outputs. A normal physical-peer
start is rejected when that safety input is not configured. The current
configuration maps the physical field-input name `external_enable_field` to
logical `external_enable` with active-high polarity. Loss of INPUT2 from the
external E-stop/enable circuit must latch `MESA_EXTERNAL_ENABLE_FAULT` and safe
outputs. The process is the application's configured Machine target but has not
completed staged physical commissioning. The typed Mesa backend
configuration loader shares only generic,
source-aware TOML field validation with the frontend machine loader and keeps
its hardware schema separate. The `ngc_mesa_stepgen_diagnostic` executable
combines that backend configuration with the authoritative Machine servo period,
discovers and validates a physical 7I96, configures DPLL, watchdog, pin routing,
and selected StepGens, actively commands bounded positive and negative rates,
and checks DPLL-latched accumulator travel. By default it applies the Machine
backend's configured memory-lock, CPU-affinity, FIFO-priority, stack-prefault,
and absolute-deadline host policy through the same reusable Linux facilities as
`HostedExecutorRuntime`; `--ordinary-scheduler` explicitly selects an
adverse-condition run. Fixed-size diagnostic accumulators report host wake
lateness, period jitter, UDP exchange duration, missed deadlines, and signed
DPLL phase error after convergence, including the faulting phase and lead-up to
a failed run. It
disables watchdog and rates on normal or signal-interrupted shutdown while a
cyclic exchange remains valid; a latched transport, protocol, watchdog, or DPLL
fault instead relies on the configured hardware watchdog to remove enable. It
is a board bring-up tool, not the production physical backend.
`ngc_mesa_io_program_benchmark` compiles the configured digital-I/O program
through the same production helper and measures batched input, output, and
combined passes entirely outside the servo cycle; timing instrumentation must
not be added to `DigitalIoProgram::executeInputs()` or
`executeOutputs()`.
`ExternalExecutorRuntime`
implements the NRT side of the versioned shared-memory IPC boundary and owns a
bounded `MotionBackend` proxy. `ngc_ipc_test_peer` is Linux-only test
infrastructure, not a selectable product backend. It validates typed machine
configuration during startup, hosts `HostedExecutorRuntime`, and bridges bounded
execution items, controls, events, and snapshots across the production IPC
path. On configured Linux RT hosts, its RT scheduler and
hardware-free I/O boundary prove the production execution and diagnostic path,
not physical I/O or hardware safety. The peer temporarily fakes axis-space
probe and joint-space homing inputs. Probe input triggers 0.5 machine units
before its move target; each homing input triggers after its joint travels 0.5
machine units from the move start. The peer lengthens its private copy of a
shorter triggered joint approach to leave trigger and stopping room. This
exists only so automated production-IPC tests can exercise probing and homing;
it does not fake other physical inputs.
On Linux, the checked-in `[machine_executor]` selects `ngc_mesa_backend`.
Hardware-free IPC tests explicitly select `ngc_ipc_test_peer`. Unavailable
physical I/O operations must fail or use explicit peer-owned synthetic policy.
Never fall back to Simulation for Machine operations. Preserve the separation
between interpretation, geometry preparation, trajectory planning, execution,
and hardware access. Never make geometry construction depend on whether the
consumer is Preview or Simulation.

The Phase-5 session foundation defines explicit backend-neutral power and
activity state, `MachineSessionSnapshot`, optional Simulation diagnostics, and a
bounded owning `SessionCommand` queue. `MachineSession` owns the interpreter,
prepared-geometry producer thread and channels, trajectory driver, presentation
tracker, execution-epoch counter, backend-neutral `HomingController`, homed-joint
state, backend-neutral `JoggingController`, `ExecutionCoordinator`, and
backend-neutral `ProgramExecutionController`. It also controls the powered
lifecycle of its `BackendRuntime`; On starts the runtime and an idle Off stops
it, while execution epochs reuse the same backend endpoint. Emergency stop uses
a dedicated fixed-size `EmergencyStopControlBlock`, not the ordinary SPSC
command queues. The GUI request and executor-owned
latched status use the same block for in-process Simulation and external
Machine runtimes, while the physical external-enable circuit contributes a
local executor source to the same latch. Any source faults an On session and
establishes safe outputs. While E-stop or a persistent I/O fault inhibits
normal ticks, the host must still service bounded window cleanup and
ownership handoff so the faulted epoch can drain before Reset.
Releasing a source does not clear the latch. Reset is
accepted only after every source is inactive, stops the backend runtime, and
returns the session to Off; a separate On action starts it again. Each program
or MDI epoch copies the latest stationary backend commanded position into the
interpreter's canonical pose and the trajectory planner origin before
evaluation begins; epoch reset never overwrites backend position from frontend
state. The program controller matches Feed Hold and Stop acknowledgements
to the current epoch, demand generation, and mode. An already held executor
can acknowledge Feed Hold without a new transition. Stop and failure cleanup
retain ownership until the executor acknowledges Stop at rest with no queued
motion, or the backend reports a terminal fault or loss. After the driver retires
the program, a fresh Idle acknowledgement supplies the final position before
completion. A paused session continues servicing faults and peer loss.
`MachineSession` routes timed
backend events and presentation-aware bounded driver pumping through one
backend-neutral program operation service step and returns both normalized
running, held, stopped, completed, or failed outcomes and owned host-publication
effects. `MachineSessionHost` applies those backend events and interpreter
status messages to its shared snapshot only while holding the host mutex;
session-owned presentation updates use the explicit presentation-lock callback.
It admits and dispatches queued
program, MDI, homing, and
jogging starts, validates their activity ownership, and releases Program/MDI
activity when the execution epoch finishes. `MachineSessionManager` owns
per-session hosts behind a target router and queues starts, feed hold, Resume,
and Stop through the selected boundary. Every target-dependent manager operation
requires the current generation-tagged `MachineControlAuthority`; stale or
wrong-target commands and unsafe control transfers are rejected under the same
manager lock used for admission. The production application constructs
Simulation through `InProcessSimulationRuntime` on Windows and Linux. On Linux
only, when `[machine_executor]` is present, it constructs Machine through
`ExternalExecutorRuntime`. `SessionBackendRuntime`
keeps mock-only accelerated pacing, diagnostics, and synthetic inputs on the
Simulation branch while forwarding the Machine branch to the external process.
An explicitly test-only in-process MachineRun-mode host remains available for
deterministic routing and checkpoint tests. Checkpoint import
requires powered, stationary, idle, homed, fault-free Machine state and a
powered-off idle Simulation session; it copies backend position/joints,
homing, canonical modal and persistent parameter state, presentation, and the
complete live tool table, then powers Simulation and advances generation-tagged
control authority. Simulation changes are never copied back to Machine.
`MachineSession`
owns homing and jogging runtime-service callback
construction plus thread-safe live service observations. The NRT-only
`ServicedMotionOperation` shared by both controllers owns lifecycle-demand
publication, bounded servicing, event and snapshot draining, post-start
stop-and-quiesce cleanup, final stationary observation, and runtime-stop/session-fault
fallback. A serviced-motion activity remains owned until that scope observes
stationary completion, a backend fault, or safe disable. `BackendRuntime`
provides the NRT service mechanics used by those controllers;
`InProcessSimulationRuntime` supplies synchronous service-clock advancement,
waiting, and synthetic homing-switch preparation without exposing that policy
to the backend-neutral session.
`MachineSession` owns the live tool table, persistent parameter and tool-table
store paths, tool-table revision tracking, and completed/stopped/failed epoch
persistence boundaries. Program and MDI epochs reuse that session-owned table
instead of receiving an application-owned copy. Synthetic homing input policy
and service-clock advancement for homing and jogging remain in
`InProcessSimulationRuntime`.
The executor core and the IPC bridge each publish execution snapshots
through a single-producer, single-consumer latest-value mailbox so a delayed
reader retains the final commanded position. Execution events remain ordered.
Rebuild both IPC endpoints together whenever the shared-memory ABI changes.
During timed program epochs, the facade's dedicated snapshot service is the
sole consumer of backend execution snapshots and maintains a latest-value NRT
observation independently of geometry and trajectory-planning work. GUI
snapshots overlay that observation during program execution. The host drains
and applies the final observation before publishing completion. It clears the
cached observation and timing under the session lock before exposing a new
program or MDI epoch so stale positions and faults cannot cross that boundary.

The intended evolution toward persistent Simulation and Machine sessions, isolated parameter persistence, Machine-to-Simulation branching, and a separate composed physical-backend executable is documented in [Machine sessions, persistent Simulation, and the physical backend](docs/machine_session_backend_architecture.md). Treat its remaining session and backend phases as a design and implementation roadmap, not as a description of functionality that already exists.

`Memory` explicitly exports and imports only predefined nonvolatile canonical cells. The strict version-1 parameter store is parsed and written by NRT application code with complete validation and atomic replacement. Startup initializes `simulation_parameters.var` for Simulation and `machine_parameters.var` for Machine when available. Orderly shutdown saves only successfully initialized stores. A failed load remains visible and prevents overwriting that invalid store at shutdown. Tool tables use the same isolation model: startup migrates the legacy `tool_table.txt` into complete `machine_tool_table.txt` and `simulation_tool_table.txt` stores only when neither isolated store exists, and rejects a partial migration. Each session owns its live tool table across program and MDI epochs, persists changes only to its own store, and synchronizes `G10 L11` after prior motion before calibrating a complete tool record against G59.3.

Pendant device access is NRT and separate from `MotionBackend`. `HidTransport` owns platform HID discovery and report I/O, while model drivers such as `vista_cnc_p2s::Driver` own device report framing, decoding, and display payloads. A model device-session manager owns its reader thread, cumulative wheel counts, ordered control-change events, latest snapshot, display serialization, and cancellation; heartbeat-only reports update its snapshot without filling the control-event queue. VistaCNC P2-S reads have a two-second report deadline, after which the outstanding platform read is cancelled and the session disconnects. Keep Windows handles and Linux HIDAPI handles behind the transport boundary; pendant drivers and managers must not call `Machine` or the backend directly.

Model pendant profiles translate device-session events into model-independent operator intentions without executing them. In P2-S Step mode, wheel movement uses the configured fine increment with the EN button released and the configured coarse increment while it is held; changing the button level does not cancel Step motion. Touch-off adjustment and feed-override adjustment still require the ordinary held-button state after an observed release and fresh press. Connection and selector/safety transitions disarm held-button actions until another release/press cycle. Selector transitions, OFF/E-stop level changes, and disconnects cancel or inhibit actions; releasing OFF or the pendant E-stop never enables motion or allows a same-report wheel action. Preserve the right selector's observed transient zero as an inhibited break-before-make state rather than a command selection.

P2-S Zero mode stages a desired work coordinate at the current physical point in configured fine-distance increments. Button release preserves this staging so a firmware-recognized double click can commit it; selection or safety changes discard it. Commit updates the active WCS canonical memory and cached offset only while no motion owner is active. It must not be implemented as generated G-code.

P2-S Velocity mode requires the EN button to remain held after a fresh release/press cycle. Timestamp byte-0 detents when their reports arrive and require two same-direction detent reports within the bounded pairing interval before starting motion. Derive velocity from the smoothed inter-detent period; do not command velocity from the byte-1 50 ms rate code or the wrapping bytes 4-5 firmware motion accumulator. Accumulator changes may provide periodic opportunities to renew the command or evaluate the missed-detent deadline, but accumulator magnitude or decay must not prolong motion. A direction reversal resets the estimator and requires a new pair. Velocity updates retain one stable jog token, renew its dead-man lease, and recompute jerk-limited motion from the current PVA state. A missed-detent deadline, button release, selector/safety change, disconnect, or lease expiry requests a constrained stop.

`operator_control::JogController` is the shared NRT authority that converts model-independent pendant jog intentions into bounded backend controls. After homing, pendant axis selections produce logical-axis jog targets; joint-group and individual-joint targets remain service/pre-homing operations. It must reject rather than defer pendant motion while another owner is active. Step jogging is bounded to one active/submitted increment plus at most one pending follow-up: one accepted wheel report produces one signed configured increment regardless of its raw count magnitude, and additional detents are ignored once that single lookahead slot is occupied. A cancellation discards the follow-up and requests a token-matched constrained stop. Fine/coarse Step distances are typed machine configuration; Step execution uses the selected axis/coupled joints' full physical velocity, acceleration, and jerk limits.

The VistaCNC P2-S LCD is two eight-character rows and requires periodic output reports with advancing sequence bytes. While an axis is selected, identify the active WCS and axis on the first row and show its signed work position, including the active tool offset, on the second. Zero mode instead shows the axis and live work position on row one and the active WCS plus staged target coordinate on row two. LCD formatting and refresh remain NRT presentation concerns. The device manager owns a latest-value asynchronous display worker: changed presentation wakes it immediately and unchanged text is refreshed every 20 ms. Because output can echo into input after a newer frame is sent, retain and filter a bounded history of recent display prefixes.

## Build and test

The supported development environments are Windows and Linux with Clang, Ninja, and CMake. Windows builds only the application, in-process Simulation, platform-independent libraries, and applicable tests; it does not build the external Machine runtime, IPC peer, Mesa stack, or physical-backend programs. Windows uses vcpkg for GLM. Linux uses system GLM, OpenGL/GLU, window-system development packages, and HIDAPI's hidraw backend as documented in `docs/linux_build.md`. GLFW, ImGui, toml++, and PathTempo are submodules. PathTempo privately provides the pinned Ruckig fork used by trajectory timing, and NGC's other NRT motion generation shares PathTempo's Ruckig target.

Configure a fresh Release build with:

```powershell
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ -DCMAKE_TOOLCHAIN_FILE="$env:VCPKG_ROOT\scripts\buildsystems\vcpkg.cmake"
```

Build and test with:

```powershell
cmake --build build
ctest --test-dir build --output-on-failure
```

Both platforms run the core suite in `src/test.cpp` and the production executor
suite in `src/ProductionExecutorCoreTests.cpp`. Keep tests independent of
operator configuration, tool tables, autoload programs, and the source working
directory. CMake generates test-only loader and subprocess inputs in
`build/test-fixtures` from `tests/fixtures.cmake`.

Project warning flags are target-scoped; dependency targets must not inherit them. Do not override CMake's configuration-specific optimization flags: Debug retains the toolchain's standard unoptimized behavior, runtime checks, assertions, and symbols; Release, RelWithDebInfo, and MinSizeRel retain their toolchain defaults.

## Configuration and interpreter semantics

`machine.toml` is loaded and validated during NRT startup through `MachineConfiguration`. On Linux, the application passes its resolved path to the selected external Machine peer, which independently loads it before starting its RT thread. Keep toml++ and disk access inside configuration loaders. Planners, workers, and RT-facing backends receive typed configuration; configuration parsing must never enter the RT cycle.

- `machine.units` selects the fixed internal `Machine::Unit`.
- Trajectory, axis, joint, jogging, probing, simulation, and homing values use the configured machine unit and seconds as documented in `machine.toml` and `MachineConfiguration`.
- `rapid_velocity` is converted at the loader boundary to the per-minute representation expected by canonical motion.
- `simulation.scheduler_period` must be an integer multiple of `servo_period`.
- `[machine_executor]` owns the external executor path, optional resolved
  backend-configuration path, and required independent authoritative
  `servo_period`. It never inherits Simulation timing.
  The selected backend configuration's `[runtime]` table owns the optional
  Linux-only `realtime_cpu`, `realtime_priority`, and `lock_memory` host
  policy. Configuring one of the CPU/priority pair requires both.
- The loader owns and validates logical axes, axis-to-joint topology, digital-input IDs, probing input, per-joint motion/homing values, and ordered homing groups. Logical coordinates without configured axes, duplicate or out-of-range IDs, and incomplete joint/group mappings are startup errors.
- Encoder-index homing is not supported, and `joints.homing.use_index` is rejected. Single-joint homing groups do not accept group-policy options. Multi-joint groups require the fixed supported policy declared by `start_together = true`, `stop_each_joint_on_trigger = true`, and `final_move_together = true`: grouped phase starts, independent constrained joint stops on their own switches, and a grouped final move.
- When `homing.require_before_motion` is true, Program and MDI admission requires every configured joint to be homed. Accepting any new homing operation immediately invalidates prior homing confidence; only complete successful homing restores it. Homing and pre-homing joint service motion remain available.
- A positive homing `backoff_distance` means clearance behind the fast-trigger position. `switch_position` is assigned at the slow latch and `home_position` is the final post-latch destination.
- Jog start limits come from `[jogging]`; jog stop and lease-expiry authority comes from the physical axis/joint limits carried in `stopLimits`.
- The typed configuration resolves each logical axis velocity, acceleration, and jerk limit against every mapped joint limit divided by the absolute joint coordinate scale. Axis-space planning and jogging consume those resolved limits; service/pre-homing joint-group jogging continues to use raw joint-space limits.

Preserve these interpreter decisions:

- Skip block-deleted statements before evaluating expressions or performing any special handling. Reject duplicate words, conflicting codes within one modal group, and non-finite numeric values, including conversion overflow.
- Simulation and MachineRun finish the current block on M2 or M30 and skip all later blocks and sources. Preview continues through the source for inspection.
- An S word under M3 or M4 updates spindle output in command order. S0 stops output and retains direction for a later positive S. M5 cancels the direction, so S alone cannot restart the spindle after M5.
- G20/G21 program values are converted into the configured machine unit as blocks are consumed. Scale X/Y/Z, I/J/K, G94 F, and G10 linear offsets; do not scale A/B/C or selector/index words.
- Tool-table values and persistent coordinate offsets are already in configured machine units and are not rescaled when G20/G21 changes. Startup/application code owns tool-table disk I/O and injects the resulting table; `Machine` construction performs no filesystem access.
- `beginProgramRun()` resets transient pose, modal state, tool offset, dynamically allocated program storage, and the local stack while preserving the tool table and predefined parameter cells through address 6000. `Machine` does not retain generated commands.
- Numeric parsing must consume the entire input. Tool-table parsing is line-oriented, accepts a final unterminated line, rejects duplicate tools with row context, and must not accept partial file I/O.
- G43 applies the full XYZABC tool offset; G49 clears it. G53 bypasses work-coordinate offsets but retains the tool offset. Preserve explicit-G53 metadata through every consumer.
- M6 validates that the selected tool exists and emits an ordered spindle stop before invoking `_tool_change`; a zero routine return or any nested interpreter failure is fatal to the active run. A typed tool-change modal checkpoint restores the caller's ordinary modal groups, feed and spindle-speed settings, selected tool, active WCS/#5220, and exact applied G43/G49 offset after the routine, including on failure. It deliberately retains the stopped spindle mode, newly loaded physical tool, position, probe results, persistent parameter changes, and tool-table mutations. Publish the restored presentation at the ordered post-routine boundary.
- `InterpretationMode` maps `_task` to Preview = 0, Simulation = 1, and MachineRun = 2. Parameter 6000 is read-only.
- IJK arcs allow one in-plane center word to be omitted as zero, but require at least one applicable center word. G91.1 makes IJK incremental; G90.1 makes it absolute in the active work coordinate system without changing endpoint mode. Reject zero radius and radius mismatch beyond `Machine::arcTolerance()`.
- G64 is executable. Its optional non-negative P value is a blend/control-spacing scale in machine units, not a strict maximum-deviation tolerance. G61 and G61.1 clear it.
- Rapid `MoveLine` speed `-1` is a sentinel, not a physical feedrate. G1/G2/G3 require an established positive modal feedrate and must report a recoverable `InterpreterError` when it is absent.

Reserve `PANIC` for internal invariants and impossible program states. Unsupported or malformed G-code, missing tools, invalid G10 operations, and other program-input failures use the recoverable interpreter-error path. Source-related errors include source name, line, and column without duplicate prefixes.

`InterpreterSession` exposes one chronological typed `Print`/`Alert`/`Error` status stream. Do not split terminal errors into a separate collection or regroup messages by severity. Planning, execution, backend, and interpreter failures are fatal to the active G-code run: report them to the chronological UI status stream and `stderr`, and never silently skip commands, discard a buffered horizon, publish an unproved plan, or fall back to a less capable motion mode.

## Prepared geometry and G64 construction

`PreparedGeometry` is immutable NRT data shared by Preview and timed planning. A prepared curve is an exact line, the shared endpoint-exact arc reference, or a spline containing its degree, controls, knots, derivative control nets, arc-length bracket table, and exact inverse-cache policy. `PreparedPathPiece` selects an interval of that curve and carries stable piece/command identity, programmed feed, ordered curve-distance presentation activation stations, replaced source intervals, and geometric samples. The geometry producer owns source-command-to-curve activation placement; the trajectory compiler maps those prepared stations to exact normalized execution markers in emitted packets. Every spline carries timing data and independent geometric samples per non-empty knot interval, so each interval becomes one timing piece. Adjacent intervals duplicate their common knot sample and retain their own one-sided third derivative; do not share `q'''` across a merely C2 knot. Cluster intervals additionally carry producer-computed static geometric velocity caps and local programmed feeds. These caps remain separate from programmed feed so later feed scaling can reuse them. Dynamic time laws, execution spans and packetization do not belong in prepared geometry.

The endpoint-exact arc reference is authoritative for Preview and planning. It supports directed CW/CCW major arcs, full circles, helices, non-XY planes, and accepted decimal-IJK radius mismatch while reaching both canonical endpoints exactly. Preserve ordered distance association and certified adaptive-integral inversion; do not substitute tolerance-near cache matches, unchecked table interpolation, unordered nearest-geometry tests, or a constant-radius assumption.

An executable G64 chain contains only:

- exact retained line or arc sections;
- local six-control cubic junction blends; and
- variable-control cluster splines replacing bounded short-entity clusters.

For each source entity, `p_entity = min(P, entity_arc_length / 6)`. An ordinary junction replaces the final `3*p_incoming` and first `3*p_outgoing`; line controls remain on the source lines, while arc-side controls preserve endpoint tangent and curvature. The junction itself is not a control point. Retained primitive sections keep their own feed; a junction blend uses the arithmetic mean of its adjacent entity feeds.

Within each reconstruction window, consecutive interior source entities of length at most `6P` form a short-entity cluster. The first and last source entities can anchor a cluster even when short. A short anchor contributes half its length to each adjacent replacement or retains its outer half at a chain endpoint. Production quintic fits involving a short anchor must pass the ordered source-tube proof. Failed fits can retry with bounded finer knot spacing. Every retry must pass the same proof, including fits with two long anchors. Cluster knot intervals retain local programmed-feed boundaries for timing. `spline_detail::continuousSplineFitSolver()` is the one production selection point; the current default is `VelocityTargetedBandedFairness`. Only cluster reconstruction uses the variable-control quintic B-spline path. Junction blends remain six-control cubic B-splines. Both use clamped open-uniform knot vectors. Preview and timed planning must consume the exact same prepared controls, degree, knots, samples, feeds, and source-interval metadata; neither may independently reconstruct geometry. Replaced source geometry may be displayed for inspection but is not executable motion.

Geometrically linear multi-knot splines retain one exact chord-distance inverse bracket per knot interval. Do not collapse them into one bracket across several knot intervals because spline arc-length inversion evaluates each bracket using one owning basis span.

Rapids, explicit G53 motion, probes, non-G64 motion, P changes, discontinuous endpoints, protected presentation changes, and non-motion commands are protected boundaries. Do not blend across them or solve planning/capacity problems with synthetic connectors or a whole-path spline fit.

G17, G18 and G19 alone do not end an otherwise compatible G64 chain. Resolve each arc in its active plane and retain that plane in the command presentation for ordered activation.

## Prepared streaming and lifecycle

`GeometryStreamProducer` is the sole producer for the owning bounded `PreparedGeometryForwardChannel`. `Worker` or `PreparedTrajectoryExecutionDriver` is the sole consumer. `GeometryFeedbackChannel` carries synchronization releases, canonical Preview probe results or executed probe results, and aborts in the reverse direction. These NRT move-owning channels are distinct from the allocation-free RT-style `MotionBackend` channels. They must never drop, overwrite, reorder, or silently combine messages. Keep the nonblocking release/acquire SPSC fast path and a sleeping path without lost wakeups.

Prepared slices are storage and streaming boundaries only. Consecutive slices with the same chain ID are one continuous geometry chain for Preview and timed planning. A slice boundary must not create an exact stop, reset velocity or acceleration, split a cluster spline, duplicate command activation, or require a connector. `PreparedContinuousEnd` is the semantic chain terminator. Preserve canonical endpoint continuity and unique piece IDs across every slice transition.

The default 0.25-second preparation target uses `path_length / programmed_feed`. The producer normally finalizes the replacement entering the next long anchor, publishes eligible pending work, and carries the outgoing replacement into the next slice. Construct a deferred retained anchor section once, after its outgoing replacement is known. Independently of duration, bound uninterrupted short sequences by selecting a low-turn source near the end of a full reconstruction window. Publish the complete fit through that source's midpoint and retain the shared source and uncommitted suffix. The next fit inherits the same primitive position, tangent and curvature. The shared command must activate only on the incoming side.

Synchronization is explicit. Parameter reads, M6 preparation, externally visible `print`/`alert`, probing, homing, and M0 program pauses must not run ahead of required motion. `alert[...]` publishes a typed persistent operator message, while M0 is the sole continuation boundary and Resume is its authoritative acknowledgement. `GeometryStreamProducer` publishes synchronization/probe/program-pause fences and stops interpretation until the matching feedback arrives. Preview automatically resumes M0 after consuming prior geometry; timed execution releases it only after already-published motion reaches the required held boundary and the operator requests Resume. New operations that consume executor/hardware state or create externally ordered physical effects require an explicit barrier.

`InterpreterSession::next()` is the compatibility NRT interface and acknowledges generic synchronization immediately because it has no executor. Prepared consumers use source-aware `nextWithBlocks()` through the geometry producer. Block lifecycle records have stable execution ID, source, line, and text; nested blocks complete only after evaluator return.

Each run starts from reset state and must not append to a prior run. Consumer-thread evaluator exceptions become `InterpreterError`, not assertions, process exits, or GUI-thread exceptions. Timed simulation stops and clears active/queued mock motion on fatal error, then copies the chronological status stream into its snapshot.

## Trajectory planning and RT-facing execution

`ExactStopTrajectoryPlanner` treats canonical exact-stop motion as rest-to-rest jerk-limited motion. It uses PathTempo's scalar transition solver, maps its time-domain cubic phases to XYZABC cubic polynomials, and validates aggregate path plus per-axis velocity, acceleration, and jerk. Lines and endpoint-exact arcs share the fixed-capacity `PlanChunk` representation. Exact polynomial extrema are final authority; preliminary samples or analytic caps are not proof.

`BoundedLookaheadTrajectoryPlanner` collects compatible prepared G64 pieces across slice boundaries. Rolling readiness and cut selection count timing pieces after knot subdivision. Open chains collect a target prefix and another target of provisional geometry. Cuts may move later to find a valid boundary. Ended chains can publish a shorter remainder. `trajectory.lookahead_duration` sizes the stop-proof search in predicted seconds. Rolling splits require a dynamically feasible nonzero PVA boundary and a proved stop-feasible initial suffix section; the proof section may end before the retained suffix. Zero and Spatial size the first stop proof from the attempted cut speed and retry up to the usual lookahead section before reducing speed. Either side may be compiled first. Within one append-only prepared window, failed prefixes may be reused only at the same exact cut and speed with unchanged entry state, limits and planning effort. Never reuse a failed suffix proof after an append. The estimate selects geometry only. Every accepted proof must compile a complete stop from the exact boundary under the original limits. Rolling boundaries may use retained-line interiors or prepared cluster-spline knot boundaries; cluster splits partition the existing immutable curve, knot-interval timing metadata, and geometric samples without reconstructing geometry. A cluster-knot boundary velocity must respect both adjacent intervals' programmed feeds and prepared static geometric velocity caps, and both split sides must retain every source-command record referenced by their pieces. Do not enable arc-interior anchors by weakening exact boundary equivalence. Protected boundaries or `PreparedContinuousEnd` finalize the remaining chain.

For prepared continuous motion, `PlannedExecution` owns the normal route and
`ContinuousWindow` records the epoch, window identity, moving predecessor,
chain provenance and emitted entry and exit. A moving window also owns the
winning compiled on-path stop, its activation records and exact prepared
remainder. Verify both routes and the emitted seam before advancing planner
state. Allocate disjoint chunk, execution span and marker IDs in the same
epoch while keeping the next normal predecessor and solver pose at the
moving exit. Publish the normal route and its alternative atomically.
`ProductionExecutorCore` advances both routes through one retimable cursor
and chooses once at the moving exit. Supply hold retains window ownership.

Every Simulation and Machine Program or MDI epoch uses `PlanningWindowBackend`.
The session is the only publisher. One exact command uses one initial
terminal window, even when the prepared slice contains many commands.
The padded cubic route must have one entry marker and a stationary
exit. At most one spindle event is eligible, at ordinal zero on a single
constant normal polynomial. Charge output work to traversal and present
the effect at selected packet entry. Continuous normal motion remains
quintic and event-free. Local and peer writers independently verify payload,
limits, PVA, IDs, route structure, capacity and traversal before publication.
Retain exact inputs until activation. A revoked attempt spends physical
IDs without advancing logical coverage. A single reusable session worker
computes private candidates for all ordinary exact and continuous motion.
The session classifies each result after ordered observations, owns promotion
and publication, and quiesces outstanding work before releasing the planner.

Drain service effects and await a servo-acknowledged stationary handoff
before window execution. Drain all window tickets and ordered route effects
before returning to service ownership. During a registered program, only
its probe approaches may use triggered ingress. Exclude homing and jogging
until the epoch ends, including at supply hold. Await registration
before Run and keep protective demand independent. Resolve each pending
reservation or Finish before relinquishing the writer. Only acknowledged
private cancellation releases an upload without a disposition. Apply ordered
proxy deliveries before the next service pass and require transport drain
in addition to the epoch fence.

Linux Machine IPC uses ABI 16. Both the configured Mesa backend and the
hardware-free peer bind a fresh connection session, configuration fingerprints
and independently resolved servo period and trajectory limits. Reject
incompatible peers. The explicit `MachinePeerForTesting` constructor selects
the test peer and omits physical configuration. Keep the
test peer's capture delays exclusive to ordinary scheduling. The session
keeps one stable motion endpoint across power cycles and acquires the
connection-specific window backend at epoch start.
The peer's sole NRT publisher services triggered ingress, independent demand and
window traffic against one hosted core. Keep ordinary and window snapshot
consumers separate. Count only core events toward delivery dependencies.
An item overtaken by epoch closure can settle its wire index without earning
execution credit. The frontend normally unlinks the shared-memory name.
If the peer observes loss of its previously validated parent, it assumes
name cleanup on close. A bridge error alone never transfers that duty.
Parent loss cannot produce a verified shutdown report for the lost frontend.
Invalidate unresolved ownership on peer loss and retain
terminal Unavailable. The last sample can retain the pre-loss position and
velocity for diagnostics. An Unavailable snapshot must never advertise active
motion, including after the timed observation thread drains and joins.

One chain owns the planner through acknowledged handoff. Keep logical command completion
separate from marker activation, ticket return and interpreter closure.
Prepared piece endpoints carry the last fully covered source command.
Interior splits leave that obligation on the right. The NRT driver settles
only selected, executed packets. Release protected work only after ordered
terminal rest or confirmed exhaustion at supply rest, ticket and effect drain,
and acknowledged return to service ownership. An empty open remainder keeps
the chain outstanding. Require the matching continuous end before closing an
exhausted supply boundary without motion.

For continuous planning, `WindowPlanningCoordinator` borrows the
epoch planner for one chain. Keep the unsplit moving suffix independent
of the exact stationary remainder and retain later prepared slices until
selection. Only activation and the matching moving decision promote a
successor. Allow at most one speculative solve or candidate. Classify its
result after servicing ordered observations. Discard obsolete moving
results without losing stream errors or recycling physical identifiers.
Selecting the alternative permits private planning from its predicted
rest. Before submitting a restart, match the ordered supply rest and window
snapshot to the exact prepared cursor, physical branch and stationary PVA.
Service pending controls and require the current acknowledged Run generation.
The executor rechecks the unconsumed boundary and generation at admission
and activation. Only activation consumes the boundary. Hold requires explicit
Resume. Retry a revoked restart with fresh physical IDs. Preserve logical
activation and completion progress through every restart. Healthy supply
waits retain spindle output and can restart automatically under Run.
A matched Feed Hold may close an exhausted supply boundary after the
matching chain end. Inspect only ordered closure records while held.
Defer further geometry and commands until Run. Stationary closure grants
no restart authority.

Before publication, preflight intrinsic packet, marker and traversal
limits before upload. Retry an oversized rolling result from the same
prepared entry with bounded earlier legal moving cuts and fresh physical
IDs. Whole-chain mode never switches to rolling. Recheck resource limits
at publication and admission. Keep NRT diagnostics separate for attempted
solves, entered routes and completely executed chunks. Derive selection
from validated effects and retain no plan solely for diagnostics.

Ordinary planning failure uses a separate
bounded transaction. The executor checks the failed entry against the
selected route at consumption. A moving failure after alternative selection
is stale. A failure of the selected restart or the epoch stream remains
current. Latch current failure independently of lifecycle demand, revoke
unentered work and finish the trusted resident route to verified rest with
restart inhibited. Feed Hold still suspends the cursor until explicit Resume.
Operator Stop and existing safety and trajectory-trust protections override
protected completion. Establish safe outputs at failed rest. Require the
matching failure acknowledgement, selected effects, ticket drain and
ownership handoff before terminal cleanup. Reconcile the interpreter to
the acknowledged stationary position. Producer cancellation alone must
never abandon protected motion.

One executor fence covers the entire Program
or MDI epoch, including probes and every window ownership transition.
Request final Idle before waiting for normal closure. Acquire the matching
fence before the final drain of ordered effects and dispositions. Join that
drain and ownership handoff with the matching terminal acknowledgement in
either observation order before releasing the operation. Supply rest never
seals an epoch. Reject sealed work and discard abandoned obligations without
crediting partial or unentered commands. Keep protective actions independent
of reader progress.

PathTempo owns continuous scalar timing. NGC supplies ordered timing pieces with differential stations and boundary PVA, then materializes the scalar law into axis-space execution polynomials. Continuous timing must enforce programmed feed, aggregate path limits, per-axis limits, coupled acceleration `q' a + q'' v^2`, and coupled jerk `q' j + 3 q'' v a + q''' v^3`. PathTempo always applies its sampled differential-station corrections during the initial timing passes using the configured limits without caller-side derating. NGC then adaptively constructs local-coordinate endpoint-PVA quintics for all normal continuous motion, certifies their derivative-control bounds and ordered geometry, returns unresolved per-piece corrections to PathTempo in one batch, and emits the complete verified quintic sequence only after the corrected solve converges. NGC's materializer and final packet gates allow a one-percent verification tolerance above configured aggregate and per-axis acceleration and jerk limits; velocity uses only a `1e-7` relative numerical ratio tolerance. A sub-servo quintic that exceeds the tolerated pointwise jerk limit may pass only when its complete acceleration-control hull proves that the resulting acceleration excursion fits within the same tolerated servo-period jerk budget. NGC's emitted-polynomial extrema, C2 continuity, capacity, activation ownership and certified rest remain final gates. Exact-stop motion uses cubics padded into the same degree-aware representation with the same one-percent dynamic-limit verification tolerance. Bounded planning resource exhaustion is a detailed fatal error, not permission to publish partial or unproved work.

Production `PlanChunk` values carry a fixed-capacity ordered array of generic execution markers. Each marker contains only an opaque ID, normal-span ordinal, and normalized span parameter. `MotionBackend` emits the opaque marker event when its actual normal-trajectory cursor crosses that parameter, including every ordered marker crossed in one servo tick. Feed hold and resume preserve the marker cursor, so they neither emit a marker early nor repeat it. The NRT execution driver maps marker IDs to presentation state; G-code commands, presentation objects, and UI state never enter the backend. Marker capacity exhaustion is fatal planning evidence, not permission to activate early or drop an event. Production activation does not require polynomial splitting.

NGC must not duplicate PathTempo's differential-station reduction into caller-supplied per-piece acceleration or jerk limits. It supplies programmed feed, prepared static geometric velocity caps, differential stations, and machine-wide path/axis limits; PathTempo returns the effective per-piece limits used by NGC's materialization and diagnostics.

Continuous compilation packetizes verified NRT polynomials into `PlanChunk` values with at most 256 execution spans each. `AxisPolynomialSpan` is a bounded, trivially copyable degree-aware local-coordinate representation for padded cubics and quintics. The backend evaluates position, velocity, acceleration and jerk directly without allocation. Geometry pieces may cross packet boundaries. The branch state must match the emitted endpoint. Only the final packet of the complete route to rest may declare `ChunkExit::Terminal`. Every other packet requires a verified continuation, including the last normal packet of a moving window.

The RT-facing contract contains only bounded, allocation-free execution, control, event, and snapshot data transported by SPSC channels. `ExecutionItem` contains `PlanChunk`, axis-space `TriggeredMove`, or joint-space `TriggeredJointMove`. Only the latter two may enter the fixed-size `ServiceMove` queue. Direct `tryPublish` of a `PlanChunk` must fail. Do not add G-code entities, prepared curves, UI strings, TOML objects, simulated-input policy, debug geometry, or unbounded ownership to `MotionBackend`. Planning diagnostics are NRT-only and may be exposed through `SimulationSnapshot` or mock-only diagnostic interfaces, never the generic backend.

## Triggered motion, homing, and jogging

HAL must never call `Machine` directly. Preserve the probe ownership flow:

```text
Machine emits ProbeMove
    -> driver publishes TriggeredMove
    -> executor samples the configured input and owns the constrained stop
    -> driver converts completion to ProbeResult
    -> Machine resumes after the probe barrier
```

`TriggeredMove` is a generic signal-terminated axis-space move. The executor generates the approach, samples the digital input every servo cycle, latches the full trigger state, and owns the jerk/acceleration-limited stop. Completion distinguishes trigger and stopped states from `ReachedTarget`, `Aborted`, and `Fault`; it contains no probe-specific interpreter or tool geometry.

Logical XYZABC axes are not motors. The backend owns axis-to-joint mapping and gantry squaring offsets. Use `TriggeredJointMove` only for homing, squaring, and service operations that temporarily decouple joints. Initial search and pull-off are joint-relative because machine coordinates do not yet exist. Establish joint position only while held and only after all participating joints stop; coordinate soft limits apply after homing.

Mock probing and homing policy stay outside `MotionBackend`. Synthetic mock input transitions change only simulated input state and must not supply a predicted stop point. Preview resolves a probe at its canonical target; timed Simulation returns the backend's latched physical-style result. Canonical preview toolpaths use emitted command coordinates and G53/WCS/tool-offset semantics; physical tool dimensions affect only the tool overlay and simulated contact.

Jogging uses the bounded backend control/event channel, never generated G-code or `ExecutionItem`. Continuous jogs require renewal of a stable token before a fixed-tick dead-man lease expires; expiry and UI release request a constrained stop. Axis, coupled-joint-group, and individual-joint targets are mutually exclusive with other motion ownership. `MachineSessionManager` is the sole NRT producer of mock jog controls; the GUI must not write directly to the backend. The backend lease remains authoritative if UI renewal stops.

Program feed hold is backend-owned motion, not a frozen NRT scheduler or servo clock. A hold request begins on-path braking on the next servo tick by retiming the precomputed trajectory, reports `Holding` while moving, and reports `Paused` only after `BackendHeld` establishes zero velocity and acceleration. Resume from a feed hold retains the normal-branch execution cursor and ramps the reference execution rate back to one; it must not reconstruct geometry, reset span progress, or replay events. During an axis-space triggered probe approach, feed hold uses the executor's constrained-stop machinery while retaining the active `TriggeredMove`, target, and input transition; it must not report probe completion or select the probe branch. Continue sampling the probe input while feed-hold braking: a detected transition latches the servo-sampled trigger state, supersedes the feed hold, and completes the probe through its ordinary constrained-stop result. If no transition occurs, Resume regenerates the remaining approach from the held zero-PVA state. Retiming can cross a verified moving seam onto either resident route. The ordinary-plan retimer constrains acceleration at the advanced reference position and uses the requested tangential braking/acceleration jerk to shape the scalar rate profile. Executed per-axis and aggregate jerk remain diagnostic; feed hold does not establish or enforce a full coupled jerk guarantee.

Session Stop is a controlled, non-resumable operation stop, not an immediate
Simulation reset. Moving program and triggered motion must brake through the
backend and report `Holding` until `BackendHeld` establishes rest; jogging and
homing use their corresponding constrained axis- or joint-space stop. Only
after reaching rest may the session discard the active execution epoch,
unpublished geometry, and queued commands. Resume must reject that abandoned
epoch. Reconcile the interpreter's canonical position to the backend's
stationary position before another operation begins. If Stop arrives at an
already-held zero-PVA boundary, it may abandon the operation without requesting
new motion. Stop does not power off the session or discard homing, parameters,
or the live tool table.

`MockTrajectoryDiagnostics` and executed-servo jerk samples are mock-only. They record states actually calculated at the configured servo period and must not be reconstructed by the GUI or added to `MotionBackend`. Keep the executed time-domain jerk diagnostic distinct from the prepared cluster's full geometric jerk coefficient and from normal sharpness. Accelerated mock playback coordinates scheduler batches with NRT planning, publication, and presentation bookkeeping so the simulated clock cannot manufacture a queue-starvation stop while its sole producer is actively refilling the bounded horizon.

## Preview and presentation

Preview is geometry-only: it performs no trajectory timing or emitted-polynomial proof. It renders immutable `PreparedPreviewScene` data and must not reconstruct motion from `MachineCommand`. The background visibility thread performs CPU tessellation/culling and publishes complete replacement batches; only the render thread performs OpenGL calls and GPU uploads.

`PresentationTracker` is the NRT authority for timed-execution presentation. It owns chunk/marker command activation, active tool/tool-offset/WCS/modal and spindle presentation, block completion and compact completed-line flags, and chunk/span diagnostic associations. `MachineSessionManager` overlays the Simulation session's tracker state into `SimulationSnapshot`; do not move this bookkeeping back into backend orchestration.

Presentation state is command-boundary data outside the RT contract. Timed Simulation applies tool, tool offset, WCS, modal state, and active-block state only when the backend reports the owning execution marker, not when interpretation reads ahead or merely publishes a packet. Prepared activation stations must remain ordered through slicing and rolling splits; cluster source commands activate progressively at their producer-associated curve distances rather than being collected at the cluster beginning. Keep UI/lifecycle bookkeeping and command-to-packet searches out of the planner hot path. Preserve nested block lifecycle semantics and compact completed-line flags in UI snapshots.

Keep canonical toolpath geometry separate from physical tool display. MCS remains available independently of WCS presentation; when no tool is loaded, represent the machine position directly rather than inventing tool geometry.

## Change discipline

- Preserve unrelated user changes in a dirty worktree.
- Prefer current code and regression tests over historical Markdown notes.
- Add focused regressions for changed interpretation, geometry, streaming, planning, synchronization, or backend behavior.
- Preserve exact endpoint and activation ownership across commands, slices, packets, barriers, and runs.
- Never weaken a bounded-capacity or safety proof to make a failing path execute.
