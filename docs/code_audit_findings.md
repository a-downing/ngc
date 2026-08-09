# Code audit findings

Audit date: 2026-08-07

## Executive summary

The optional Huanyang spindle path had a defect where a failed serial stop
could be reported as a successful safe stop. Finding 1 records its resolution.
The checked-in configuration continues to disable the spindle pending
commissioning.

The default Simulation backend-fault recovery defect recorded in Finding 2 is
also resolved.

## Finding 1 (resolved): spindle safe-stop false acknowledgment

The audited implementation marked the spindle `SafeStopped` after calling
`SpindleHardware::safeStop()`, without receiving a success result. The
Huanyang implementation ignored the result of its `CONTROL_STOP` transaction,
and `PhysicalExecutorIo` then waited for and accepted that state as safe
output.

Evidence:

- The prior [`SpindleHardware.cpp`](../src/SpindleHardware.cpp) implementation
  called the hardware stop and unconditionally transitioned to `SafeStopped`.
- The prior [`SpindleHardware.h`](../src/include/machine/SpindleHardware.h)
  interface defined `safeStop()` with no success/failure result.
- The prior
  [`HuanyangSpindleHardware.cpp`](../src/physical/HuanyangSpindleHardware.cpp)
  implementation discarded the result of `writeControl(CONTROL_STOP)`.
- [`PhysicalExecutorIo.cpp`](../src/PhysicalExecutorIo.cpp) waited for the
  worker's false safe-stop acknowledgment.
- [`physical_backend.toml`](../physical_backend.toml#L168) currently keeps the
  spindle disabled pending commissioning.

If serial communication fails while the VFD is running, the stop packet may
never reach the VFD while NGC believes the spindle is stopped. This can leave a
running spindle behind an executor fault or shutdown.

Resolution:

- `SpindleHardware::safeStop()` now returns success or failure, and the
  Huanyang implementation returns the checked `CONTROL_STOP` transaction
  result.
- `SpindleWorker` publishes distinct `StopSucceeded` and `StopFailed` terminal
  states through one safe-stop completion path. Failure wakes waiters and
  latches `SPINDLE_SAFE_STOP_FAULT`; only success permits rearming.
- Runtime shutdown returns a checked terminal result after its final
  safe-output operation. `MachineSession` reaches Off only when that result
  contains a fault-free Disabled snapshot; an unverified safe-output operation
  makes the session terminally Unavailable.
- The external executor publishes the checked stop result through the
  versioned IPC region before reporting `PeerStopped` or `PeerStopFailed`.
- The physical-backend test fixture now covers a running spindle whose
  safe-stop operation fails and verifies that it remains running while NGC
  reports `SPINDLE_SAFE_STOP_FAULT` rather than successful completion.

A successful serial transaction confirms that the VFD acknowledged the stop
command; it does not prove physical zero speed or removal of energy. Physical
commissioning still requires the independent STO, contactor, or equivalent
hardware-safe behavior described by the architecture documentation.

## Finding 2 (resolved): Simulation backend faults could not be recovered

When a timed program encounters a backend fault, the manager records a failed
program operation but does not fault the session coordinator:

- [`MachineSessionManager.h`](../src/include/machine/MachineSessionManager.h#L1849)
  handles `ProgramOperationState::Error` without calling the coordinator's
  `fault()` method.
- [`InProcessSimulationRuntime.cpp`](../src/InProcessSimulationRuntime.cpp#L656)
  stops only the persistent scheduler; it retains the same executor core.
- [`ProductionExecutorCore.cpp`](../src/ProductionExecutorCore.cpp#L751)
  refuses all lifecycle-demand convergence while the core is `Faulted`.
- [`MachineSession.cpp`](../src/MachineSession.cpp#L187) reports power-on
  success after publishing the idle demand without verifying that the backend
  left `Faulted`.
- New motion is then rejected by the backend-fault check at
  [`MachineSessionManager.h`](../src/include/machine/MachineSessionManager.h#L591).

The resulting sequence is:

1. A timed program faults the executor.
2. The program ends with an error, but the session coordinator remains `On`.
3. Power Off succeeds because the session appears idle.
4. Power On succeeds even though the persistent executor remains `Faulted`.
5. Start, homing, and jogging remain rejected indefinitely.

The normal recovery path should transition the session to a faulted state and
provide an explicit backend-fault reset that actually resets the retained
executor. Power-on should not report success unless the backend reaches its
requested non-faulted state.

Resolution:

- `BackendLifecycleController` now owns runtime start/stop, lifecycle-demand
  convergence, and backend-fault reset instead of leaving those transitions in
  individual operation paths.
- Timed-program backend faults transition the session coordinator to
  `Faulted`.
- `FaultResetRequest` is an acknowledged ordered control accepted only after
  the executor has consumed persistent disabled demand. It clears the retained
  faulted execution state to `Disabled` while preserving stationary commanded
  and feedback coordinates.
- Backend reset stops the runtime and leaves the session `Off`. The GUI exposes
  Reset for ordinary backend faults as well as emergency-stop faults, and a
  separate On action is required afterward.
- Power On and Power Off now report success only after the backend snapshot
  acknowledges the requested demand and reaches the corresponding held or
  disabled state.
- Emergency-stop recovery uses the same disabled-demand finalization, preventing
  a prior persistent Run demand from re-enabling the executor during reset.
- External executor process loss and unverifiable runtime startup or shutdown
  are not live executor faults. They transition the session to terminal
  `Unavailable`, reject Reset and further power or motion commands, and require
  application/session reconstruction. This preserves the invariant that `Off`
  is reached only after an executor acknowledges Disabled and avoids pretending
  that a dead peer supplied a stationary recovery snapshot.

## Verification

- The Windows build completed successfully.
- Available Windows unit and integration test executables passed.
- `git diff --check` passed.
- Linux-only physical-backend tests could not be executed in this Windows
  environment.
- No source files were modified as part of the audit.

Resolution verification on Linux:

- `ngc_physical_backend_tests` passed.
- `ngc_production_executor_tests` passed.
- `ngc_tests` passed when launched from the repository root.
- `ngc_huanyang_spindle_diagnostic` built successfully.
- `git diff --check` passed.

Finding 2 resolution verification on Linux:

- The complete configured build succeeded, including the application, external
  IPC peer, physical backend, and diagnostic executables.
- All 17 CTest-compatible suites other than the repository-root fixture passed.
- `ngc_tests` passed when launched from the repository root.
- The focused emergency-stop, production-executor, and IPC suites passed again
  after the final lifecycle cleanup.
- `git diff --check` passed.
