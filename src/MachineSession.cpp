#include "machine/MachineSession.h"

#include <cmath>
#include <stdexcept>

#include "memory/ParameterStore.h"

namespace ngc {
    SessionCommandQueue::SessionCommandQueue(const std::size_t capacity) : m_capacity(capacity) {
        if (capacity == 0) {
            throw std::invalid_argument("session command queue capacity must be positive");
        }
    }

    bool SessionCommandQueue::tryPush(SessionCommand command) {
        std::scoped_lock lock(m_mutex);
        if (m_commands.size() >= m_capacity) {
            return false;
        }

        m_commands.push_back(std::move(command));

        return true;
    }

    std::optional<SessionCommand> SessionCommandQueue::tryPop() {
        std::scoped_lock lock(m_mutex);
        if (m_commands.empty()) {
            return std::nullopt;
        }

        auto command = std::move(m_commands.front());
        m_commands.pop_front();

        return command;
    }

    void SessionCommandQueue::clear() noexcept {
        std::scoped_lock lock(m_mutex);
        m_commands.clear();
    }

    bool SessionCommandQueue::empty() const noexcept {
        std::scoped_lock lock(m_mutex);
        return m_commands.empty();
    }

    std::size_t SessionCommandQueue::size() const noexcept {
        std::scoped_lock lock(m_mutex);
        return m_commands.size();
    }

    std::size_t SessionCommandQueue::capacity() const noexcept {
        return m_capacity;
    }

    ExecutionCoordinator::ExecutionCoordinator(const std::size_t commandCapacity)
        : m_commands(commandCapacity) { }

    bool ExecutionCoordinator::beginPowerOn() noexcept {
        auto expected = MachinePowerState::Off;
        if (!m_powerState.compare_exchange_strong(expected, MachinePowerState::Starting)) {
            return false;
        }

        m_activity.store(MachineActivity::Idle);

        return true;
    }

    void ExecutionCoordinator::completePowerOn() noexcept {
        if (m_powerState.load() == MachinePowerState::Starting) {
            m_powerState.store(MachinePowerState::On);
        }
    }

    bool ExecutionCoordinator::beginPowerOff() noexcept {
        if (m_powerState.load() != MachinePowerState::On
            || m_activity.load() != MachineActivity::Idle
            || !m_commands.empty()) {
            return false;
        }

        m_powerState.store(MachinePowerState::Stopping);

        return true;
    }

    void ExecutionCoordinator::completePowerOff() noexcept {
        if (m_powerState.load() == MachinePowerState::Stopping) {
            m_powerState.store(MachinePowerState::Off);
        }
    }

    bool ExecutionCoordinator::powerOn() noexcept {
        if (!beginPowerOn()) {
            return false;
        }

        completePowerOn();

        return true;
    }

    bool ExecutionCoordinator::powerOff() noexcept {
        if (m_powerState.load() == MachinePowerState::Off) {
            return true;
        }
        if (!beginPowerOff()) {
            return false;
        }

        completePowerOff();

        return true;
    }

    bool ExecutionCoordinator::beginActivity(const MachineActivity activity) noexcept {
        if (m_powerState.load() != MachinePowerState::On) {
            return false;
        }
        if (activity == MachineActivity::Idle || activity == MachineActivity::Faulted
            || activity == MachineActivity::Stopping
            || activity == MachineActivity::Unavailable) {
            return false;
        }

        auto expected = MachineActivity::Idle;
        if (!m_activity.compare_exchange_strong(expected, activity)) {
            return false;
        }

        return true;
    }

    void ExecutionCoordinator::finishActivity() noexcept {
        if (m_powerState.load() == MachinePowerState::On) {
            m_activity.store(MachineActivity::Idle);
        }
    }

    void ExecutionCoordinator::fault() noexcept {
        if (m_powerState.load() == MachinePowerState::Unavailable) {
            return;
        }

        m_powerState.store(MachinePowerState::Faulted);
        m_activity.store(MachineActivity::Faulted);
    }

    void ExecutionCoordinator::unavailable() noexcept {
        m_commands.clear();
        m_powerState.store(MachinePowerState::Unavailable);
        m_activity.store(MachineActivity::Unavailable);
    }

    bool ExecutionCoordinator::resetFaultToOff() noexcept {
        auto expected = MachinePowerState::Faulted;
        if (!m_powerState.compare_exchange_strong(
                expected, MachinePowerState::Off)) {
            return false;
        }
        m_activity.store(MachineActivity::Idle);

        return true;
    }

    MachinePowerState ExecutionCoordinator::powerState() const noexcept {
        return m_powerState.load();
    }

    MachineActivity ExecutionCoordinator::activity() const noexcept {
        return m_activity.load();
    }

    MachineSession::MachineSession(const Machine::Unit unit, const InterpretationMode mode,
                                   BackendRuntime &runtime, const TrajectoryLimits &limits,
                                   GeometryStreamPolicy geometryPolicy)
        : m_unit(unit),
          m_interpreter(unit, mode),
          m_geometryPolicy(std::move(geometryPolicy)),
          m_runtime(runtime),
          m_backend(runtime.endpoint()),
          m_executorDemand(m_backend),
          m_backendLifecycle(runtime, m_executorDemand),
          m_driver(m_backend, m_executorDemand, m_geometryForward,
                   m_geometryFeedback, m_geometryCancelled, limits),
          m_programExecution(m_executorDemand, m_driver,
                             m_coordinator.commands()),
          m_limits(limits) { }

    MachineSession::~MachineSession() {
        (void)finishExecutionEpoch(ExecutionEpochOutcome::Abandoned);
        m_coordinator.commands().clear();
        m_coordinator.finishActivity();
        (void)powerOff();
    }

    bool MachineSession::powerOn() noexcept {
        if (!m_coordinator.beginPowerOn()) {
            return false;
        }

        if (!m_backendLifecycle.startAndEnable(m_nextEpoch)) {
            m_coordinator.unavailable();

            return false;
        }

        m_coordinator.completePowerOn();

        return true;
    }

    bool MachineSession::powerOff() noexcept {
        if (executionEpochActive()) {
            return false;
        }
        if (m_coordinator.powerState() == MachinePowerState::Off) {
            return true;
        }
        if (!m_coordinator.beginPowerOff()) {
            return false;
        }

        if (!m_backendLifecycle.disableAndStop()) {
            m_coordinator.unavailable();

            return false;
        }

        m_coordinator.completePowerOff();

        return true;
    }

    void MachineSession::fault() noexcept {
        m_coordinator.commands().clear();
        m_coordinator.fault();
    }

    void MachineSession::unavailable() noexcept {
        m_coordinator.unavailable();
    }

    std::expected<void, std::string> MachineSession::resetBackendFault() {
        if (m_coordinator.powerState() != MachinePowerState::Faulted) {
            return std::unexpected("the session is not backend faulted");
        }
        if (executionEpochActive() || servicedMotionOwned()) {
            return std::unexpected(
                "the faulted operation has not finished shutting down");
        }
        const auto recovered = m_backendLifecycle.resetFaultAndStop();
        if (!recovered) {
            if (recovered.error().unavailable) {
                m_coordinator.unavailable();
            }

            return std::unexpected(recovered.error().message);
        }
        if (auto reset = resetInterpreterAfterBackendRecovery(*recovered); !reset) {
            return reset;
        }
        if (!m_coordinator.resetFaultToOff()) {
            return std::unexpected(
                "the session left its faulted state during reset");
        }

        return {};
    }

    std::expected<void, std::string>
    MachineSession::resetEmergencyStop(
        const std::optional<EmergencyStopSource> sourceToRelease) {
        if (m_coordinator.powerState() != MachinePowerState::Faulted) {
            return std::unexpected("the session is not backend faulted");
        }
        if (executionEpochActive() || servicedMotionOwned()) {
            return std::unexpected(
                "the faulted operation has not finished shutting down");
        }
        const auto recovered = m_backendLifecycle.resetEmergencyStopAndStop(
            sourceToRelease);
        if (!recovered) {
            if (recovered.error().unavailable) {
                m_coordinator.unavailable();
            }

            return std::unexpected(recovered.error().message);
        }
        if (auto reset = resetInterpreterAfterBackendRecovery(*recovered); !reset) {
            return reset;
        }
        if (!m_coordinator.resetFaultToOff()) {
            return std::unexpected(
                "the session left its faulted state during reset");
        }

        return {};
    }

    std::expected<void, std::string>
    MachineSession::resetInterpreterAfterBackendRecovery(
        const ExecutionSnapshot &backend) {
        if (backend.state != BackendState::Disabled
            || backend.faultCode != 0) {
            return std::unexpected(
                "the recovered backend did not publish a stationary disabled state");
        }

        try {
            m_interpreter.machine().resetAfterProgramAbort(
                backend.commanded.position);
            m_presentationTracker.reset(captureMachinePresentation(
                m_interpreter.machine()));
        } catch (const std::exception &error) {
            return std::unexpected(
                std::format("failed to reset interpreter recovery state: {}",
                            error.what()));
        }

        return {};
    }

    bool MachineSession::queueProgram(StartProgram start) {
        if (start.programs.empty()
            || (start.activity != MachineActivity::Program
                && start.activity != MachineActivity::Mdi)
            || programMotionRequiresHoming()) {
            return false;
        }
        if (!m_coordinator.beginActivity(start.activity)) {
            return false;
        }
        if (!m_coordinator.commands().tryPush(std::move(start))) {
            m_coordinator.finishActivity();

            return false;
        }

        return true;
    }

    bool MachineSession::queueHoming() {
        if (!homingAvailable() || !m_coordinator.beginActivity(MachineActivity::Homing)) {
            return false;
        }
        if (!m_coordinator.commands().tryPush(StartHoming {})) {
            m_coordinator.finishActivity();

            return false;
        }
        m_homedJoints = 0;

        return true;
    }

    bool MachineSession::queueJog(ControlRequest request) {
        const auto startsJog = std::holds_alternative<StartContinuousJogRequest>(request)
            || std::holds_alternative<StartIncrementalJogRequest>(request);
        if (!startsJog || !m_joggingController
            || !m_coordinator.beginActivity(MachineActivity::Jogging)) {
            return false;
        }
        if (!m_coordinator.commands().tryPush(StartJog { std::move(request) })) {
            m_coordinator.finishActivity();

            return false;
        }

        return true;
    }

    std::expected<std::optional<DispatchedSessionOperation>, std::string>
    MachineSession::dispatchNextOperation() {
        while (auto command = m_coordinator.commands().tryPop()) {
            if (auto *start = std::get_if<StartProgram>(&*command)) {
                if (m_coordinator.activity() != start->activity) {
                    m_coordinator.finishActivity();

                    return std::unexpected(
                        "queued program activity does not own the machine session");
                }

                return DispatchedSessionOperation { std::move(*start) };
            }
            if (auto *mdi = std::get_if<ExecuteMdi>(&*command)) {
                if (m_coordinator.activity() != MachineActivity::Mdi) {
                    m_coordinator.finishActivity();

                    return std::unexpected(
                        "queued MDI activity does not own the machine session");
                }

                return DispatchedSessionOperation {
                    StartProgram {
                        .programs = {{std::move(mdi->program), std::move(mdi->source)}},
                        .preserveState = true,
                        .activity = MachineActivity::Mdi,
                    },
                };
            }
            if (std::holds_alternative<StartHoming>(*command)) {
                if (m_coordinator.activity() != MachineActivity::Homing) {
                    m_coordinator.finishActivity();

                    return std::unexpected(
                        "queued homing activity does not own the machine session");
                }

                return DispatchedSessionOperation { StartHoming {} };
            }
            if (auto *jog = std::get_if<StartJog>(&*command)) {
                if (m_coordinator.activity() != MachineActivity::Jogging) {
                    m_coordinator.finishActivity();

                    return std::unexpected(
                        "queued jogging activity does not own the machine session");
                }

                return DispatchedSessionOperation { StartJog { std::move(jog->request) } };
            }
            if (std::holds_alternative<Stop>(*command)) {
                m_coordinator.finishActivity();

                return DispatchedSessionOperation { Stop {} };
            }
        }

        return std::optional<DispatchedSessionOperation> {};
    }

    ProgramOperationUpdate MachineSession::programOperationUpdate() const {
        ProgramOperationUpdate result;
        result.stoppedPosition = m_programExecution.stoppedPosition();
        const auto controlState = m_programExecution.state();
        if (controlState == ProgramExecutionState::Error) {
            result.state = ProgramOperationState::Error;
            result.error = m_programExecution.error().value_or(
                "machine-session program execution failed");
        } else if (controlState == ProgramExecutionState::StopComplete) {
            result.state = ProgramOperationState::StopComplete;
        } else if (controlState == ProgramExecutionState::Completed) {
            result.state = ProgramOperationState::Completed;
        } else if (controlState == ProgramExecutionState::Paused) {
            result.state = ProgramOperationState::Paused;
        } else if (controlState == ProgramExecutionState::Holding) {
            result.state = ProgramOperationState::Holding;
        }

        return result;
    }

    std::expected<GeometryEpoch, std::string> MachineSession::beginExecutionEpoch(
        StartProgram start, const position_t &startingPosition) {
        if (executionEpochActive()) {
            return std::unexpected("a program or MDI execution epoch is already active");
        }
        if (m_coordinator.powerState() != MachinePowerState::On) {
            return std::unexpected("the machine session is not powered on");
        }
        if (m_coordinator.activity() == MachineActivity::Idle
            && !m_coordinator.beginActivity(start.activity)) {
            return std::unexpected("the machine session rejected the requested activity");
        }
        if (m_coordinator.activity() != start.activity) {
            return std::unexpected("another machine-session activity owns motion");
        }

        m_interpreter.setPrograms(start.programs);
        m_interpreter.compile([](const auto &callback) { callback(); });
        if (start.preserveState) {
            m_interpreter.beginContinuation(startingPosition);
        } else {
            m_interpreter.begin(startingPosition);
        }

        m_geometryCancelled.store(false, std::memory_order_release);
        m_driver.setLimits(m_limits);
        const auto epoch = nextEpoch();
        if (!m_driver.begin(epoch, startingPosition)) {
            m_interpreter.reportError(
                "trajectory driver failed to initialize its backend control channels");
            m_interpreter.stop();
            m_coordinator.finishActivity();

            return std::unexpected("motion backend control channel is full");
        }
        m_programExecution.begin(epoch);

        m_geometryProducer = std::make_unique<GeometryStreamProducer>(
            m_interpreter, m_geometryForward, m_geometryFeedback, m_geometryCancelled,
            m_geometryPolicy);
        m_geometryThread = std::thread([this, epoch] {
            (void)m_geometryProducer->run(epoch);
        });

        return epoch;
    }

    ExecutionEpochFinish MachineSession::finishExecutionEpoch(const ExecutionEpochOutcome outcome) {
        m_geometryCancelled.store(true, std::memory_order_release);
        m_interpreter.requestStop();
        m_geometryForward.notifyAll();
        m_geometryFeedback.notifyAll();
        if (m_geometryThread.joinable()) {
            m_geometryThread.join();
        }

        // Interpreter status and canonical pose are producer-owned until join.
        if (const auto &cause = m_driver.protectedFailure()) {
            auto &messages = m_interpreter.statusMessages();
            if (messages.empty() || messages.back().kind != InterpreterStatusKind::Error || messages.back().text != *cause) {
                messages.push_back({InterpreterStatusKind::Error, *cause});
            }
        }
        if (m_driver.windowEnabled() || m_driver.protectedFailure()) {
            if (const auto position = m_programExecution.stoppedPosition()) {
                m_interpreter.machine().synchronizePosition(*position);
            }
        }

        ExecutionEpochFinish result;
        if (m_geometryProducer) {
            result.diagnostics = m_geometryProducer->diagnostics();
        }
        m_geometryProducer.reset();
        m_programExecution.finish();
        PreparedForwardMessage forward;
        while (m_geometryForward.tryPop(forward)) { }
        PreparedFeedbackMessage feedback;
        while (m_geometryFeedback.tryPop(feedback)) { }
        if (m_coordinator.activity() == MachineActivity::Program
            || m_coordinator.activity() == MachineActivity::Mdi) {
            m_coordinator.finishActivity();
        }

        if (outcome != ExecutionEpochOutcome::Abandoned) {
            if (auto persisted = persistToolTableAtBoundary(); !persisted) {
                result.persistenceError = persisted.error();
            }
        }
        if (outcome == ExecutionEpochOutcome::Completed) {
            if (auto persisted = persistParametersAtBoundary();
                !persisted && !result.persistenceError) {
                result.persistenceError = persisted.error();
            }
        }

        return result;
    }

    bool MachineSession::controllerDataMutable() const noexcept {
        return !executionEpochActive()
            && m_coordinator.activity() == MachineActivity::Idle
            && m_coordinator.commands().empty();
    }

    std::expected<MachineSessionCheckpoint, std::string> MachineSession::checkpoint(
        const StationaryBackendState &backend) const {
        if (m_coordinator.powerState() != MachinePowerState::On) {
            return std::unexpected(
                "a machine-session checkpoint requires a powered session");
        }
        if (!controllerDataMutable()) {
            return std::unexpected(
                "a machine-session checkpoint requires an idle session");
        }

        const auto finitePosition = [](const position_t &value) {
            return std::isfinite(value.x) && std::isfinite(value.y)
                && std::isfinite(value.z) && std::isfinite(value.a)
                && std::isfinite(value.b) && std::isfinite(value.c);
        };
        const auto stationary = [&](const MotionState &state) {
            return finitePosition(state.position) && finitePosition(state.velocity)
                && finitePosition(state.acceleration)
                && state.velocity.length() <= 1e-9
                && state.acceleration.length() <= 1e-9;
        };
        if (!stationary(backend.commanded) || !stationary(backend.feedback)
            || (backend.commanded.position - backend.feedback.position).length() > 1e-9) {
            return std::unexpected(
                "a machine-session checkpoint requires matching stationary axis state");
        }
        for (JointId joint = 0; joint < MAX_JOINTS; ++joint) {
            const auto commandedPosition = backend.commandedJoints.position[joint];
            const auto feedbackPosition = backend.feedbackJoints.position[joint];
            if (!std::isfinite(commandedPosition) || !std::isfinite(feedbackPosition)
                || !std::isfinite(backend.commandedJoints.velocity[joint])
                || !std::isfinite(backend.commandedJoints.acceleration[joint])
                || !std::isfinite(backend.feedbackJoints.velocity[joint])
                || !std::isfinite(backend.feedbackJoints.acceleration[joint])
                || std::abs(backend.commandedJoints.velocity[joint]) > 1e-9
                || std::abs(backend.commandedJoints.acceleration[joint]) > 1e-9
                || std::abs(backend.feedbackJoints.velocity[joint]) > 1e-9
                || std::abs(backend.feedbackJoints.acceleration[joint]) > 1e-9
                || std::abs(commandedPosition - feedbackPosition) > 1e-9) {
                return std::unexpected(
                    "a machine-session checkpoint requires matching stationary joint state");
            }
        }

        auto controller = m_interpreter.machine().checkpoint();
        if ((controller.position - backend.commanded.position).length() > 1e-9) {
            return std::unexpected(
                "machine-session checkpoint canonical and backend positions disagree");
        }

        return MachineSessionCheckpoint {
            .controller = std::move(controller),
            .backend = backend,
            .homedJoints = m_homedJoints,
            .presentation = m_presentationTracker.snapshot(),
        };
    }

    std::expected<void, std::string> MachineSession::restoreCheckpoint(
        const MachineSessionCheckpoint &checkpoint) {
        if (m_coordinator.powerState() != MachinePowerState::Off
            || !controllerDataMutable()) {
            return std::unexpected(
                "checkpoint import requires a powered-off idle machine session");
        }
        if (const auto valid =
                m_interpreter.machine().validateCheckpoint(checkpoint.controller);
            !valid) {
            return valid;
        }
        Machine staged(m_unit);
        if (const auto restored = staged.restoreCheckpoint(checkpoint.controller);
            !restored) {
            return restored;
        }
        if (m_parameterStorePath) {
            if (const auto saved = ngc::savePersistentParameters(
                    *m_parameterStorePath, m_unit, staged.memory());
                !saved) {
                return std::unexpected(saved.error());
            }
        }
        if (m_toolTableStorePath) {
            if (const auto saved =
                    checkpoint.controller.toolTable.save(*m_toolTableStorePath);
                !saved) {
                return std::unexpected(saved.error());
            }
        }
        if (!m_runtime.restoreStationaryState(checkpoint.backend)) {
            return std::unexpected(
                "the backend runtime rejected stationary checkpoint state");
        }

        m_interpreter.stop();
        if (const auto restored =
                m_interpreter.machine().restoreCheckpoint(checkpoint.controller);
            !restored) {
            PANIC("validated machine-session checkpoint failed during live import");
        }
        m_homedJoints = checkpoint.homedJoints;
        m_presentationTracker.restoreStationarySnapshot(checkpoint.presentation);
        m_observedToolTable = checkpoint.controller.toolTable;
        m_toolTableInitialized = true;
        ++m_toolTableRevision;

        return {};
    }

    bool MachineSession::setToolTable(const ToolTable &tools) {
        if (!controllerDataMutable()) {
            return false;
        }

        m_interpreter.machine().toolTable() = tools;
        m_observedToolTable = tools;
        m_toolTableInitialized = true;
        ++m_toolTableRevision;

        return true;
    }

    bool MachineSession::toolTableInitialized() const noexcept {
        return m_toolTableInitialized;
    }

    ToolTable MachineSession::toolTable() const {
        return m_interpreter.machine().toolTable();
    }

    std::pair<ToolTable, std::uint64_t> MachineSession::toolTableSnapshot() const {
        return {m_interpreter.machine().toolTable(), m_toolTableRevision};
    }

    ParameterSnapshot MachineSession::parameterSnapshot() const {
        ParameterSnapshot result;
        result.reserve(gVars.size());
        for (const auto &[var, _name, _address, _flags, _value] : gVars) {
            result.insert_or_assign(var, m_interpreter.machine().memory().read(var));
        }

        return result;
    }

    std::expected<void, std::string> MachineSession::setToolTableStorePath(
        const std::filesystem::path &path) {
        if (!controllerDataMutable()) {
            return std::unexpected(
                "cannot configure the tool-table store while motion owns the machine");
        }
        m_toolTableStorePath = path;

        return {};
    }

    std::expected<void, std::string> MachineSession::saveToolTable(
        const std::filesystem::path &path) const {
        if (!controllerDataMutable()) {
            return std::unexpected("cannot save the tool table while motion owns the machine");
        }

        return m_interpreter.machine().toolTable().save(path);
    }

    std::expected<void, std::string> MachineSession::setPersistentParameterStorePath(
        const std::filesystem::path &path) {
        if (!controllerDataMutable()) {
            return std::unexpected(
                "cannot configure persistent parameters while motion owns the machine");
        }
        m_parameterStorePath = path;

        return {};
    }

    std::expected<void, std::string> MachineSession::loadPersistentParameters(
        const std::filesystem::path &path) {
        if (!controllerDataMutable()) {
            return std::unexpected(
                "cannot load persistent parameters while motion owns the machine");
        }

        auto loaded = ngc::loadPersistentParameters(
            path, m_unit, m_interpreter.machine().memory());
        if (loaded) {
            m_parameterStorePath = path;
            m_interpreter.machine().beginProgramRun();
        }

        return loaded;
    }

    std::expected<void, std::string> MachineSession::savePersistentParameters(
        const std::filesystem::path &path) const {
        if (!controllerDataMutable()) {
            return std::unexpected(
                "cannot save persistent parameters while motion owns the machine");
        }

        return ngc::savePersistentParameters(
            path, m_unit, m_interpreter.machine().memory());
    }

    std::expected<void, std::string> MachineSession::persistParametersAtBoundary() const {
        if (!m_parameterStorePath) {
            return {};
        }

        return ngc::savePersistentParameters(
            *m_parameterStorePath, m_unit, m_interpreter.machine().memory());
    }

    std::expected<void, std::string> MachineSession::persistToolTableAtBoundary() {
        const auto &updated = m_interpreter.machine().toolTable();
        if (m_toolTableInitialized && updated == m_observedToolTable) {
            return {};
        }

        m_observedToolTable = updated;
        m_toolTableInitialized = true;
        ++m_toolTableRevision;
        if (!m_toolTableStorePath) {
            return {};
        }

        return updated.save(*m_toolTableStorePath);
    }

    void MachineSession::configureHoming(std::vector<AxisConfiguration> axes,
                                         std::vector<JointConfiguration> joints,
                                         HomingConfiguration homing) {
        m_configuredJoints = 0;
        for (const auto &joint : joints) {
            m_configuredJoints |= JointMask {1} << joint.id;
        }
        m_requireHomingBeforeMotion = homing.requireBeforeMotion;
        m_homingController = std::make_unique<HomingController>(
            std::move(axes), std::move(joints), std::move(homing), m_backend,
            m_executorDemand);
    }

    void MachineSession::configureJogging(std::vector<AxisConfiguration> axes,
                                          std::vector<JointConfiguration> joints) {
        m_joggingController = std::make_unique<JoggingController>(
            std::move(axes), std::move(joints), m_backend,
            m_executorDemand);
    }

    bool MachineSession::homingAvailable() const noexcept {
        return m_homingController && m_homingController->available();
    }

    std::expected<HomingResult, std::string> MachineSession::runHoming(
        const position_t &startingPosition) {
        if (!m_homingController) {
            return std::unexpected("homing is not configured");
        }
        if (m_coordinator.activity() != MachineActivity::Homing) {
            return std::unexpected("homing does not own the machine session");
        }

        {
            std::scoped_lock lock(m_serviceObservationMutex);
            m_homingObservation = HomingObservation {
                .machinePosition = startingPosition,
            };
            m_joggingObservation.reset();
        }
        bool stopRequested = false;
        const HomingRuntimeCallbacks callbacks {
            .stopRequested = [&] {
                while (const auto command = m_coordinator.commands().tryPop()) {
                    if (std::holds_alternative<Stop>(*command)) {
                        stopRequested = true;
                    }
                }

                return stopRequested;
            },
            .prepareTriggeredMove = [&](const TriggeredJointMove &move) {
                return m_runtime.prepareTriggeredJointMove(move);
            },
            .serviceImmediate = [&] {
                m_runtime.serviceImmediate();
            },
            .advanceServiceMotionPeriod = [&] {
                return m_runtime.advanceServiceMotionPeriod();
            },
            .waitForServiceMotion = [&] {
                m_runtime.waitForServiceMotion();
            },
            .stopRuntime = [&] {
                return m_runtime.stop();
            },
            .faultSession = [&] {
                fault();
            },
            .unavailableSession = [&] {
                unavailable();
            },
            .observe = [&](const HomingObservation &observation) {
                std::scoped_lock lock(m_serviceObservationMutex);
                m_homingObservation = observation;
            },
        };
        m_servicedMotionOwned.store(true);
        const auto homing = m_homingController->run(nextEpoch(), startingPosition, callbacks);
        m_servicedMotionOwned.store(false);
        if (!homing) {
            if (const auto observation = homingObservation()) {
                m_interpreter.machine().synchronizePosition(
                    observation->machinePosition);
            }
            if (m_coordinator.powerState() != MachinePowerState::Unavailable) {
                m_coordinator.fault();
            }

            return homing;
        }

        m_interpreter.machine().synchronizePosition(homing->observation.machinePosition);
        if (homing->outcome == HomingOutcome::Completed) {
            m_homedJoints = homing->homedJoints;
        }
        m_coordinator.finishActivity();

        return homing;
    }

    std::optional<HomingObservation> MachineSession::homingObservation() const {
        std::scoped_lock lock(m_serviceObservationMutex);

        return m_homingObservation;
    }

    JointMask MachineSession::homedJoints() const noexcept {
        return m_homedJoints;
    }

    bool MachineSession::programMotionRequiresHoming() const noexcept {
        return m_requireHomingBeforeMotion
            && (m_homedJoints & m_configuredJoints) != m_configuredJoints;
    }

    std::expected<JoggingResult, std::string> MachineSession::runJogging(
        const position_t &startingPosition, const ControlRequest &firstRequest) {
        if (!m_joggingController) {
            return std::unexpected("jogging is not configured");
        }
        if (m_coordinator.activity() != MachineActivity::Jogging) {
            return std::unexpected("jogging does not own the machine session");
        }

        {
            std::scoped_lock lock(m_serviceObservationMutex);
            m_joggingObservation = JoggingObservation {
                .machinePosition = startingPosition,
            };
            m_homingObservation.reset();
        }
        bool sessionStopRequested = false;
        const auto nextControl = [&]() -> std::optional<ControlRequest> {
            while (const auto command = m_coordinator.commands().tryPop()) {
                if (const auto *renew = std::get_if<RenewJog>(&*command)) {
                    return RenewJogLeaseRequest {renew->request, renew->jog};
                }
                if (const auto *update = std::get_if<SetJogVelocity>(&*command)) {
                    return update->request;
                }
                if (const auto *stop = std::get_if<StopJog>(&*command)) {
                    return StopJogRequest {stop->request, stop->jog};
                }
                if (std::holds_alternative<Stop>(*command)) {
                    sessionStopRequested = true;
                }
            }

            return std::nullopt;
        };
        const JoggingRuntimeCallbacks callbacks {
            .shutdownRequested = [&] {
                return sessionStopRequested;
            },
            .serviceImmediate = [&] {
                m_runtime.serviceImmediate();
            },
            .advanceServiceMotionPeriod = [&] {
                return m_runtime.advanceServiceMotionPeriod();
            },
            .waitForServiceMotion = [&] {
                m_runtime.waitForServiceMotion();
            },
            .stopRuntime = [&] {
                return m_runtime.stop();
            },
            .faultSession = [&] {
                fault();
            },
            .unavailableSession = [&] {
                unavailable();
            },
            .observe = [&](const JoggingObservation &observation) {
                std::scoped_lock lock(m_serviceObservationMutex);
                m_joggingObservation = observation;
            },
        };
        m_servicedMotionOwned.store(true);
        const auto result = m_joggingController->run(
            nextEpoch(), startingPosition, firstRequest, nextControl, callbacks);
        m_servicedMotionOwned.store(false);
        if (result) {
            m_interpreter.machine().synchronizePosition(result->observation.machinePosition);
        } else if (const auto observation = joggingObservation()) {
            m_interpreter.machine().synchronizePosition(
                observation->machinePosition);
        }
        m_coordinator.finishActivity();

        return result;
    }

    std::optional<JoggingObservation> MachineSession::joggingObservation() const {
        std::scoped_lock lock(m_serviceObservationMutex);

        return m_joggingObservation;
    }

    bool MachineSession::servicedMotionOwned() const noexcept {
        return m_servicedMotionOwned.load();
    }

    void MachineSession::requestGeometryStop() {
        m_interpreter.requestStop();
        m_geometryForward.notifyAll();
        m_geometryFeedback.notifyAll();
    }

    bool MachineSession::executionEpochActive() const noexcept {
        return m_geometryProducer != nullptr || m_geometryThread.joinable();
    }

    GeometryEpoch MachineSession::nextEpoch() noexcept {
        return m_nextEpoch++;
    }

    bool MachineSession::applyProgramPresentationUpdate() {
        auto presentation = m_driver.takePresentationUpdate();
        if (!presentation) {
            return false;
        }
        m_presentationTracker.setActivePresentation(*presentation);

        return true;
    }

    void MachineSession::completeProgramPresentation() {
        m_presentationTracker.completeDeferredBlocks();
    }
}
