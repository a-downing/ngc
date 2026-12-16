#include "machine/ProgramExecutionController.h"

#include <cmath>
#include <format>
#include <utility>

#include "machine/MachineSession.h"
#include "machine/PreparedTrajectoryExecutionDriver.h"

namespace ngc {
    ProgramExecutionController::ProgramExecutionController(
        ExecutorDemandController &demand, PreparedTrajectoryExecutionDriver &driver,
        SessionCommandQueue &commands)
        : m_demand(demand), m_driver(driver), m_commands(commands) { }

    void ProgramExecutionController::begin(const EpochId epoch) {
        std::scoped_lock lock(m_mutex);
        m_state = ProgramExecutionState::Running;
        m_epoch = epoch;
        m_stopRequested = false;
        clearPause();
        m_stoppedPosition.reset();
        m_error.reset();
    }

    void ProgramExecutionController::service(
        const ExecutionSnapshot &snapshot, const bool shutdownRequested) {
        std::scoped_lock lock(m_mutex);
        if (!activeUnlocked()) {
            return;
        }

        if (snapshot.state == BackendState::Faulted) {
            m_error = m_error.value_or(std::format("motion backend fault {}", snapshot.faultCode));
            m_state = ProgramExecutionState::Error;

            return;
        }

        if (snapshot.acknowledgedDemandGeneration
                == m_demand.lastGeneration()
            && !snapshot.demandAccepted) {
            fail(std::format(
                "motion backend rejected executor demand generation {} mode {} epoch {} while backend state {} epoch {} active chunk {} joints {} velocity {} acceleration {}",
                m_demand.lastGeneration(),
                static_cast<int>(m_demand.mode()), m_demand.epoch(),
                static_cast<int>(snapshot.state), snapshot.epoch,
                snapshot.activeChunk, snapshot.activeJoints,
                snapshot.commanded.velocity.length(),
                snapshot.commanded.acceleration.length()));

            return;
        }

        if (shutdownRequested) {
            requestStop();
        } else if (!m_stopRequested) {
            consumeCommands();
        }
        if (m_stopRequested && m_demand.mode() != ExecutorDemandMode::Stop) {
            if (!m_demand.request(m_epoch, ExecutorDemandMode::Stop)) {
                fail("motion backend demand mailbox rejected stop");
            }

            return;
        }

        if (activeUnlocked()) {
            observeAcknowledgement(snapshot);
            observeDriverStateUnlocked();
        }
    }

    void ProgramExecutionController::observeAcknowledgement(const ExecutionSnapshot &snapshot) {
        // Held alone may predate the most recently published motion.
        if (snapshot.epoch != m_epoch || !snapshot.demandAccepted
            || snapshot.acknowledgedDemandGeneration != m_demand.lastGeneration()
            || snapshot.demandedMode != m_demand.mode()) {
            return;
        }

        if (m_feedResumeInProgress && snapshot.demandedMode == ExecutorDemandMode::Run
            && snapshot.executionRate >= 1.0 - 1e-10
            && std::abs(snapshot.executionRateAcceleration) <= 1e-10) {
            m_feedResumeInProgress = false;
        }

        if (snapshot.state != BackendState::Held || snapshot.activeJoints != 0
            || !(snapshot.commanded.velocity.length() <= 1e-10 && snapshot.commanded.acceleration.length() <= 1e-10)) {
            return;
        }

        if (m_feedHoldInProgress && snapshot.demandedMode == ExecutorDemandMode::FeedHold) {
            m_feedHoldInProgress = false;
            m_feedHoldHeld = true;
            m_state = ProgramExecutionState::Paused;
        } else if (snapshot.queuedExecutionItems == 0) {
            if (m_stopRequested && snapshot.demandedMode == ExecutorDemandMode::Stop) {
                m_stoppedPosition = snapshot.commanded.position;
                m_state = m_error ? ProgramExecutionState::Error : ProgramExecutionState::StopComplete;
            } else if (snapshot.demandedMode == ExecutorDemandMode::Idle && m_driver.state() == PreparedDriverState::Completed) {
                m_state = ProgramExecutionState::Completed;
            }
        }
    }

    void ProgramExecutionController::consumeCommands() {
        while (auto command = m_commands.tryPop()) {
            if (std::holds_alternative<Stop>(*command)) {
                requestStop();
                return;
            }
            if (std::holds_alternative<FeedHold>(*command) && m_state == ProgramExecutionState::Running
                && !m_feedResumeInProgress) {
                if (!m_demand.request(m_epoch, ExecutorDemandMode::FeedHold)) {
                    fail("motion backend demand mailbox rejected feed hold");
                    return;
                }
                m_feedHoldInProgress = true;
                m_state = ProgramExecutionState::Holding;
            } else if (std::holds_alternative<Resume>(*command) && m_state == ProgramExecutionState::Paused) {
                if (m_programPaused && !m_driver.resumeProgram()) {
                    fail("prepared trajectory driver rejected the M0 program resume");
                    return;
                }
                if (m_feedHoldHeld && !m_demand.request(m_epoch, ExecutorDemandMode::Run)) {
                    fail("motion backend demand mailbox rejected feed resume");
                    return;
                }
                m_feedResumeInProgress = m_feedHoldHeld;
                m_programPaused = false;
                m_feedHoldHeld = false;
                m_state = ProgramExecutionState::Running;
            }
        }
    }

    void ProgramExecutionController::clearPause() {
        m_programPaused = false;
        m_feedHoldInProgress = false;
        m_feedHoldHeld = false;
        m_feedResumeInProgress = false;
    }

    void ProgramExecutionController::requestStop() {
        clearPause();
        m_stopRequested = true;
        m_state = ProgramExecutionState::Holding;
    }

    void ProgramExecutionController::observeBackendEvent(const ExecutionEvent &event) {
        std::scoped_lock lock(m_mutex);
        if (!activeUnlocked()) {
            return;
        }

        if (std::holds_alternative<BackendUnavailable>(event)) {
            m_error = "motion backend became unavailable";
            m_state = ProgramExecutionState::Error;

            return;
        }

        if (const auto *move = std::get_if<TriggeredMoveCompleted>(&event);
            move && move->epoch == m_epoch && move->status == TriggeredMoveStatus::Triggered
            && (m_feedHoldInProgress || m_feedHoldHeld)) {
            m_feedHoldInProgress = false;
            m_feedHoldHeld = false;
            m_state = ProgramExecutionState::Running;
            if (!m_demand.request(m_epoch, ExecutorDemandMode::Run)) {
                fail("motion backend rejected continuation after probe contact");
            }
        }
        if (const auto *fault = std::get_if<BackendFault>(&event)) {
            m_error = m_error.value_or(std::format("motion backend fault {}", fault->code));
            m_state = ProgramExecutionState::Error;
        }
    }

    void ProgramExecutionController::observeDriverState() {
        std::scoped_lock lock(m_mutex);

        observeDriverStateUnlocked();
    }

    void ProgramExecutionController::observeDriverStateUnlocked() {
        if (!activeUnlocked()) {
            return;
        }

        const auto state = m_driver.state();
        if (state == PreparedDriverState::Error && m_driver.error()) {
            if (m_driver.failedPosition()) {
                if (!m_stopRequested) {
                    m_stoppedPosition = m_driver.failedPosition();
                    m_error = *m_driver.error();
                    m_state = ProgramExecutionState::Error;
                }
            } else {
                beginFailureStop(*m_driver.error());
            }
        } else if (m_stopRequested) {
            return;
        } else if (state == PreparedDriverState::ProgramPaused) {
            m_programPaused = true;
            m_state = ProgramExecutionState::Paused;
        } else if (state == PreparedDriverState::Completed && m_demand.mode() != ExecutorDemandMode::Idle) {
            // Retirement events and snapshots travel independently. Fence the
            // final observation after retirement, including across IPC.
            if (!m_demand.request(m_epoch, ExecutorDemandMode::Idle)) {
                fail("motion backend rejected the end-of-program idle demand");
            }
        }
    }

    void ProgramExecutionController::finish() {
        std::scoped_lock lock(m_mutex);
        m_state = ProgramExecutionState::Inactive;
        m_stopRequested = false;
        clearPause();
    }

    ProgramExecutionState ProgramExecutionController::state() const {
        std::scoped_lock lock(m_mutex);

        return m_state;
    }

    bool ProgramExecutionController::active() const {
        std::scoped_lock lock(m_mutex);

        return activeUnlocked();
    }

    bool ProgramExecutionController::activeUnlocked() const noexcept {
        return m_state != ProgramExecutionState::Inactive
            && m_state != ProgramExecutionState::Completed
            && m_state != ProgramExecutionState::StopComplete
            && m_state != ProgramExecutionState::Error;
    }

    bool ProgramExecutionController::paused() const {
        std::scoped_lock lock(m_mutex);

        return m_state == ProgramExecutionState::Paused;
    }

    bool ProgramExecutionController::programPaused() const {
        std::scoped_lock lock(m_mutex);

        return m_programPaused;
    }

    bool ProgramExecutionController::feedHoldInProgress() const {
        std::scoped_lock lock(m_mutex);

        return m_feedHoldInProgress;
    }

    bool ProgramExecutionController::feedResumeInProgress() const {
        std::scoped_lock lock(m_mutex);

        return m_feedResumeInProgress;
    }

    bool ProgramExecutionController::stopRequested() const {
        std::scoped_lock lock(m_mutex);

        return m_stopRequested;
    }

    ProgramOperationPresentation ProgramExecutionController::presentation() const {
        std::scoped_lock lock(m_mutex);
        if (m_state == ProgramExecutionState::Error) {
            return ProgramOperationPresentation::Failed;
        }
        if (m_state == ProgramExecutionState::StopComplete) {
            return ProgramOperationPresentation::Stopped;
        }
        if (m_state == ProgramExecutionState::Completed) {
            return ProgramOperationPresentation::Completed;
        }
        if (m_state == ProgramExecutionState::Inactive) {
            return ProgramOperationPresentation::Inactive;
        }
        if (m_stopRequested) {
            return ProgramOperationPresentation::Stopping;
        }
        if (m_programPaused) {
            return ProgramOperationPresentation::ProgramPaused;
        }
        if (m_feedHoldInProgress) {
            return ProgramOperationPresentation::FeedHoldPending;
        }
        if (m_feedResumeInProgress) {
            return ProgramOperationPresentation::Resuming;
        }
        if (m_feedHoldHeld) {
            return ProgramOperationPresentation::Held;
        }

        return ProgramOperationPresentation::Running;
    }

    std::optional<position_t> ProgramExecutionController::stoppedPosition() const {
        std::scoped_lock lock(m_mutex);

        return m_stoppedPosition;
    }

    std::optional<std::string> ProgramExecutionController::error() const {
        std::scoped_lock lock(m_mutex);

        return m_error;
    }

    void ProgramExecutionController::beginFailureStop(std::string error) {
        if (m_error) {
            return;
        }

        m_error = std::move(error);
        requestStop();
    }

    void ProgramExecutionController::fail(std::string error) {
        if (!m_error) {
            m_error = std::move(error);
        }
        m_state = ProgramExecutionState::Error;
    }
}
