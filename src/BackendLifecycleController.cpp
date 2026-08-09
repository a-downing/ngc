#include "machine/BackendLifecycleController.h"

#include <chrono>

namespace ngc {
    BackendLifecycleController::BackendLifecycleController(
        BackendRuntime &runtime, ExecutorDemandController &demand) noexcept
        : m_runtime(runtime), m_backend(runtime.endpoint()), m_demand(demand) { }

    std::expected<void, std::string>
    BackendLifecycleController::startAndEnable(const EpochId epoch) {
        m_backend.discardPendingOutput();
        try {
            m_runtime.start();
            if (!m_demand.request(epoch, ExecutorDemandMode::Idle)) {
                stopAfterFailure();

                return std::unexpected(
                    "motion backend rejected power-on demand");
            }
            if (!waitForDemand(
                    m_demand.lastGeneration(), ExecutorDemandMode::Idle,
                    BackendState::Held)) {
                stopAfterFailure();

                return std::unexpected(
                    "motion backend did not acknowledge power on");
            }
        } catch (...) {
            stopAfterFailure();

            return std::unexpected("motion backend failed to start");
        }

        return {};
    }

    std::expected<void, std::string>
    BackendLifecycleController::disableAndStop() {
        m_backend.discardPendingOutput();
        try {
            if (!m_demand.request(0, ExecutorDemandMode::Disabled)) {
                stopAfterFailure();

                return std::unexpected(
                    "motion backend rejected power-off demand");
            }
            if (!waitForDemand(
                    m_demand.lastGeneration(), ExecutorDemandMode::Disabled,
                    BackendState::Disabled)) {
                stopAfterFailure();

                return std::unexpected(
                    "motion backend did not acknowledge power off");
            }
            const auto stopped = m_runtime.stop();
            if (!stopped || stopped->state != BackendState::Disabled
                || stopped->faultCode != 0) {
                return std::unexpected(
                    "motion backend safe shutdown could not be verified");
            }
        } catch (...) {
            stopAfterFailure();

            return std::unexpected("motion backend failed to stop");
        }

        return {};
    }

    std::expected<ExecutionSnapshot, BackendRecoveryFailure>
    BackendLifecycleController::resetFaultAndStop() {
        m_backend.discardPendingOutput();
        if (!m_demand.request(0, ExecutorDemandMode::Disabled)) {
            return std::unexpected(BackendRecoveryFailure{
                "motion backend rejected fault-reset demand",
            });
        }
        m_runtime.serviceImmediate();

        const auto request = m_nextRequest++;
        if (m_backend.trySubmit(FaultResetRequest{request})
                != SubmitResult::Submitted) {
            return std::unexpected(BackendRecoveryFailure{
                "motion backend rejected fault reset",
            });
        }
        const auto recovered = waitForFaultReset(request);
        if (!recovered) {
            return std::unexpected(BackendRecoveryFailure{
                recovered.error(),
            });
        }

        const auto stopped = m_runtime.stop();
        if (!stopped || stopped->state != BackendState::Disabled
            || stopped->faultCode != 0) {
            return std::unexpected(
                BackendRecoveryFailure{
                    "motion backend safe shutdown could not be verified after fault reset",
                    true,
                });
        }

        return *stopped;
    }

    std::expected<ExecutionSnapshot, BackendRecoveryFailure>
    BackendLifecycleController::resetEmergencyStopAndStop(
        const std::optional<EmergencyStopSource> sourceToRelease) {
        const auto deadline = std::chrono::steady_clock::now()
            + CONVERGENCE_TIMEOUT;
        if (sourceToRelease) {
            const auto source = emergencyStopSourceMask(*sourceToRelease);
            auto status = m_runtime.emergencyStopStatus();
            while ((status.latchedSources & source) == 0
                   && std::chrono::steady_clock::now() < deadline) {
                m_runtime.serviceImmediate();
                status = m_runtime.emergencyStopStatus();
                m_runtime.waitForServiceMotion();
            }
            if ((status.latchedSources & source) == 0) {
                return std::unexpected(BackendRecoveryFailure{
                    "the executor did not acknowledge the emergency stop",
                });
            }
            m_runtime.releaseEmergencyStop(*sourceToRelease);
        }

        if (!m_demand.request(0, ExecutorDemandMode::Disabled)) {
            return std::unexpected(BackendRecoveryFailure{
                "motion backend rejected emergency-stop reset demand",
            });
        }
        const auto disabledGeneration = m_demand.lastGeneration();
        const auto resetGeneration = m_runtime.requestEmergencyStopReset();
        auto status = m_runtime.emergencyStopStatus();
        while (status.acknowledgedResetGeneration != resetGeneration
               && std::chrono::steady_clock::now() < deadline) {
            m_runtime.serviceImmediate();
            status = m_runtime.emergencyStopStatus();
            m_runtime.waitForServiceMotion();
        }
        if (resetGeneration == 0
            || status.acknowledgedResetGeneration != resetGeneration) {
            return std::unexpected(BackendRecoveryFailure{
                "the executor did not acknowledge emergency-stop reset",
            });
        }
        if (status.resetResult
                == EmergencyStopResetResult::BlockedByActiveSource) {
            return std::unexpected(BackendRecoveryFailure{
                "an emergency-stop source is still active",
            });
        }
        if (status.resetResult != EmergencyStopResetResult::Cleared) {
            return std::unexpected(BackendRecoveryFailure{
                "the executor did not clear its emergency-stop latch",
            });
        }

        const auto recovered = waitForDemand(
            disabledGeneration, ExecutorDemandMode::Disabled,
            BackendState::Disabled);
        if (!recovered) {
            return std::unexpected(BackendRecoveryFailure{
                "motion backend did not reach disabled after emergency-stop reset",
            });
        }

        const auto stopped = m_runtime.stop();
        if (!stopped || stopped->state != BackendState::Disabled
            || stopped->faultCode != 0) {
            return std::unexpected(
                BackendRecoveryFailure{
                    "motion backend safe shutdown could not be verified after emergency-stop reset",
                    true,
                });
        }

        return *stopped;
    }

    std::optional<ExecutionSnapshot> BackendLifecycleController::waitForDemand(
        const DemandGeneration generation, const ExecutorDemandMode mode,
        const BackendState state) {
        const auto deadline = std::chrono::steady_clock::now()
            + CONVERGENCE_TIMEOUT;
        do {
            m_runtime.serviceImmediate();
            ExecutionSnapshot snapshot;
            std::optional<ExecutionSnapshot> latest;
            while (m_backend.tryTakeSnapshot(snapshot)) {
                latest = snapshot;
            }
            if (latest
                && latest->acknowledgedDemandGeneration >= generation
                && latest->demandedMode == mode
                && latest->demandAccepted
                && latest->state == state
                && latest->faultCode == 0) {
                return latest;
            }
            if (latest && latest->state == BackendState::Faulted) {
                return std::nullopt;
            }
            m_runtime.waitForServiceMotion();
        } while (std::chrono::steady_clock::now() < deadline);

        return std::nullopt;
    }

    std::expected<ExecutionSnapshot, std::string>
    BackendLifecycleController::waitForFaultReset(const RequestId request) {
        const auto deadline = std::chrono::steady_clock::now()
            + CONVERGENCE_TIMEOUT;
        auto requestAcknowledged = false;
        std::optional<ExecutionSnapshot> disabled;
        do {
            m_runtime.serviceImmediate();
            ExecutionEvent event;
            while (m_backend.tryTakeEvent(event)) {
                if (const auto *completed =
                        std::get_if<RequestCompleted>(&event);
                    completed != nullptr && completed->request == request) {
                    if (!completed->succeeded) {
                        return std::unexpected(
                            "motion backend rejected fault reset");
                    }
                    requestAcknowledged = true;
                }
            }
            ExecutionSnapshot snapshot;
            while (m_backend.tryTakeSnapshot(snapshot)) {
                if (snapshot.state == BackendState::Disabled
                    && snapshot.faultCode == 0
                    && snapshot.acknowledgedDemandGeneration
                        >= m_demand.lastGeneration()
                    && snapshot.demandedMode
                        == ExecutorDemandMode::Disabled
                    && snapshot.demandAccepted) {
                    disabled = snapshot;
                } else {
                    disabled.reset();
                }
            }
            if (requestAcknowledged && disabled) {
                return *disabled;
            }
            m_runtime.waitForServiceMotion();
        } while (std::chrono::steady_clock::now() < deadline);

        return std::unexpected(
            "motion backend did not acknowledge fault reset");
    }

    void BackendLifecycleController::stopAfterFailure() noexcept {
        static_cast<void>(m_runtime.stop());
    }
}
