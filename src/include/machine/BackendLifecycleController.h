#pragma once

#include <chrono>
#include <expected>
#include <optional>
#include <string>

#include "machine/BackendRuntime.h"
#include "machine/ExecutorDemandController.h"

namespace ngc {
    struct BackendRecoveryFailure {
        std::string message;
        bool unavailable = false;
    };

    class BackendLifecycleController {
    public:
        BackendLifecycleController(BackendRuntime &runtime,
                                   ExecutorDemandController &demand) noexcept;

        [[nodiscard]] std::expected<void, std::string> startAndEnable(EpochId epoch);
        [[nodiscard]] std::expected<void, std::string> disableAndStop();
        [[nodiscard]] std::expected<ExecutionSnapshot, BackendRecoveryFailure>
        resetFaultAndStop();
        [[nodiscard]] std::expected<ExecutionSnapshot, BackendRecoveryFailure>
        resetEmergencyStopAndStop(
            std::optional<EmergencyStopSource> sourceToRelease);

    private:
        [[nodiscard]] std::optional<ExecutionSnapshot> waitForDemand(
            DemandGeneration generation, ExecutorDemandMode mode,
            BackendState state);
        [[nodiscard]] std::expected<ExecutionSnapshot, std::string> waitForFaultReset(
            RequestId request);
        void stopAfterFailure() noexcept;

        static constexpr auto CONVERGENCE_TIMEOUT =
            std::chrono::seconds(2);

        BackendRuntime &m_runtime;
        MotionBackend &m_backend;
        ExecutorDemandController &m_demand;
        RequestId m_nextRequest = 1;
    };
}
