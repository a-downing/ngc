#pragma once

#include <chrono>
#include <expected>
#include <optional>
#include <string>

#include "machine/BackendRuntime.h"
#include "machine/ExecutorDemandController.h"

namespace ngc {
    class BackendLifecycleController {
    public:
        BackendLifecycleController(BackendRuntime &runtime,
                                   ExecutorDemandController &demand) noexcept;

        [[nodiscard]] std::expected<void, std::string> startAndEnable(EpochId epoch);
        [[nodiscard]] std::expected<void, std::string> disableAndStop();
        [[nodiscard]] std::expected<void, std::string> resetFaultAndStop();
        [[nodiscard]] std::expected<void, std::string> resetEmergencyStopAndStop(
            std::optional<EmergencyStopSource> sourceToRelease);
        [[nodiscard]] std::optional<ExecutionSnapshot> latestSnapshot() const noexcept {
            return m_latestSnapshot;
        }

    private:
        [[nodiscard]] std::optional<ExecutionSnapshot> waitForDemand(
            DemandGeneration generation, ExecutorDemandMode mode,
            BackendState state);
        [[nodiscard]] std::expected<void, std::string> waitForFaultReset(
            RequestId request);
        [[nodiscard]] std::expected<void, std::string> disableAndStopAfterReset();
        void stopAfterFailure() noexcept;

        static constexpr auto CONVERGENCE_TIMEOUT =
            std::chrono::seconds(2);

        BackendRuntime &m_runtime;
        MotionBackend &m_backend;
        ExecutorDemandController &m_demand;
        std::optional<ExecutionSnapshot> m_latestSnapshot;
        RequestId m_nextRequest = 1;
    };
}
