#pragma once

#include <cstdint>
#include <expected>

#include "machine/EmergencyStop.h"
#include "machine/MotionBackend.h"
#include "machine/RealtimeTiming.h"

namespace ngc {
    struct BackendCapabilities { };

    struct StationaryBackendState {
        MotionState commanded;
        MotionState feedback;
        JointMotionState commandedJoints;
        JointMotionState feedbackJoints;
    };

    enum class BackendStopFailureReason : std::uint8_t {
        RuntimeFailure,
        SafeOutputsUnverified,
        PeerLost,
    };

    struct BackendStopFailure {
        BackendStopFailureReason reason = BackendStopFailureReason::RuntimeFailure;
        std::uint32_t faultCode = 0;
    };

    using BackendStopResult = std::expected<ExecutionSnapshot, BackendStopFailure>;

    class BackendRuntime {
    public:
        virtual ~BackendRuntime() = default;

        virtual MotionBackend &endpoint() noexcept = 0;
        virtual void start() = 0;
        [[nodiscard]] virtual BackendStopResult stop() noexcept = 0;
        [[nodiscard]] virtual BackendCapabilities capabilities() const noexcept = 0;
        [[nodiscard]] virtual bool restoreStationaryState(
            const StationaryBackendState &) noexcept {
            return false;
        }

        [[nodiscard]] virtual bool prepareTriggeredJointMove(
            const TriggeredJointMove &) noexcept = 0;
        virtual void serviceImmediate() = 0;
        [[nodiscard]] virtual std::uint64_t advanceServiceMotionPeriod() = 0;
        virtual void waitForServiceMotion() = 0;
        virtual bool tryTakeRealtimeTiming(
            RealtimeTimingSummary &) noexcept {
            return false;
        }
        virtual void requestEmergencyStop(EmergencyStopSource) noexcept { }
        virtual void releaseEmergencyStop(EmergencyStopSource) noexcept { }
        [[nodiscard]] virtual std::uint64_t requestEmergencyStopReset() noexcept {
            return 0;
        }
        [[nodiscard]] virtual EmergencyStopStatus emergencyStopStatus() const noexcept {
            return {};
        }
    };
}
