#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "machine/BackendRuntime.h"
#include "machine/MachineConfiguration.h"
#include "machine/MockTrajectoryDiagnostics.h"
#include "machine/SimulationExecutor.h"

namespace ngc {
    struct SimulationRuntimeSnapshot {
        double servoPeriodSeconds = 0.001;
        double schedulerPeriodSeconds = 0.01;
        std::uint32_t servoTicksPerSchedulerPeriod = 10;
        std::uint32_t tickMultiplier = 1;
        std::uint64_t servoTicks = 0;
        double programElapsedSeconds = 0.0;
        double executedPathJerk = 0.0;
        std::uint64_t deadlineMisses = 0;
        double lastWakeLatenessSeconds = 0.0;
        double maximumWakeLatenessSeconds = 0.0;
        double maximumTickExecutionSeconds = 0.0;
        std::uint32_t pacingError = 0;
    };

    class InProcessSimulationRuntime final : public BackendRuntime {
    public:
        explicit InProcessSimulationRuntime(const TrajectoryLimits &limits = {},
                                            const SimulationTiming &timing = {});
        explicit InProcessSimulationRuntime(const MachineConfiguration &configuration, SimulationWindowMode windows = SimulationWindowMode::Legacy);
        ~InProcessSimulationRuntime();
        InProcessSimulationRuntime(const InProcessSimulationRuntime &) = delete;
        InProcessSimulationRuntime &operator=(const InProcessSimulationRuntime &) = delete;

        MotionBackend &endpoint() noexcept override;

        void start() override;
        [[nodiscard]] BackendStopResult stop() noexcept override;
        [[nodiscard]] BackendCapabilities capabilities() const noexcept override;
        [[nodiscard]] bool restoreStationaryState(
            const StationaryBackendState &state) noexcept override;
        [[nodiscard]] bool prepareTriggeredJointMove(
            const TriggeredJointMove &move) noexcept override;
        void serviceImmediate() override;
        [[nodiscard]] std::uint64_t advanceServiceMotionPeriod() override;
        void waitForServiceMotion() override;
        bool beginTimedExecution();
        void endTimedExecution();

        void setTickMultiplier(int multiplier) noexcept;
        [[nodiscard]] std::uint32_t tickMultiplier() const noexcept;
        [[nodiscard]] double servoPeriod() const noexcept;
        [[nodiscard]] double schedulerPeriod() const noexcept;
        [[nodiscard]] std::uint32_t servoTicksPerSchedulerPeriod() const noexcept;
        [[nodiscard]] SimulationRuntimeSnapshot snapshot() const noexcept;

        void setNrtRefillActive(bool active) noexcept;
        [[nodiscard]] bool executorBatchActive() const noexcept;
        void releaseRefillOpportunity() noexcept;
        void setRollingSupplyActive(bool active) noexcept;

        void advanceImmediate(double seconds);
        bool configureSyntheticInput(TriggeredMoveId move, const position_t &transitionPosition) noexcept;
        bool configureSyntheticJointInput(TriggeredMoveId move, JointId joint,
                                          double transitionPosition) noexcept;
        void requestEmergencyStop(EmergencyStopSource source) noexcept override;
        void releaseEmergencyStop(EmergencyStopSource source) noexcept override;
        [[nodiscard]] std::uint64_t requestEmergencyStopReset() noexcept override;
        [[nodiscard]] EmergencyStopStatus emergencyStopStatus() const noexcept override;
        void clearTrajectoryDiagnostics();
        std::vector<ExecutedJerkSample> takeExecutedJerkSamples();

    private:
        enum class ServiceRequestKind : std::uint8_t {
            Immediate,
            Motion,
        };

        enum class ServiceRequestResult : std::uint8_t {
            Direct,
            Completed,
            Unavailable,
        };

        struct ServiceRequest {
            std::uint64_t generation = 0;
            std::uint64_t ticks = 0;
            ServiceRequestKind kind = ServiceRequestKind::Immediate;
        };

        void runScheduler();
        void serviceEmergencyStop() noexcept;
        [[nodiscard]] ServiceRequestResult requestService(
            std::uint64_t ticks, ServiceRequestKind kind);
        void serviceRequestedWork(const ServiceRequest &request) noexcept;
        [[nodiscard]] std::uint64_t advanceServiceTicks(
            std::uint64_t ticks, bool stopWhenRequested) noexcept;
        void discardServiceRequests() noexcept;
        [[nodiscard]] bool emergencyStopWorkPending() const noexcept;
        void resetTimedDiagnostics() noexcept;
        static void updateMaximum(std::atomic<double> &target, double value) noexcept;

        std::unique_ptr<SimulationExecutor> m_executor;
        EmergencyStopControlBlock m_emergencyStopControl;
        EmergencyStopInterface m_emergencyStopInterface{m_emergencyStopControl};
        EmergencyStopState m_emergencyStopState{m_emergencyStopControl};
        std::vector<JointConfiguration> m_joints;
        double m_servoPeriod;
        double m_schedulerPeriod;
        std::uint32_t m_servoTicksPerSchedulerPeriod;
        std::atomic<std::uint32_t> m_tickMultiplier{1};
        std::mutex m_schedulerMutex;
        std::condition_variable m_schedulerCv;
        std::thread m_schedulerThread;
        bool m_started = false;
        std::optional<BackendStopResult> m_lastStopResult;
        // The scheduler is the sole owner of executor state while started.
        std::optional<ServiceRequest> m_serviceRequest;
        std::uint64_t m_nextServiceRequest = 0;
        std::uint64_t m_completedServiceRequest = 0;
        std::atomic<bool> m_stopping{false};
        std::atomic<bool> m_timedExecutionActive{false};
        std::atomic<bool> m_executorBatchActive{false};
        std::atomic<bool> m_executorRefillRequested{false};
        std::atomic<bool> m_nrtRefillActive{false};
        std::atomic<bool> m_rollingSupplyActive{false};
        std::atomic<std::uint64_t> m_servoTicks{0};
        std::atomic<double> m_programElapsedSeconds{0.0};
        std::atomic<std::uint64_t> m_deadlineMisses{0};
        std::atomic<double> m_lastWakeLateness{0.0};
        std::atomic<double> m_maximumWakeLateness{0.0};
        std::atomic<double> m_maximumTickExecution{0.0};
        std::atomic<std::uint32_t> m_pacingError{0};
    };
}
