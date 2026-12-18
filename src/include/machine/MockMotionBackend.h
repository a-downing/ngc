#pragma once

#include <memory>

#include "machine/BackendRuntime.h"
#include "machine/MachineConfiguration.h"
#include "machine/MockTrajectoryDiagnostics.h"

namespace ngc {
    struct AxisConfiguration;
    struct JointConfiguration;

    class MockMotionBackend final : public MotionBackend, public SimulatedClockControl,
                                    public MockTrajectoryDiagnostics {
    public:
        explicit MockMotionBackend(const FeedHoldConfiguration &feedHold = {},
                                   const TrajectoryLimits &trajectory = {});
        MockMotionBackend(const std::vector<AxisConfiguration> &axes,
                          const std::vector<JointConfiguration> &joints);
        MockMotionBackend(const FeedHoldConfiguration &feedHold,
                          const TrajectoryLimits &trajectory,
                          const std::vector<AxisConfiguration> &axes,
                          const std::vector<JointConfiguration> &joints);
        ~MockMotionBackend() override;
        MockMotionBackend(const MockMotionBackend &) = delete;
        MockMotionBackend &operator=(const MockMotionBackend &) = delete;

        PlanningWindowBackend *planningWindows() noexcept override;
        PublishResult tryPublish(const ExecutionItem &item) noexcept override;
        DemandPublishResult publishDemand(
            const ExecutorDemand &demand) noexcept override;
        SubmitResult trySubmit(const ControlRequest &request) noexcept override;
        bool tryTakeEvent(ExecutionEvent &event) noexcept override;
        bool tryTakeSnapshot(ExecutionSnapshot &snapshot) noexcept override;
        void restoreStationaryState(const StationaryBackendState &state) noexcept;
        void latchEmergencyStop() noexcept;
        void resetEmergencyStop() noexcept;

        void advance(double seconds) override;
        // Fixed-tick simulation may decimate presentation snapshots while still
        // executing every servo update and event transition.
        // Returns true when this tick continued across at least one PlanChunk
        // boundary. Timed simulation uses this mock-only signal to give its NRT
        // producer a refill opportunity during accelerated scheduler batches.
        bool advanceTick(double seconds, bool publishSnapshot);
        // Exact program-motion time consumed by the most recent advance call.
        // This excludes idle scheduler ticks and jog motion and is intentionally
        // mock-only presentation evidence rather than part of MotionBackend.
        [[nodiscard]] double lastAdvanceProgramSeconds() const noexcept;
        // Magnitude of the analytic axis-space jerk in the currently executed
        // cubic span. Mock-only presentation telemetry; zero while no planned
        // cubic is actively moving.
        [[nodiscard]] double currentProgramJerkMagnitude() const noexcept;
        void runUntilIdle() override;
        // Immediate preview still executes at fixed mock-servo intervals so its
        // diagnostic position buffer reflects the values calculated by the backend.
        void runUntilIdle(double tickSeconds);
        // Mock-only signal model. Production backends sample their configured HAL
        // input directly; this data never enters MotionBackend.
        bool configureSyntheticInput(TriggeredMoveId move, const position_t &transitionPosition) noexcept;
        bool configureSyntheticJointInput(TriggeredMoveId move, JointId joint,
                                          double transitionPosition) noexcept;
        void clearTrajectoryDiagnostics() override;
        MockTrajectorySnapshot trajectorySnapshot() const override;
        std::vector<ExecutedJerkSample> takeExecutedJerkSamples() override;

    private:
        class Impl;
        std::unique_ptr<Impl> m_impl;
    };
}
