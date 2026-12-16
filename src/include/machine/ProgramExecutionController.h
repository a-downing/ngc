#pragma once

#include <mutex>
#include <optional>
#include <string>

#include "machine/MotionBackend.h"
#include "machine/ExecutorDemandController.h"
#include "machine/ProgramOperationPresentation.h"

namespace ngc {
    class PreparedTrajectoryExecutionDriver;
    class SessionCommandQueue;

    enum class ProgramExecutionState {
        Inactive,
        Running,
        Holding,
        Paused,
        StopComplete,
        Completed,
        Error,
    };

    class ProgramExecutionController {
    public:
        ProgramExecutionController(ExecutorDemandController &demand,
                                   PreparedTrajectoryExecutionDriver &driver,
                                   SessionCommandQueue &commands);

        void begin(EpochId epoch);
        void service(const ExecutionSnapshot &snapshot, bool shutdownRequested);
        void observeBackendEvent(const ExecutionEvent &event);
        void observeDriverState(bool orderedComplete = true);
        void finish();

        [[nodiscard]] ProgramExecutionState state() const;
        [[nodiscard]] bool active() const;
        [[nodiscard]] bool paused() const;
        [[nodiscard]] bool programPaused() const;
        [[nodiscard]] bool feedHoldInProgress() const;
        [[nodiscard]] bool feedResumeInProgress() const;
        [[nodiscard]] bool stopRequested() const;
        [[nodiscard]] ProgramOperationPresentation presentation() const;
        [[nodiscard]] std::optional<position_t> stoppedPosition() const;
        [[nodiscard]] std::optional<std::string> error() const;

    private:
        void consumeCommands();
        void requestStop();
        void clearPause();
        void observeAcknowledgement(const ExecutionSnapshot &snapshot);
        void observeDriverStateUnlocked();
        void beginFailureStop(std::string error);
        [[nodiscard]] bool activeUnlocked() const noexcept;
        void fail(std::string error);

        ExecutorDemandController &m_demand;
        PreparedTrajectoryExecutionDriver &m_driver;
        SessionCommandQueue &m_commands;
        mutable std::mutex m_mutex;
        ProgramExecutionState m_state = ProgramExecutionState::Inactive;
        EpochId m_epoch = 0;
        // A matching latest-value acknowledgement survives delayed event drains.
        DemandGeneration m_stationaryGeneration = 0;
        bool m_backendTerminated = false;
        bool m_stopRequested = false;
        bool m_programPaused = false;
        bool m_feedHoldInProgress = false;
        bool m_feedHoldHeld = false;
        bool m_feedResumeInProgress = false;
        std::optional<position_t> m_stoppedPosition;
        std::optional<std::string> m_error;
    };
}
