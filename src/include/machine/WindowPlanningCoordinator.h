#pragma once

#include <condition_variable>
#include <functional>

#include "machine/PlanningWindowBackend.h"
#include "machine/TrajectoryPlanner.h"

namespace ngc {
    struct WindowWorkerOptions {
        // Test synchronization only. Runs on the worker, outside all session locks.
        std::function<void(WindowFailureScope, bool completed, const std::atomic<bool> &cancelled)> checkpoint{};
        std::function<void()> timingCheckpoint{};
    };

    // NRT owner for one exact window or continuous chain. The driver retains stream sequencing,
    // protected messages and publication. The planner is exclusively borrowed
    // through the chain so service items share its epoch and ID allocator.
    class WindowPlanningCoordinator {
        struct Worker;
    public:
        // One session-owned thread survives stationary handoffs between chains.
        class WorkerSlot {
            friend class WindowPlanningCoordinator;
            std::unique_ptr<Worker> worker;
        public:
            WindowWorkerOptions hooks;
            std::condition_variable *completion = nullptr;
            WorkerSlot();
            ~WorkerSlot();
        };

        using Pool = PlanningWindowPool;
        using Plan = std::shared_ptr<const PlannedExecution>;
        enum class Outcome { Waiting, Pending, Candidate, Obsolete, Exhausted, Closed };
        struct Failure {
            WindowFailureTarget target;
            std::string message;
        };
        struct Limits {
            std::size_t timingPieces = 16384;
            // The active plan plus later slices and its one speculative
            // result must each fit independently before promotion.
            std::size_t entryCommands = 16384;
            std::size_t commands = 2 * 16384;
            std::size_t bytes = 64 * 1024 * 1024;
            // Cover a full timing budget at the producer's dense slice target.
            std::size_t messages = 16384 / 128;
            double referencePeriod = 0.001;
            unsigned chunks = Pool::CHUNKS;
            unsigned markers = Pool::MARKERS;
        };

        explicit WindowPlanningCoordinator(TrajectoryPlanner &planner, Limits limits, WindowWorkerOptions worker = {}, WorkerSlot *slot = nullptr);
        ~WindowPlanningCoordinator();
        WindowPlanningCoordinator(const WindowPlanningCoordinator &) = delete;
        WindowPlanningCoordinator &operator=(const WindowPlanningCoordinator &) = delete;

        // Only already sequence-validated continuous messages enter here.
        // On backpressure the caller keeps its single inspected message.
        std::expected<bool, std::string> append(PreparedGeometrySlice &&slice);
        std::expected<void, std::string> end(const PreparedContinuousEnd &end);

        // Solve or submit, then drain decisions and controls before finish.
        // No result (including an error) can be acted on before finish.
        Outcome solve(bool inputReady = false);
        bool ready() const;
        void cancelSolve();
        std::expected<Outcome, Failure> finish();
        WindowFailureTarget entryTarget() const;
        // The publisher binds its private reservation before staging. Keep
        // that ticket until activation, final rejection or quiescent cancel.
        bool acknowledgeRest(WindowId window, BranchSequence branch, const MotionState &state);
        bool bindUpload(Pool::Handle handle, DemandGeneration restartRun = 0);
        bool cancelled(Pool::Handle handle);
        Plan candidate() const;
        Plan recovery() const;
        bool selectedAlternative() const { return m_alternative; }
        bool emptyAtRest() const {
            return m_acknowledged && m_alternative && m_active->stopped->geometry->pieces.empty()
                && m_later.empty() && !m_next && !m_solving && !m_upload;
        }
        bool observe(const WindowEvent &event);
        bool observe(const Pool::Disposition &reply);
        void close();

    private:
        struct Cursor {
            std::shared_ptr<const PreparedContinuousGeometry> geometry;
            MotionState solver;
            MotionState emitted;
            BranchSequence branch;
            std::optional<double> velocityFraction;
        };

        struct Window {
            Plan plan;
            std::optional<Cursor> moving;
            std::optional<Cursor> stopped;
            Pool::Work normalSuffix;
            double seconds = 0;
            bool activated = false;
            bool selected = false;
            bool alternative = false;
        };

        TrajectoryPlanner &m_planner;
        WindowExecutionDiagnostics &m_stats;
        Limits m_limits;
        EpochId m_epoch;
        std::optional<ContinuousChainId> m_chain;
        GeometrySequence m_sequence = 0;
        bool m_ended = false;
        bool m_closed = false;
        bool m_alternative = false;
        bool m_dirty = false;
        std::size_t m_nextSearch = 0;
        unsigned m_emptyPolls = 0;
        bool m_solving = false;
        WindowFailureTarget m_solveTarget{};
        bool m_obsolete = false;
        std::size_t m_retryTarget = 0;
        std::size_t m_attemptedTarget = 0;
        unsigned m_retries = 0;
        std::optional<std::string> m_excess;
        std::deque<PreparedGeometrySlice> m_later;
        std::optional<Pool::Handle> m_upload;
        DemandGeneration m_restartRun = 0;
        bool m_acknowledged = false;
        std::optional<Window> m_active;
        std::optional<Window> m_next;
        std::optional<std::string> m_streamFailure;
        std::optional<std::string> m_failure;

        WorkerSlot m_local;
        WorkerSlot &m_slot;
        std::unique_ptr<Worker> &m_worker;
        using Result = std::expected<std::unique_ptr<PlannedExecution>, std::string>;
        void collect(TrajectoryPlanner &planner, Result result, double seconds);
        void receive();
        void clearWorkingGeometry();
        void selectBoundary(const Cursor &cursor);
        void load();
        void promote();
        void selectAlternative();
        std::optional<std::string> capacity(const PreparedGeometrySlice *extra) const;
    };
}
