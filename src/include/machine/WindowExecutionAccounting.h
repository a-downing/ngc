#pragma once

#include <functional>
#include <map>

#include "machine/ExecutorDemandController.h"
#include "machine/WindowPlanningCoordinator.h"

namespace ngc {
    // Borrowed for the duration of one synchronous NRT observation.
    struct SelectedExecutionEffect {
        const PlanChunk *entered = nullptr;
        const TrajectoryCommandPresentation *presentation = nullptr;
        PreparedCommandId activated = 0;
        PreparedCommandId completed = 0;
    };

    class WindowExecutionAccounting {
        using Pool = PlanningWindowPool;
        using Plan = WindowPlanningCoordinator::Plan;
        struct Ticket {
            Plan plan;
            Pool::Handle handle;
            Pool::Identity identity;
            bool admitted = false;
            bool activated = false;
            bool final = false;
            bool finished = false;
        };

        WindowExecutionDiagnostics &m_stats;
        std::map<WindowId, Ticket> m_tickets;
        WindowId m_selected = 0;
        std::size_t m_index = 0;
        unsigned m_marker = 0;
        bool m_alternative = false;
        bool m_entered = false;
        bool m_awaitingRest = false;
        std::optional<WindowDecision> m_decision;
        std::optional<WindowRest> m_rest;
        BranchSequence m_lastBranch = 0;
        PreparedCommandId m_lastActivation = 0;
        PreparedCommandId m_completed = 0;

    public:
        using Observer = std::function<void(const SelectedExecutionEffect &)>;
        explicit WindowExecutionAccounting(WindowExecutionDiagnostics &stats) : m_stats(stats) { }
        void cancel(WindowId window) {
            m_tickets.erase(window);
            m_stats.liveTickets = m_tickets.size();
        }
        void stage(Plan plan, Pool::Handle handle, Pool::Identity identity);
        bool disposition(const Pool::Disposition &reply, const Plan &plan);
        bool observe(const WindowEvent &event, const Observer &notify);
        bool drained(bool abandoning);
        void sample(const WindowSnapshot &snapshot);
        const auto &rest() const { return m_rest; }
        WindowId selected() const { return m_selected; }
        bool matchesFailedRest(const WindowFailureReply &reply) const;
        bool settled() const { return m_completed == m_lastActivation; }
        bool empty() const { return m_tickets.empty(); }
    };

    // One chain, one publisher. All calls run on the driver's NRT thread.
    class WindowExecution {
        using Pool = PlanningWindowPool;
        using Plan = WindowPlanningCoordinator::Plan;
        using Result = std::expected<bool, std::string>;
        struct Upload {
            Plan plan;
            Pool::Handle handle;
            Pool::Identity identity;
            enum class Phase { Reserving, Writing, Committing, Cancelling };
            Phase phase = Phase::Writing;
            bool discard = false;
            bool bound = false;
            unsigned index = 0;
            bool yielded = false;
        };

        PlanningWindowBackend &m_backend;
        TrajectoryPlanner &m_planner;
        const ExecutorDemandController &m_demand;
        std::optional<WindowSnapshot> m_snapshot;
        DemandGeneration m_authorized = 0;
        bool m_restartSubmitted = false;
        bool m_closingSupply = false;
        bool m_heldAtRest = false;
        WindowExecutionDiagnostics &m_stats;
        WindowPlanningCoordinator m_coordinator;
        WindowExecutionAccounting m_accounting;
        EpochId m_epoch;
        Pool::Cursor m_retired{};
        std::optional<Upload> m_upload;
        bool m_pending = false;
        bool m_ended = false;
        bool m_leaving = false;
        bool m_abandoning = false;
        std::optional<std::string> m_error;
        struct Protection {
            WindowPlanningCoordinator::Failure failure;
            std::uint64_t request;
            bool latched = false;
            std::optional<WindowFailureReply> rest;
        };
        std::optional<Protection> m_protection;
        std::optional<std::string> m_streamError;

        void protect(WindowPlanningCoordinator::Failure failure);
        bool pollProtection();

        void cancel();
        void cancelled();
        void committed();
        void reserved(Pool::Handle handle);
        void servicePublication();
        void fail(std::string error);
        Result publish();
        void authorizeRecovery();

    public:
        WindowExecution(PlanningWindowBackend &backend, TrajectoryPlanner &planner, EpochId epoch, const ExecutorDemandController &demand, WindowPlanningCoordinator::WorkerSlot &slot);
        ~WindowExecution();
        Result append(PreparedGeometrySlice &&slice);
        std::expected<void, std::string> end(const PreparedContinuousEnd &end);
        Result pump(bool inputReady);
        void service(bool abandon, const WindowExecutionAccounting::Observer &notify);
        void streamFailure(std::string message);
        bool protecting() const { return m_protection.has_value(); }
        const std::string *latchedFailure() const {
            return m_protection && m_protection->latched ? &m_protection->failure.message : nullptr;
        }
        std::uint64_t failedRequest() const {
            return m_protection && m_protection->rest ? m_protection->rest->request : 0;
        }
        std::optional<position_t> failedPosition() const {
            if (m_abandoning || m_error || !m_protection || !m_protection->rest) {
                return std::nullopt;
            }

            return m_protection->rest->commanded.position;
        }
        bool planning() const { return m_pending && !m_coordinator.ready(); }
        bool resultReady() const { return m_pending && !m_abandoning && !m_protection && !m_error && m_coordinator.ready(); }
        bool canRead() const {
            return !m_protection && !m_ended && !m_pending && !m_upload && !m_coordinator.candidate() && !m_coordinator.recovery()
                && !m_restartSubmitted && !m_abandoning;
        }
        bool finished() const { return m_leaving && m_backend.ownership() == WindowOwnership::Service && m_coordinator.ready(); }
        bool supplyHeld() const { return m_accounting.rest() && m_accounting.rest()->supply; }
        bool canInspectHeldEnd() const {
            return m_heldAtRest && canRead() && !m_leaving && !m_error && m_coordinator.emptyAtRest();
        }
        Pool::Cursor retiredCursor() const { return m_retired; }
        bool uploading() const { return m_upload.has_value(); }
        const auto &error() const { return m_error; }
        std::string activity() const;
    };
}
