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

        std::map<WindowId, Ticket> m_tickets;
        WindowId m_selected = 0;
        std::size_t m_index = 0;
        unsigned m_marker = 0;
        bool m_alternative = false;
        bool m_entered = false;
        bool m_awaitingRest = false;
        std::optional<WindowDecision> m_decision;
        std::optional<WindowRest> m_rest;
        PreparedCommandId m_lastActivation = 0;
        PreparedCommandId m_completed = 0;

    public:
        using Observer = std::function<void(const SelectedExecutionEffect &)>;
        void cancel(WindowId window) { m_tickets.erase(window); }
        void stage(Plan plan, Pool::Handle handle, Pool::Identity identity);
        bool disposition(const Pool::Disposition &reply, const Plan &plan);
        bool observe(const WindowEvent &event, const Observer &notify);
        bool drained(bool abandoning);
        const auto &rest() const { return m_rest; }
        WindowId selected() const { return m_selected; }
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
            DemandGeneration run = 0;
            unsigned index = 0;
            bool yielded = false;
        };

        PlanningWindowBackend &m_backend;
        TrajectoryPlanner &m_planner;
        const ExecutorDemandController &m_demand;
        std::optional<WindowSnapshot> m_snapshot;
        DemandGeneration m_authorized = 0;
        bool m_restartSubmitted = false;
        bool m_exhausted = false;
        WindowPlanningCoordinator m_coordinator;
        WindowExecutionAccounting m_accounting;
        EpochId m_epoch;
        std::optional<Upload> m_upload;
        bool m_pending = false;
        bool m_ended = false;
        bool m_leaving = false;
        bool m_abandoning = false;
        std::optional<std::string> m_error;

        void cancel();
        void fail(std::string error);
        Result publish();
        void authorizeRecovery();

    public:
        WindowExecution(PlanningWindowBackend &backend, TrajectoryPlanner &planner, EpochId epoch, const ExecutorDemandController &demand);
        ~WindowExecution();
        Result append(PreparedGeometrySlice &&slice);
        std::expected<void, std::string> end(const PreparedContinuousEnd &end);
        Result pump();
        void service(bool abandon, const WindowExecutionAccounting::Observer &notify);
        bool canRead() const {
            return !m_ended && !m_pending && !m_upload && !m_coordinator.candidate() && !m_coordinator.recovery()
                && !m_restartSubmitted && !m_abandoning;
        }
        bool finished() const { return m_leaving && m_backend.ownership() == WindowOwnership::Legacy; }
        bool supplyHeld() const { return m_accounting.rest() && m_accounting.rest()->supply; }
        bool uploading() const { return m_upload.has_value(); }
        const auto &error() const { return m_error; }
        std::string activity() const;
    };
}
