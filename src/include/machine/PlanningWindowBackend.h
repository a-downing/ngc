#pragma once

#include "machine/PlanningWindowPool.h"

namespace ngc {
    enum class EpochResult { Completed, Stopped, PlanningFailed, Disabled, Faulted };

    struct ExecutionEpochFence {
        std::uint64_t session;
        EpochId epoch;
        EpochResult result;
        DemandGeneration generation;
        std::uint64_t failureRequest;
        // Remaining service items are abandoned. Only this one may have entered.
        PlanningWindowPool::Cursor partial;
    };

    enum class WindowPhase { None, Normal, Alternative, Terminal, SupplyHeld, FailedRest };

    enum class WindowFailureScope { Initial, Moving, Restart, Epoch };
    struct WindowFailureTarget {
        EpochId epoch;
        WindowFailureScope scope;
        std::uint64_t predecessor = 0;
    };
    struct WindowFailureRequest {
        WindowFailureTarget target;
        std::uint64_t request;
    };
    enum class WindowFailureStatus { Stale, Latched, AtRest, Interrupted };
    struct WindowFailureReply {
        EpochId epoch;
        std::uint64_t request;
        WindowFailureStatus status;
        std::uint64_t window;
        BranchSequence branch;
        MotionState commanded;
    };

    enum class WindowChoice { Internal, Successor, Alternative, Complete, FaultTail };
    struct WindowDecision {
        BranchSequence branch;
        WindowChoice choice;
        std::uint64_t successor = 0;
    };
    struct WindowRest {
        MotionState commanded;
        bool supply;
    };
    struct WindowEvent {
        EpochId epoch;
        std::uint64_t window;
        std::variant<ChunkAccepted, ExecutionMarkerReached, WindowDecision, ChunkRetired, WindowRest> effect;
    };
    struct WindowSnapshot {
        ExecutionSnapshot execution;
        std::uint64_t window;
        WindowPhase phase;
    };

    enum class WindowOwnership { Service, Entering, Windows, Leaving };

    // NRT publisher interface. A request is complete when ownership returns
    // to a stable state. Rejection restores the previous owner. Only the
    // executor may access resident packets or decide admission.
    class PlanningWindowBackend {
    public:
        using Pool = PlanningWindowPool;

        virtual ~PlanningWindowBackend() = default;
        virtual double referencePeriod() const noexcept = 0;
        // The local endpoint completes inline. A remote publisher takes one
        // ordered observation per pass and resolves each Pending call once.
        struct PublicationReply {
            Pool::Status status;
            Pool::Handle handle;
        };
        virtual bool serviceFrontend() { return true; }
        // Single-delivery transports may have another ordered effect ready.
        virtual bool consumedRoute() const { return false; }
        virtual Pool::Status registrationStatus() const { return Pool::Status::Ok; }
        virtual std::optional<PublicationReply> pollPublication() { return std::nullopt; }
        virtual bool deliveryDrained() const { return true; }
        virtual bool sealed() const { return false; }

        // One reserved fence per program, independent of chain ownership.
        virtual std::uint64_t registerEpoch(EpochId epoch, DemandGeneration previous) noexcept = 0;
        virtual void cancelRegistration(EpochId epoch) noexcept = 0;
        virtual bool pollFence(ExecutionEpochFence &fence) noexcept = 0;
        virtual WindowOwnership ownership() const noexcept = 0;
        // One outstanding request. Zero means the request was not submitted.
        virtual std::uint64_t requestFailure(WindowFailureTarget target) noexcept = 0;
        virtual bool pollFailure(WindowFailureReply &reply) noexcept = 0;
        virtual bool requestWindows(EpochId epoch) noexcept = 0;
        // Only confirmed exhaustion of the selected prepared chain may
        // release a live supply boundary. Zero requests ordinary handoff.
        virtual bool releaseWindows(EpochId epoch, std::uint64_t completedSupply = 0) noexcept = 0;
        virtual std::expected<Pool::Handle, Pool::Failure> reserve(std::shared_ptr<const PlannedExecution> plan, Pool::Identity id) = 0;
        virtual Pool::Status stage(Pool::Handle handle, unsigned index) = 0;
        virtual Pool::Status commit(Pool::Handle handle, const TrajectoryPlanner &planner) = 0;
        virtual Pool::Status cancel(Pool::Handle handle) noexcept = 0;
        virtual bool returned(Pool::Handle handle) const noexcept = 0;
        virtual bool poll(Pool::Disposition &result, std::shared_ptr<const PlannedExecution> &associations) noexcept = 0;
        virtual bool tryTakeWindowEvent(WindowEvent &event) noexcept = 0;
        virtual bool tryTakeWindowSnapshot(WindowSnapshot &snapshot) noexcept = 0;
    };
}
