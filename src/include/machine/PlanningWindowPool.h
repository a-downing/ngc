#pragma once

#include <array>
#include <atomic>
#include <bitset>
#include <expected>
#include <memory>
#include <optional>
#include <string>

#include "machine/MotionBackend.h"
#include "machine/SpscChannel.h"

namespace ngc {
    namespace window_transport {
        class PeerBridge;
        struct Reserve;
        struct Upload;
        struct Finish;
        struct Returns;
    }

    struct PacketVerificationPolicy;
    struct TrajectoryLimits;
    struct PlannedExecution;
    class TrajectoryPlanner;

    // Provisional budgets for a window-enabled backend.
    class PlanningWindowPool {
    public:
        static constexpr unsigned SLOTS = 2;
        static constexpr unsigned CHUNKS = 40;
        static constexpr unsigned MARKERS = 4096;
        static constexpr unsigned ROUTE_EVENTS = 8192 - 64;

        // Cumulative source publications before an ordered observation.
        struct Progress {
            std::uint64_t serviceEvents;
            std::uint64_t routes;
            std::uint64_t dispositions;
            std::uint64_t failures;

            bool exhausted() const noexcept {
                return serviceEvents == UINT64_MAX || routes == UINT64_MAX || dispositions == UINT64_MAX || failures == UINT64_MAX;
            }

            bool covers(const Progress &required) const noexcept {
                return serviceEvents >= required.serviceEvents && routes >= required.routes
                    && dispositions >= required.dispositions && failures >= required.failures;
            }
        };

        struct Handle {
            std::uint64_t session = 0;
            unsigned slot = 0;
            std::uint64_t generation = 0;

            bool operator==(const Handle &) const = default;
        };

        enum class Entry { Initial, Moving, Restart };
        struct Identity {
            EpochId epoch;
            std::uint64_t window;
            Entry entry;
            std::uint64_t predecessor;
            DemandGeneration run;

            bool operator==(const Identity &) const = default;
        };

        struct Work {
            unsigned intervals = 0;
            unsigned transitions = 0;
            unsigned markers = 0;
            unsigned outputs = 0;

            static constexpr Work limits() noexcept { return {64, 8, 256, 32}; }
            bool fits() const noexcept;
            Work operator+(Work other) const noexcept;
        };

        struct Range {
            unsigned chunks = 0;
            unsigned markers = 0;
            double duration = 0;

            unsigned events() const noexcept { return 3 * chunks + markers; }
        };

        struct Descriptor {
            Handle handle;
            Identity id;
            Range normal;
            Range alternative;
            MotionState entry;
            MotionState normalExit;
            MotionState rest;
            BranchSequence predecessor;
            BranchSequence normalBranch;
            Work prefix;
            Work normalSuffix;
            // Time after each packet, within its own route.
            std::array<double, CHUNKS> remaining{};

            bool terminal() const noexcept { return alternative.chunks == 0; }
            unsigned events() const noexcept { return normal.events() + alternative.events() + 1; }
        };

        enum class Status {
            Ok, Activated, Busy, Closed, Exhausted, Stale, Invalid, Incomplete, Duplicate,
            ChunkCapacity, MarkerCapacity, WorkCapacity, EventPressure,
            ProtocolFault, Discontinuity, Revoked, Retired,
            Pending // NRT frontend only. A posted transaction still owns its reply.
        };
        struct Failure {
            Status status;
            std::size_t required = 0;
            std::size_t allowed = 0;
        };

        // Supplied by the consumer at the ordered admission boundary. A closed
        // transition is stale even if its position happens to match.
        struct Boundary {
            ExecutorDemand demand;
            Entry entry;
            std::uint64_t predecessor;
            BranchSequence branch;
            MotionState state;
            unsigned occupied = 0;
            unsigned emittedNormal = 0;
        };

        struct Cursor {
            ChunkId chunk = 0;
            SpanId polynomial = 0;
            double parameter = 0;
        };
        struct Disposition {
            Handle handle;
            Identity id;
            Status status;
            Cursor cursor;
        };

        double referencePeriod() const noexcept { return m_tick; }
        static std::size_t slotBytes() noexcept;
        explicit PlanningWindowPool(std::uint64_t session, double maximumReferenceSecondsPerTick);
        ~PlanningWindowPool();

        // Bind a fresh pool once, on the sole NRT publisher. The connection's
        // return cells must outlive publication. Only Finish can close a peer
        // upload while the transport is live.
        Status bindPeer(window_transport::Returns &returns, const TrajectoryLimits &limits);
        std::expected<Handle, Failure> reservePeer(const window_transport::Reserve &request);
        Status stagePeer(const window_transport::Upload &upload);
        Status finishPeer(const window_transport::Finish &request, std::uint64_t consumed);
        bool pollPeer(Disposition &result, Progress *through = nullptr) noexcept;

        // Single NRT writer. Retain immutable associations independently of the
        // slot until the ordered disposition is consumed. Cancellation is
        // synchronous on this thread, after the last stage call has returned.
        std::expected<Handle, Failure> reserve(std::shared_ptr<const PlannedExecution> plan, Identity id);
        Status stage(Handle handle, unsigned index);
        Status commit(Handle handle, const TrajectoryPlanner &planner);
        Status cancel(Handle handle) noexcept;
        bool hasTickets() const noexcept;
        void closeWriter() noexcept;
        bool returned(Handle handle) const noexcept;
        bool poll(Disposition &result, std::shared_ptr<const PlannedExecution> &associations) noexcept;

        // Single consumer. Service at most one ordered commit per call.
        // Activation here grants read ownership only. No execution or effects.
        std::optional<Status> admit(const Boundary &boundary) noexcept;
        std::optional<Handle> ready() const noexcept { return m_ready; }
        const Descriptor *readyDescriptor() const noexcept {
            return m_ready ? &m_slots[m_ready->slot].descriptor : nullptr;
        }
        Status activate(Handle handle, const Boundary &boundary) noexcept;
        const Descriptor *active(Handle handle) const noexcept;
        const PlanChunk *chunk(Handle handle, unsigned index) const noexcept;
        // Close a deferred moving submission at the fork without consuming
        // any newly submitted work during advancement.
        void rejectDeferred() noexcept;
        bool revoke(Handle handle) noexcept;
        bool retire(Handle handle, Cursor cursor) noexcept;
        void drainAfterWriterClosed(Cursor cursor) noexcept;

    private:
        friend class WindowPlanningCoordinator;
        // NRT preflight on an immutable verified candidate. The result is
        // the normal suffix needed to check the next moving seam.
        static std::expected<Work, std::string> measure(const PlannedExecution &plan, double tick,
            Work predecessor, unsigned chunks, unsigned markers);

        struct Slot {
            std::array<PlanChunk, CHUNKS> chunks;
            Descriptor descriptor{};
            std::atomic<std::uint64_t> returned{0};
            std::atomic<std::uint64_t> activated{0};
        };
        struct Ticket {
            Handle handle;
            std::shared_ptr<const PlannedExecution> plan;

            bool occupied() const noexcept { return handle.generation != 0; }
        };

        const std::uint64_t m_session;
        const double m_tick;
        std::unique_ptr<Slot[]> m_slots;
        SpscChannel<Handle, SLOTS> m_ingress;
        // Two transactions with admission, activation and final disposition
        // reserved before submission. No return depends on draining replies.
        struct Report {
            Disposition disposition;
            Progress through;
        };
        SpscChannel<Report, 8> m_replies;

        // Writer only.
        struct Peer;
        std::unique_ptr<Peer> m_peer;
        std::expected<Handle, Failure> reserveSlot(const window_transport::Reserve &request, std::shared_ptr<const PlannedExecution> plan);
        Status publish(Handle handle, const PacketVerificationPolicy &policy);
        void discardWriter() noexcept;
        bool popDisposition(Disposition &result, std::shared_ptr<const PlannedExecution> *associations, Progress *through = nullptr) noexcept;

        std::array<Ticket, SLOTS> m_tickets{};
        std::array<std::uint64_t, SLOTS> m_issued{};
        std::optional<Handle> m_pending;
        Ticket *m_writer = nullptr;
        std::bitset<CHUNKS> m_written;
        EpochId m_epoch = 0;
        std::uint64_t m_lastWindow = 0;
        ChunkId m_lastChunk = 0;
        SpanId m_lastSpan = 0;
        ExecutionMarkerId m_lastMarker = 0;
        std::atomic<bool> m_closed{false};

        friend class ProductionExecutorCore;
        friend class window_transport::PeerBridge;
        // The peer may reject a failure only while it owns the failure
        // ticket. The servo can sample that sequence during other reports.
        std::atomic<std::uint64_t> m_failures{0};

        // Consumer only. Capture dependencies before publishing each record.
        std::uint64_t m_serviceEvents = 0;
        std::uint64_t m_routes = 0;
        std::uint64_t m_dispositions = 0;

        Progress progress() const noexcept {
            return {m_serviceEvents, m_routes, m_dispositions, m_failures.load(std::memory_order_acquire)};
        }

        std::optional<Handle> m_deferred;
        std::optional<Handle> m_ready;
        std::optional<Handle> m_active;

        Status validate(const Boundary &boundary, const Descriptor &descriptor) const noexcept;
        void report(Handle handle, Status status, Cursor cursor) noexcept;
        void release(Handle handle, Status status, Cursor cursor) noexcept;
    };
}
