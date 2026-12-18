#pragma once

#include "machine/WindowTransport.h"

namespace ngc::window_transport {
    // Sole NRT publisher for one mapping. Posting Ok means queued only.
    // Apply each delivery before servicing again, including service events
    // supplied by the host. Demand and emergency stop bypass this endpoint.
    class FrontendProxy {
    public:
        using Plan = std::shared_ptr<const PlannedExecution>;
        using Status = Pool::Status;
        struct Disposition {
            Pool::Disposition value;
            Plan associations;
        };
        using Delivery = std::variant<std::monostate, Reply, Disposition, WindowEvent, WindowFailureReply, ExecutionEpochFence>;

        FrontendProxy(Channels &channels, Connection expected, const Handshake &peer);
        FrontendProxy(const FrontendProxy &) = delete;
        FrontendProxy &operator=(const FrontendProxy &) = delete;

        // Absolute connection counts. Include ingress still pending at the peer.
        struct Ingress {
            Sequence serviceItems;
            Sequence controls;
        };
        Status registerEpoch(EpochId epoch, DemandGeneration previous, Ingress ingress);
        Status cancelRegistration();
        Status enter(Ingress ingress);
        Status leave(Sequence completedSupply = 0);
        Pool::Failure reserve(Plan plan, Pool::Identity id);
        Status stage(Pool::Handle handle, unsigned index);
        Status finish(Pool::Handle handle, bool cancel);
        std::expected<Sequence, Status> requestFailure(WindowFailureTarget target);

        // One lookahead per channel, both returns, at most one delivery.
        // An error invalidates the connection. Empty delivery means retry.
        std::optional<Delivery> service(Sequence serviceDelivered);
        bool snapshot(WindowSnapshot &value);
        bool returned(Pool::Handle handle) const;
        bool drained() const;
        bool sealed() const { return m_epoch && m_epoch == m_sealedEpoch; }
        void disconnect();

    private:
        enum class Phase { Writing, Submitted, Admitted, Activated };
        struct Ticket {
            Plan plan;
            Pool::Identity id{};
            Pool::Handle handle{};
            Phase phase = Phase::Writing;
        };

        Channels &m_channels;
        const Sequence m_session;
        SharedLatestValueConsumer<WindowSnapshot> m_snapshots;
        bool m_connected = true;
        EpochId m_epoch = 0;
        EpochId m_lastEpoch = 0;
        Sequence m_lastWindow = 0;
        WindowOwnership m_owner = WindowOwnership::Service;
        Ingress m_ingress{};
        Progress m_delivered{};
        Sequence m_requests = 0;
        Sequence m_failures = 0;
        Sequence m_uploaded = 0;
        bool m_failurePending = false;
        bool m_latched = false;
        bool m_failedRest = false;
        EpochId m_sealedEpoch = 0;
        std::array<Ticket, Pool::SLOTS> m_tickets{};
        std::array<Sequence, Pool::SLOTS> m_issued{};
        std::array<Sequence, Pool::SLOTS> m_acquired{};
        Ticket *m_writer = nullptr;
        std::bitset<Pool::CHUNKS> m_written;
        std::unique_ptr<Upload> m_packet = std::make_unique<Upload>();
        std::optional<Request> m_request;
        std::optional<Ordered<Reply>> m_reply;
        std::optional<Ordered<Pool::Disposition>> m_disposition;
        std::optional<WindowEvent> m_route;
        std::optional<Ordered<WindowFailureReply>> m_failure;
        std::optional<Ordered<ExecutionEpochFence>> m_fence;

        bool open() const;
        bool idleWriter() const;
        Status post(EpochId epoch, decltype(Request::operation) operation, Ingress ingress);
        bool acknowledge(const Reply &reply);
        bool accept(const Pool::Disposition &value, Ticket &ticket);
        std::optional<Delivery> deliver();
    };
}
