#pragma once

#include "machine/ProductionExecutorCore.h"
#include "machine/WindowTransport.h"

namespace ngc::window_transport {
    // One NRT owner for a fresh session core and one connection. The host
    // services demand independently. Count only ingress accepted by the core.
    class PeerBridge {
    public:
        struct Ingress {
            Sequence serviceItems = 0;
            Sequence controls = 0;
        };

        PeerBridge(ProductionExecutorCore &core, Channels &channels, const Handshake &offer, const TrajectoryLimits &limits);
        ~PeerBridge() { closeWriter(); }
        PeerBridge(const PeerBridge &) = delete;
        PeerBridge &operator=(const PeerBridge &) = delete;

        // At most one record per channel per pass, plus both return cells.
        // False indicates a terminal transport error, never ordinary pressure.
        bool service(Ingress ingress);
        // Stop may seal before the host can publish a queued service item.
        // Consume its wire index without generating a core event.
        bool abandonService(EpochId epoch) noexcept;
        void closeWriter() noexcept;
        // After the last core access only. Continue output service while
        // connected. A lost connection may discard undelivered records.
        void quiesce() noexcept;
        bool drained() const noexcept;

    private:
        using Status = Pool::Status;
        ProductionExecutorCore::WindowRuntime &m_windows;
        ProductionExecutorCore &m_core;
        Channels &m_channels;
        SharedLatestValueProducer<WindowSnapshot> m_snapshots;
        std::unique_ptr<Upload> m_packet = std::make_unique<Upload>();
        std::array<Pool::Handle, Pool::SLOTS> m_returns{};
        Pool::Handle m_writer{};
        EpochId m_epoch = 0;
        Status m_writeError = Status::Ok;
        Sequence m_consumed = 0;
        Sequence m_abandoned = 0;
        Sequence m_lastRequest = 0;
        Sequence m_lastFailure = 0;
        EpochId m_latchedEpoch = 0;
        std::optional<Ordered<WindowFailureReply>> m_failureReply;
        Progress m_sent{};
        std::optional<Ordered<ExecutionEpochFence>> m_fence;
        std::optional<Request> m_request;
        std::optional<Ordered<Reply>> m_reply;
        std::optional<WindowEvent> m_route;
        std::optional<Ordered<Pool::Disposition>> m_disposition;
        bool m_handoff = false;
        bool m_closed = false;
        bool m_quiescent = false;
        bool m_failed = false;

        bool mirror() noexcept;
        bool forwardFence() noexcept;
        bool forward() noexcept;
        bool serviceFailure() noexcept;
        void dispatch(Ingress ingress);
        void respond(Status status, Pool::Handle handle = {}, Progress through = {});
        bool authorized(EpochId epoch) const noexcept;
    };
}
