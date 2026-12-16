#include "machine/WindowPeerBridge.h"

#include <stdexcept>

namespace ngc::window_transport {
    PeerBridge::PeerBridge(ProductionExecutorCore &core, Channels &channels, const Handshake &offer, const TrajectoryLimits &limits)
        : m_windows(core.m_sharedWindows ? *core.m_windowStorage : throw std::invalid_argument("shared window core required")),
          m_demand(core.m_lastPublishedDemandGeneration), m_channels(channels), m_snapshots(channels.snapshots) {
        const Connection expected{m_windows.sessionId, Mode::Shared, m_windows.referencePeriod()};
        if (!accepts(offer, expected, true) || m_windows.ownership() != WindowOwnership::Legacy
                || m_windows.registered.load(std::memory_order_acquire) || m_windows.pool.bindPeer(channels.returns, limits) != Status::Ok) {
            throw std::invalid_argument("incompatible window peer connection");
        }
    }

    bool PeerBridge::mirror() noexcept {
        for (auto &handle : m_returns) {
            if (handle.generation && m_windows.pool.returned(handle)) {
                if (!m_channels.returns.release(m_windows.sessionId, handle)) {
                    return false;
                }
                handle = {};
            }
        }

        return true;
    }

    bool PeerBridge::forward() noexcept {
        WindowSnapshot snapshot;
        if (m_windows.tryTakeWindowSnapshot(snapshot)) {
            m_snapshots.publish(snapshot);
        }

        WindowEvent event;
        if (!m_route && m_windows.tryTakeWindowEvent(event)) {
            m_route = event;
        }
        if (m_route) {
            if (m_sent.routes >= UINT64_MAX - 1) {
                return false;
            }
            if (ipcTryPush(m_channels.routes, *m_route)) {
                ++m_sent.routes;
                m_route.reset();
            }
        }

        Ordered<Pool::Disposition> record{};
        if (!m_disposition && m_windows.pool.pollPeer(record.value, &record.through.routes)) {
            record.through.dispositions = m_sent.dispositions;
            m_disposition = record;
        }
        if (m_disposition) {
            if (m_disposition->through.routes == UINT64_MAX || m_sent.dispositions == UINT64_MAX) {
                return false;
            }
            if (ipcTryPush(m_channels.dispositions, *m_disposition)) {
                ++m_sent.dispositions;
                m_disposition.reset();
            }
        }

        return true;
    }

    bool PeerBridge::authorized(EpochId epoch) const noexcept {
        return m_windows.ownership() == WindowOwnership::Windows && m_windows.ownedEpoch == epoch
            && m_windows.registered.load(std::memory_order_acquire) == epoch && m_windows.publicationAllowed(epoch);
    }

    void PeerBridge::respond(Status status, Pool::Handle handle, Progress through) {
        const auto &r = *m_request;
        m_reply = Ordered<Reply>{through, {r.session, r.request, r.epoch, status, handle, m_windows.ownership()}};
        m_request.reset();
        m_handoff = false;
    }

    void PeerBridge::dispatch(Ingress ingress) {
        if (!m_request) {
            Request request;
            if (!ipcTryPop(m_channels.requests, request)) {
                return;
            }
            m_request = request;
            if (request.session != m_windows.sessionId || request.request <= m_lastRequest) {
                return respond(Status::Stale);
            }
            m_lastRequest = request.request;
            if (!request.epoch) {
                return respond(Status::Invalid);
            }
        }

        const auto &r = *m_request;
        if (r.legacyItemsThrough > ingress.legacyItems || r.controlsThrough > ingress.controls) {
            return;
        }
        const auto epoch = r.epoch;
        if (const auto *registration = std::get_if<Registration>(&r.operation)) {
            if (registration->previous != m_demand.load(std::memory_order_acquire)) {
                return respond(Status::Stale);
            }

            return respond(m_windows.registerEpoch(epoch, registration->previous) ? Status::Ok : Status::Busy);
        }
        if (std::holds_alternative<CancelRegistration>(r.operation)) {
            if (m_windows.ownership() != WindowOwnership::Legacy || m_windows.registered.load(std::memory_order_acquire) != epoch
                    || m_demand.load(std::memory_order_acquire) != m_windows.precedingDemand.load(std::memory_order_relaxed)) {
                return respond(Status::Stale);
            }
            m_windows.cancelRegistration(epoch);

            return respond(Status::Ok);
        }

        if (const auto *reserve = std::get_if<Reserve>(&r.operation)) {
            if (reserve->id.epoch != epoch || !authorized(epoch)) {
                return respond(Status::Stale);
            }
            const auto handle = m_windows.pool.reservePeer(*reserve);
            if (!handle) {
                return respond(handle.error().status);
            }
            m_writer = *handle;
            m_epoch = epoch;
            m_returns[handle->slot] = *handle;
            m_writeError = Status::Ok;

            return respond(Status::Ok, *handle);
        }
        if (const auto *finish = std::get_if<Finish>(&r.operation)) {
            if (epoch != m_epoch || finish->handle != m_writer) {
                return respond(Status::Stale);
            }
            if (m_consumed < finish->uploadedThrough) {
                return;
            }
            if (m_consumed > finish->uploadedThrough) {
                return respond(Status::Invalid, m_writer);
            }
            if (!finish->cancel && !authorized(epoch)) {
                return respond(Status::Stale, m_writer);
            }
            if (!finish->cancel && m_writeError != Status::Ok) {
                return respond(m_writeError, m_writer);
            }
            const auto status = m_windows.pool.finishPeer(*finish, m_consumed);
            if (status == Status::Ok) {
                m_writer = {};
                m_epoch = 0;
            }

            return respond(status, finish->handle);
        }

        const auto entering = std::holds_alternative<Enter>(r.operation);
        if (!m_handoff) {
            if (entering) {
                if (m_windows.registered.load(std::memory_order_acquire) != epoch || !m_windows.requestWindows(epoch)) {
                    return respond(Status::Stale);
                }
            } else {
                const auto &leave = std::get<Leave>(r.operation);
                if (m_route || m_disposition || !m_windows.requestLegacy(epoch, leave.completedSupply)) {
                    return respond(Status::Busy);
                }
            }
            m_handoff = true;
        }
        const auto owner = m_windows.ownership();
        if (owner == WindowOwnership::Entering || owner == WindowOwnership::Leaving) {
            return;
        }
        auto through = m_sent;
        through.legacy = ingress.legacyEvents;
        const auto expected = entering ? WindowOwnership::Windows : WindowOwnership::Legacy;

        respond(owner == expected ? Status::Ok : Status::Busy, {}, through);
    }

    bool PeerBridge::service(Ingress ingress) {
        if (m_failed || !forward()) {
            m_failed = true;
            return false;
        }
        if (!m_closed) {
            if (ipcTryPop(m_channels.uploads, *m_packet)) {
                if (!advance(m_consumed)) {
                    m_failed = true;
                    return false;
                }
                const auto status = m_windows.pool.stagePeer(*m_packet);
                if (status != Status::Ok && m_packet->handle == m_writer && m_writeError == Status::Ok) {
                    m_writeError = status;
                }
            }
            if (!m_reply) {
                dispatch(ingress);
            }
        }
        if (!mirror()) {
            m_failed = true;
            return false;
        }
        if (m_reply && ipcTryPush(m_channels.replies, *m_reply)) {
            m_reply.reset();
        }

        return true;
    }

    void PeerBridge::closeWriter() noexcept {
        m_closed = true;
        m_request.reset();
        m_windows.pool.closeWriter();
        if (!mirror()) {
            m_failed = true;
        }
    }

    void PeerBridge::quiesce() noexcept {
        closeWriter();
        m_windows.pool.drainAfterWriterClosed(m_windows.cursor);
        m_quiescent = true;
        if (!mirror()) {
            m_failed = true;
        }
    }

    bool PeerBridge::drained() const noexcept {
        return m_quiescent && !m_failed && !m_reply && !m_route && !m_disposition
            && !m_windows.pool.hasTickets() && m_windows.events.empty();
    }
}
