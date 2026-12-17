#include "machine/WindowPeerBridge.h"

#include <stdexcept>

namespace ngc::window_transport {
#ifdef NGC_IPC_TEST_PEER
    bool deferTestFence(const ExecutionEpochFence &fence) noexcept;
    bool deferTestLatch(const WindowFailureReply &reply) noexcept;
#endif

    PeerBridge::PeerBridge(ProductionExecutorCore &core, Channels &channels, const Handshake &offer, const TrajectoryLimits &limits)
        : m_windows(core.m_sharedWindows ? *core.m_windowStorage : throw std::invalid_argument("shared window core required")),
          m_core(core), m_channels(channels), m_snapshots(channels.snapshots) {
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

    bool PeerBridge::forwardFence() noexcept {
        // Acquire before draining. Keep the exact seal even when other
        // channels are blocked or later protective demand changes state.
        ProductionExecutorCore::WindowRuntime::FenceReport report;
        if (!m_fence && m_windows.pollFenceReport(report)) {
            if (report.through.exhausted() || report.fence.session != m_windows.sessionId || !report.fence.epoch) {
                return false;
            }
            m_fence = Ordered<ExecutionEpochFence>{report.through, report.fence};
        }
#ifdef NGC_IPC_TEST_PEER
        if (m_fence && deferTestFence(m_fence->value)) {
            return true;
        }
#endif
        if (m_fence && ipcTryPush(m_channels.fences, *m_fence)) {
            m_fence.reset();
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
        if (!m_disposition && m_windows.pool.pollPeer(record.value, &record.through)) {
            m_disposition = record;
        }
        if (m_disposition) {
            if (m_disposition->through.exhausted() || m_disposition->through.dispositions != m_sent.dispositions || m_sent.dispositions >= UINT64_MAX - 1) {
                return false;
            }
            if (ipcTryPush(m_channels.dispositions, *m_disposition)) {
                ++m_sent.dispositions;
                m_disposition.reset();
            }
        }

        return true;
    }

    bool PeerBridge::serviceFailure() noexcept {
        // The failure ticket is independent of ordinary requests, including
        // a Finish waiting for its last packet or a blocked publication reply.
        if (!m_closed && !m_failureReply && !m_windows.outstandingFailure) {
            WindowFailureRequest request;
            if (ipcTryPop(m_channels.failures, request)) {
                const auto epoch = request.target.epoch;
                const bool fresh = request.request > m_lastFailure;
                if (fresh) {
                    m_lastFailure = request.request;
                }
                // Epoch-wide errors have no candidate predecessor. Leave
                // branch selection and candidate freshness to the servo.
                const bool malformed = request.target.scope == WindowFailureScope::Epoch && request.target.predecessor;
                if (!fresh || malformed || !authorized(epoch) || !m_windows.submitFailure(request)) {
                    const WindowFailureReply rejected{epoch, request.request, WindowFailureStatus::Stale, 0, 0, {}};
                    // A transport rejection has no selected execution effects.
                    if (m_sent.failures >= UINT64_MAX - 1) {
                        return false;
                    }
                    m_windows.pool.m_failures.store(m_sent.failures + 1, std::memory_order_release);
                    m_failureReply = Ordered<WindowFailureReply>{{0, 0, 0, m_sent.failures}, rejected};
                }
            }
        }

        ProductionExecutorCore::WindowRuntime::FailureReport report;
        if (!m_failureReply && m_windows.pollFailureReport(report)) {
            if (report.through.exhausted() || report.through.failures != m_sent.failures) {
                return false;
            }
            if (report.reply.status == WindowFailureStatus::Latched) {
                m_latchedEpoch = report.reply.epoch;
            }
            m_failureReply = Ordered<WindowFailureReply>{report.through, report.reply};
        }
        if (m_failureReply) {
            if (m_sent.failures >= UINT64_MAX - 1) {
                return false;
            }
#ifdef NGC_IPC_TEST_PEER
            if (deferTestLatch(m_failureReply->value)) {
                return true;
            }
#endif
            if (ipcTryPush(m_channels.failureReplies, *m_failureReply)) {
                ++m_sent.failures;
                m_failureReply.reset();
            }
        }

        return true;
    }

    bool PeerBridge::authorized(EpochId epoch) const noexcept {
        return epoch != m_latchedEpoch && !m_windows.outstandingFailure && !m_failureReply
            && m_windows.ownership() == WindowOwnership::Windows && m_windows.ownedEpoch == epoch
            && m_windows.registered.load(std::memory_order_acquire) == epoch && m_windows.publicationAllowed(epoch);
    }

    void PeerBridge::respond(Status status, Pool::Handle handle, Progress through) {
        const auto &r = *m_request;
        m_reply = Ordered<Reply>{through, {r.session, r.request, r.epoch, status, handle, m_windows.ownership()}};
        m_request.reset();
        m_handoff = false;
    }

    bool PeerBridge::abandonLegacy(EpochId epoch) noexcept {
        return epoch && (m_windows.closed(epoch) || m_windows.closing.load(std::memory_order_acquire) == epoch)
            && advance(m_abandoned);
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
        if (ingress.legacyItems > UINT64_MAX - m_abandoned) {
            m_failed = true;
            return;
        }
        if (r.legacyItemsThrough > ingress.legacyItems + m_abandoned || r.controlsThrough > ingress.controls) {
            return;
        }
        const auto epoch = r.epoch;
        if (const auto *registration = std::get_if<Registration>(&r.operation)) {
            if (registration->previous != m_core.m_lastPublishedDemandGeneration.load(std::memory_order_acquire)) {
                return respond(Status::Stale);
            }

            if (m_fence) {
                return respond(Status::Busy);
            }

            return respond(m_windows.registerEpoch(epoch, registration->previous) ? Status::Ok : Status::Busy);
        }
        if (std::holds_alternative<CancelRegistration>(r.operation)) {
            if (m_windows.ownership() != WindowOwnership::Legacy || m_windows.registered.load(std::memory_order_acquire) != epoch
                    || m_core.m_lastPublishedDemandGeneration.load(std::memory_order_acquire) != m_windows.precedingDemand.load(std::memory_order_relaxed)) {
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
            // Acquiring Finish orders every preceding upload. The sole
            // writer cannot send another packet until we acknowledge it.
            const auto pending = ipcPending(m_channels.uploads);
            if (m_consumed > finish->uploadedThrough || finish->uploadedThrough - m_consumed != pending) {
                return respond(Status::Invalid, m_writer);
            }
            if (pending) {
                return;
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
                if (m_route || m_disposition || m_failureReply || !m_windows.requestLegacy(epoch, leave.completedSupply)) {
                    return respond(Status::Busy);
                }
            }
            m_handoff = true;
        }
        const auto owner = m_windows.ownership();
        if (owner == WindowOwnership::Entering || owner == WindowOwnership::Leaving) {
            return;
        }
        const auto through = m_windows.handoff;
        if (through.exhausted()) {
            m_failed = true;
            return;
        }
        const auto expected = entering ? WindowOwnership::Windows : WindowOwnership::Legacy;

        respond(owner == expected ? Status::Ok : Status::Busy, {}, through);
    }

    bool PeerBridge::service(Ingress ingress) {
        if (m_failed || !forwardFence() || !forward() || !serviceFailure()) {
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
        if (m_failed || !mirror()) {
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
        // The servo has relinquished its end of the channels. Resolve an
        // unconsumed request or a latched route without claiming rest.
        WindowFailureRequest request;
        if (m_windows.requests.tryPop(request)) {
            m_windows.failure = request;
        }
        if (m_windows.failure) {
            m_core.reportWindowFailure(WindowFailureStatus::Interrupted);
        }
        m_quiescent = true;
        if (!mirror()) {
            m_failed = true;
        }
    }

    bool PeerBridge::drained() const noexcept {
        return m_quiescent && !m_failed && !m_fence && m_windows.fences.empty() && !m_reply && !m_route && !m_disposition
            && !m_failureReply && !m_windows.outstandingFailure
            && !m_windows.pool.hasTickets() && m_windows.events.empty();
    }
}
