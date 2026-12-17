#include "machine/WindowFrontendProxy.h"

#include <algorithm>
#include <stdexcept>

#include "machine/TrajectoryPlanner.h"

namespace ngc::window_transport {
    using Status = Pool::Status;

    FrontendProxy::FrontendProxy(Channels &channels, Connection expected, const Handshake &peer)
        : m_channels(channels), m_session(expected.session), m_snapshots(channels.snapshots) {
        if (expected.mode != Mode::Shared || !accepts(peer, expected, true)) {
            throw std::invalid_argument("incompatible window frontend connection");
        }
    }

    bool FrontendProxy::open() const {
        return m_connected && m_epoch && m_epoch != m_sealedEpoch && !m_failurePending && !m_latched;
    }

    bool FrontendProxy::idleWriter() const {
        return !m_request && !m_failurePending && std::ranges::none_of(m_tickets, [](const Ticket &t) { return t.plan != nullptr; });
    }

    bool FrontendProxy::drained() const {
        return m_connected && m_epoch && m_epoch == m_sealedEpoch && !m_fence && m_owner == WindowOwnership::Legacy
            && idleWriter() && m_acquired == m_issued && !m_route && !m_disposition && !m_failure;
    }

    Status FrontendProxy::post(EpochId epoch, decltype(Request::operation) operation, Ingress ingress) {
        if (!m_connected) {
            return Status::Closed;
        }
        if (m_request) {
            return Status::Busy;
        }
        if (!epoch || ingress.legacyItems < m_ingress.legacyItems || ingress.controls < m_ingress.controls) {
            return Status::Invalid;
        }
        if (m_requests == UINT64_MAX) {
            // Neither cancellation nor ownership handoff can post again.
            disconnect();
            return Status::Exhausted;
        }
        const Request request{m_session, m_requests + 1, epoch, ingress.legacyItems, ingress.controls, operation};
        if (!ipcTryPush(m_channels.requests, request)) {
            return Status::Busy;
        }
        m_request = request;
        m_ingress = ingress;
        ++m_requests;

        return Status::Ok;
    }

    Status FrontendProxy::registerEpoch(EpochId epoch, DemandGeneration previous, Ingress ingress) {
        if (epoch <= m_lastEpoch) {
            return Status::Stale;
        }
        if (!m_connected) {
            return Status::Closed;
        }
        if (m_epoch && !drained()) {
            return Status::Busy;
        }

        return post(epoch, Registration{previous}, ingress);
    }

    Status FrontendProxy::cancelRegistration() {
        if (!open() || m_owner != WindowOwnership::Legacy) {
            return Status::Stale;
        }

        return post(m_epoch, CancelRegistration{}, m_ingress);
    }

    Status FrontendProxy::enter(Ingress ingress) {
        if (!open() || m_owner != WindowOwnership::Legacy) {
            return Status::Stale;
        }

        return post(m_epoch, Enter{}, ingress);
    }

    Status FrontendProxy::leave(Sequence completedSupply) {
        if (m_owner != WindowOwnership::Windows) {
            return Status::Stale;
        }
        if (!idleWriter()) {
            return Status::Busy;
        }

        return post(m_epoch, Leave{completedSupply}, m_ingress);
    }

    Pool::Failure FrontendProxy::reserve(Plan plan, Pool::Identity id) {
        if (!open() || m_owner != WindowOwnership::Windows || id.epoch != m_epoch || id.window <= m_lastWindow) {
            return {Status::Stale};
        }
        const auto free = std::ranges::find_if(m_tickets, [](const Ticket &ticket) { return !ticket.plan; });
        const auto pending = [](const Ticket &ticket) { return ticket.plan && ticket.phase != Phase::Activated; };
        if (m_request || free == m_tickets.end() || std::ranges::any_of(m_tickets, pending)) {
            return {Status::Busy};
        }
        if (!plan) {
            return {Status::Invalid};
        }
        const auto request = describe(*plan, id);
        if (!request) {
            return request.error();
        }

        const auto status = post(m_epoch, *request, m_ingress);
        if (status == Status::Ok) {
            *free = {std::move(plan), id};
            m_writer = &*free;
            m_written.reset();
        }

        return {status};
    }

    Status FrontendProxy::stage(Pool::Handle handle, unsigned index) {
        if (!open() || !m_writer || !handle.generation || m_writer->handle != handle) {
            return Status::Stale;
        }
        if (m_request) {
            return Status::Busy;
        }
        const auto &plan = *m_writer->plan;
        const auto &stop = plan.window->alternative;
        if (index >= plan.items.size() + (stop ? stop->chunks.size() : 0)) {
            return Status::Invalid;
        }
        if (m_written[index]) {
            return Status::Duplicate;
        }
        if (m_uploaded == UINT64_MAX) {
            return Status::Exhausted;
        }
        m_packet->handle = handle;
        m_packet->index = index;
        m_packet->chunk = index < plan.items.size() ? std::get<PlanChunk>(plan.items[index]) : stop->chunks[index - plan.items.size()];
        if (!ipcTryPush(m_channels.uploads, *m_packet)) {
            return Status::Busy;
        }
        ++m_uploaded;
        m_written.set(index);

        return Status::Ok;
    }

    Status FrontendProxy::finish(Pool::Handle handle, bool cancel) {
        if (!m_writer || !handle.generation || m_writer->handle != handle || (!cancel && !open())) {
            return Status::Stale;
        }
        const auto &plan = *m_writer->plan;
        const auto &stop = plan.window->alternative;
        if (!cancel && m_written.count() != plan.items.size() + (stop ? stop->chunks.size() : 0)) {
            return Status::Incomplete;
        }

        return post(m_epoch, Finish{handle, m_uploaded, cancel}, m_ingress);
    }

    std::expected<Sequence, Status> FrontendProxy::requestFailure(WindowFailureTarget target) {
        if (m_failurePending || (m_request && std::holds_alternative<Leave>(m_request->operation))) {
            return std::unexpected(Status::Busy);
        }
        if (!open() || target.epoch != m_epoch || m_owner != WindowOwnership::Windows) {
            return std::unexpected(Status::Stale);
        }
        if (m_failures == UINT64_MAX) {
            return std::unexpected(Status::Exhausted);
        }
        if (!ipcTryPush(m_channels.failures, {target, m_failures + 1})) {
            return std::unexpected(Status::Busy);
        }
        m_failurePending = true;

        return ++m_failures;
    }

    bool FrontendProxy::returned(Pool::Handle handle) const {
        return m_connected && m_channels.returns.valid(m_session, handle) && m_acquired[handle.slot] >= handle.generation;
    }

    bool FrontendProxy::snapshot(WindowSnapshot &value) {
        return m_connected && m_epoch && m_snapshots.consumeLatest(value) && value.execution.epoch == m_epoch;
    }

    bool FrontendProxy::acknowledge(const Reply &reply) {
        const auto &op = m_request->operation;
        const bool ok = reply.status == Status::Ok;
        auto owner = m_owner;
        if (ok && std::holds_alternative<Enter>(op)) {
            owner = WindowOwnership::Windows;
        } else if (ok && std::holds_alternative<Leave>(op)) {
            owner = WindowOwnership::Legacy;
        }
        if (reply.owner != owner || (!ok && std::holds_alternative<Registration>(op) && m_fence)) {
            return false;
        }
        m_owner = owner;
        const auto handle = reply.handle;
        if (std::holds_alternative<Reserve>(op)) {
            if (!ok) {
                *m_writer = {};
                m_writer = nullptr;

                return handle == Pool::Handle{};
            }
            if (!m_channels.returns.valid(m_session, handle) || m_issued[handle.slot] != handle.generation - 1
                    || m_acquired[handle.slot] != handle.generation - 1) {
                return false;
            }
            m_issued[handle.slot] = handle.generation;
            m_writer->handle = handle;
            m_lastWindow = m_writer->id.window;
        } else if (const auto *finish = std::get_if<Finish>(&op)) {
            if (handle != finish->handle) {
                return false;
            }
            if (ok) {
                if (finish->cancel) {
                    *m_writer = {};
                } else {
                    m_writer->phase = Phase::Submitted;
                }
                m_writer = nullptr;
            }
        } else if (handle != Pool::Handle{}) {
            return false;
        } else if (ok && std::holds_alternative<Registration>(op)) {
            m_epoch = m_lastEpoch = reply.epoch;
            m_lastWindow = 0;
            m_latched = false;
            m_failedRest = false;
        } else if (ok && std::holds_alternative<CancelRegistration>(op)) {
            m_epoch = 0;
        }

        return true;
    }

    bool FrontendProxy::accept(const Pool::Disposition &value, Ticket &ticket) {
        if (value.status == Status::Ok && ticket.phase == Phase::Submitted) {
            ticket.phase = Phase::Admitted;
        } else if (value.status == Status::Activated && ticket.phase == Phase::Admitted) {
            ticket.phase = Phase::Activated;
        } else if (ticket.phase == Phase::Activated && value.status == Status::Retired) {
            ticket = {};
        } else if ((ticket.phase == Phase::Submitted || ticket.phase == Phase::Admitted)
                && (value.status == Status::Revoked || value.status == Status::Stale || value.status == Status::ProtocolFault
                    || value.status == Status::Discontinuity || value.status == Status::WorkCapacity)) {
            ticket = {};
        } else {
            return false;
        }

        return true;
    }

    namespace {
        template<typename T>
        void acquire(auto &ring, std::optional<T> &pending) {
            T value;
            if (!pending && ipcTryPop(ring, value)) {
                pending = value;
            }
        }

        bool countDelivery(Sequence &count) {
            return advance(count) && count != UINT64_MAX;
        }
    }

    std::optional<FrontendProxy::Delivery> FrontendProxy::service(Sequence legacyDelivered) {
        if (!m_connected) {
            return std::nullopt;
        }
        // Acquire the seal first, even if its dependencies are still at the
        // peer. Storage returns never depend on any delivery counter.
        if (!m_fence) {
            acquire(m_channels.fences, m_fence);
            if (m_fence) {
                const bool registering = m_request && std::holds_alternative<Registration>(m_request->operation);
                const auto &seal = m_fence->value;
                if (seal.session != m_session || seal.epoch <= m_sealedEpoch || seal.epoch != (registering ? m_request->epoch : m_epoch)
                        || m_fence->through.exhausted()) {
                    disconnect();
                    return std::nullopt;
                }
                m_sealedEpoch = seal.epoch;
            }
        }
        for (unsigned slot = 0; slot < Pool::SLOTS; ++slot) {
            const Pool::Handle handle{m_session, slot, m_issued[slot]};
            if (m_issued[slot] != m_acquired[slot] && m_channels.returns.acquire(m_session, handle)) {
                m_acquired[slot] = handle.generation;
            }
        }
        acquire(m_channels.replies, m_reply);
        acquire(m_channels.dispositions, m_disposition);
        acquire(m_channels.failureReplies, m_failure);
        acquire(m_channels.routes, m_route);

        if (legacyDelivered >= m_delivered.legacy && legacyDelivered != UINT64_MAX) {
            m_delivered.legacy = legacyDelivered;
            if (auto result = deliver()) {
                return result;
            }
        }
        disconnect();

        return std::nullopt;
    }

    std::optional<FrontendProxy::Delivery> FrontendProxy::deliver() {
        const bool registering = m_request && std::holds_alternative<Registration>(m_request->operation);
        if (m_reply) {
            const auto reply = m_reply->value;
            if (!m_request || reply.session != m_session || reply.epoch != m_request->epoch
                    || reply.request != m_request->request || m_reply->through.exhausted()) {
                return std::nullopt;
            }
            if (m_delivered.covers(m_reply->through)) {
                if (!acknowledge(reply)) {
                    return std::nullopt;
                }
                m_request.reset();
                m_reply.reset();

                return reply;
            }
        }

        if (m_disposition) {
            const auto &d = m_disposition->value;
            const auto ticket = std::ranges::find(m_tickets, d.handle, &Ticket::handle);
            const auto through = m_disposition->through;
            if (through.exhausted() || through.dispositions != m_delivered.dispositions
                    || ticket == m_tickets.end() || !ticket->plan || d.id != ticket->id || !d.handle.generation) {
                return std::nullopt;
            }
            // An early disposition may overtake its Finish acknowledgement.
            if (ticket->phase != Phase::Writing && m_delivered.covers(through)) {
                Disposition result{d, ticket->plan};
                if (!accept(d, *ticket) || !countDelivery(m_delivered.dispositions)) {
                    return std::nullopt;
                }
                m_disposition.reset();

                return result;
            }
        }
        if (m_failure) {
            const auto reply = m_failure->value;
            const auto through = m_failure->through;
            if (!m_failurePending || reply.request != m_failures || reply.epoch != m_epoch
                    || through.exhausted() || through.failures != m_delivered.failures) {
                return std::nullopt;
            }
            if (m_delivered.covers(through)) {
                using Result = WindowFailureStatus;
                if ((reply.status == Result::AtRest && !m_latched)
                        || (m_latched && reply.status != Result::AtRest && reply.status != Result::Interrupted)
                        || !countDelivery(m_delivered.failures)) {
                    return std::nullopt;
                }
                m_failurePending = reply.status == Result::Latched;
                m_latched = reply.status != Result::Stale;
                m_failedRest = reply.status == Result::AtRest;
                m_failure.reset();

                return reply;
            }
        }
        if (m_route) {
            const auto event = *m_route;
            const auto ticket = std::ranges::find_if(m_tickets, [&](const Ticket &t) {
                return t.plan && t.id.window == event.window && t.id.epoch == event.epoch;
            });
            if (ticket == m_tickets.end()) {
                return std::nullopt;
            }
            if (ticket->phase == Phase::Activated) {
                if (!countDelivery(m_delivered.routes)) {
                    return std::nullopt;
                }
                m_route.reset();

                return event;
            }
        }
        if (m_fence && !registering && m_delivered.covers(m_fence->through)) {
            const auto seal = m_fence->value;
            if ((seal.result == EpochResult::PlanningFailed && (!m_failedRest || !seal.failureRequest || seal.failureRequest != m_failures))
                    || (seal.result != EpochResult::PlanningFailed && seal.failureRequest)) {
                return std::nullopt;
            }
            m_fence.reset();

            return seal;
        }

        return std::monostate{};
    }

    void FrontendProxy::disconnect() {
        m_connected = false;
        m_writer = nullptr;
        m_tickets = {};
        m_request.reset();
        m_reply.reset();
        m_fence.reset();
        m_disposition.reset();
        m_route.reset();
        m_failure.reset();
    }
}
