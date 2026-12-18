#include "machine/WindowFrontendBackend.h"

namespace ngc::window_transport {
    using Status = Pool::Status;

    PublishResult FrontendBackend::tryPublish(const ExecutionItem &item) noexcept {
        const auto epoch = std::visit([](const auto &value) { return value.epoch; }, item);
        const bool live = m_registration == Status::Ok && !deliveryDrained();
        if (std::holds_alternative<PlanChunk>(item) || (live && !std::holds_alternative<TriggeredMove>(item))
                || m_lost || m_owner != WindowOwnership::Service || m_registration == Status::Pending
                || (live ? epoch != m_epoch || sealed() : epoch <= m_epoch)) {
            return PublishResult::Invalid;
        }
        const auto result = m_service.tryPublish(item);
        if (result == PublishResult::Published && !advance(m_ingress.serviceItems)) {
            m_lost = true;
        }

        return result;
    }

    SubmitResult FrontendBackend::trySubmit(const ControlRequest &request) noexcept {
        // A control refused by the registered core would otherwise pin
        // the peer's pending control and every subsequent entry request.
        if (m_lost || m_owner != WindowOwnership::Service || m_registration == Status::Pending
                || (m_registration == Status::Ok && !deliveryDrained() && !std::holds_alternative<FaultResetRequest>(request))) {
            return SubmitResult::Full;
        }
        const auto result = m_service.trySubmit(request);
        if (result == SubmitResult::Submitted && !advance(m_ingress.controls)) {
            m_lost = true;
        }

        return result;
    }

    bool FrontendBackend::tryTakeEvent(ExecutionEvent &event) noexcept {
        if (m_lost || !m_service.tryTakeEvent(event)) {
            return false;
        }
        if (std::holds_alternative<BackendUnavailable>(event) || !advance(m_events)) {
            disconnect();
        }

        return true;
    }

    Sequence FrontendBackend::registerEpoch(EpochId epoch, DemandGeneration previous) noexcept {
        if (m_lost || !epoch || epoch <= m_epoch || m_operation != Operation::None || m_registration == Status::Pending) {
            return 0;
        }
        m_epoch = epoch;
        m_previous = previous;
        m_registration = Status::Pending;

        return m_connection.session;
    }

    void FrontendBackend::cancelRegistration(EpochId epoch) noexcept {
        if (epoch == m_epoch && m_proxy.cancelRegistration() == Status::Ok) {
            m_operation = Operation::CancelRegistration;
            m_registration = Status::Pending;
        } else {
            disconnect();
        }
    }

    bool FrontendBackend::requestWindows(EpochId epoch) noexcept {
        if (epoch != m_epoch || m_proxy.enter(m_ingress) != Status::Ok) {
            return false;
        }
        m_operation = Operation::Enter;
        m_owner = WindowOwnership::Entering;

        return true;
    }

    bool FrontendBackend::releaseWindows(EpochId epoch, Sequence completedSupply) noexcept {
        if (epoch != m_epoch || m_proxy.leave(completedSupply) != Status::Ok) {
            return false;
        }
        m_operation = Operation::Leave;
        m_owner = WindowOwnership::Leaving;

        return true;
    }

    Sequence FrontendBackend::requestFailure(WindowFailureTarget target) noexcept {
        return m_proxy.requestFailure(target).value_or(0);
    }

    std::expected<Pool::Handle, Pool::Failure> FrontendBackend::reserve(Plan plan, Pool::Identity id) {
        auto result = m_proxy.reserve(std::move(plan), id);
        if (result.status == Status::Ok) {
            m_operation = Operation::Reserve;
            result.status = Status::Pending;
        }

        return std::unexpected(result);
    }

    Status FrontendBackend::finish(Pool::Handle handle, bool cancel) {
        const auto status = m_proxy.finish(handle, cancel);
        if (status != Status::Ok) {
            return status;
        }
        m_operation = cancel ? Operation::Cancel : Operation::Commit;

        return Status::Pending;
    }

    bool FrontendBackend::acknowledge(const Reply &reply) {
        if (reply.status == Status::Pending) {
            return false;
        }

        switch (std::exchange(m_operation, Operation::None)) {
            case Operation::Register:
                if (reply.status != Status::Busy) {
                    m_registration = reply.status;
                }
                break;
            case Operation::CancelRegistration:
                // A protective demand can invalidate cancellation. The
                // registered epoch then retains its ordinary fence obligation.
                m_registration = reply.status == Status::Stale ? Status::Ok : Status::Closed;
                return reply.status == Status::Ok || reply.status == Status::Stale;
            case Operation::Enter:
            case Operation::Leave:
                m_owner = reply.owner;
                return reply.status == Status::Ok || reply.status == Status::Busy || reply.status == Status::Stale;
            case Operation::Reserve:
            case Operation::Commit:
            case Operation::Cancel:
                m_delivery = reply;
                break;
            case Operation::None: return false;
        }

        return true;
    }

    bool FrontendBackend::serviceFrontend() {
        m_consumedRoute = false;
        if (m_lost || (m_connected && !m_connected()) || !std::holds_alternative<std::monostate>(m_delivery)) {
            disconnect();
            return false;
        }
        if (m_registration == Status::Pending && m_operation == Operation::None) {
            const auto status = m_proxy.registerEpoch(m_epoch, m_previous, m_ingress);
            if (status == Status::Ok) {
                m_operation = Operation::Register;
            } else if (status != Status::Busy) {
                m_registration = status;
            }
        }
        auto delivery = m_proxy.service(m_events);
        if (delivery) {
            if (const auto *reply = std::get_if<Reply>(&*delivery)) {
                if (acknowledge(*reply)) {
                    return true;
                }
            } else {
                m_delivery = std::move(*delivery);
                return true;
            }
        }
        disconnect();

        return false;
    }

    std::optional<PlanningWindowBackend::PublicationReply> FrontendBackend::pollPublication() {
        Reply reply;
        if (!take(reply)) {
            return std::nullopt;
        }

        return PublicationReply{reply.status, reply.handle};
    }

    bool FrontendBackend::poll(Pool::Disposition &result, Plan &plan) noexcept {
        FrontendProxy::Disposition disposition;
        if (!take(disposition)) {
            return false;
        }
        result = disposition.value;
        plan = std::move(disposition.associations);

        return true;
    }

    bool FrontendBackend::deliveryDrained() const {
        return std::holds_alternative<std::monostate>(m_delivery) && m_proxy.drained();
    }

    void FrontendBackend::disconnect() {
        m_lost = true;
        m_proxy.disconnect();
        m_delivery = std::monostate{};
    }
}
