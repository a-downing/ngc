#pragma once

#include <functional>

#include "machine/WindowFrontendProxy.h"

namespace ngc::window_transport {
    // One session publisher for a fresh connection. All service traffic must
    // use this endpoint so the proxy sees absolute ingress and delivery counts.
    class FrontendBackend final : public MotionBackend, public PlanningWindowBackend {
        using Status = Pool::Status;
        using Plan = FrontendProxy::Plan;
        enum class Operation { None, Register, CancelRegistration, Enter, Leave, Reserve, Commit, Cancel };

        MotionBackend &m_service;
        Connection m_connection;
        FrontendProxy m_proxy;
        FrontendProxy::Ingress m_ingress{};
        Sequence m_events = 0;
        EpochId m_epoch = 0;
        DemandGeneration m_previous = 0;
        Status m_registration = Status::Closed;
        Operation m_operation = Operation::None;
        WindowOwnership m_owner = WindowOwnership::Service;
        FrontendProxy::Delivery m_delivery;
        bool m_lost = false;
        bool m_consumedRoute = false;
        std::function<bool()> m_connected;

        bool acknowledge(const Reply &reply);
        Status finish(Pool::Handle handle, bool cancel);
        template<typename T>
        bool take(T &out) {
            if (auto *value = std::get_if<T>(&m_delivery)) {
                out = std::move(*value);
                m_delivery = std::monostate{};
                return true;
            }

            return false;
        }

    public:
        FrontendBackend(MotionBackend &service, Channels &channels, Connection connection, const Handshake &peer, std::function<bool()> connected = {})
            : m_service(service), m_connection(connection), m_proxy(channels, connection, peer), m_connected(std::move(connected)) { }
        void disconnect();

        PlanningWindowBackend *planningWindows() noexcept override { return this; }
        PublishResult tryPublish(const ExecutionItem &item) noexcept override;
        SubmitResult trySubmit(const ControlRequest &request) noexcept override;
        DemandPublishResult publishDemand(const ExecutorDemand &demand) noexcept override { return m_service.publishDemand(demand); }
        bool tryTakeEvent(ExecutionEvent &event) noexcept override;
        bool tryTakeSnapshot(ExecutionSnapshot &snapshot) noexcept override { return m_service.tryTakeSnapshot(snapshot); }

        double referencePeriod() const noexcept override { return m_connection.referencePeriod; }
        bool serviceFrontend() override;
        bool deliveryDrained() const override;
        bool sealed() const override { return m_proxy.sealed(); }
        Status registrationStatus() const override { return m_registration; }
        Sequence registerEpoch(EpochId epoch, DemandGeneration previous) noexcept override;
        void cancelRegistration(EpochId epoch) noexcept override;
        WindowOwnership ownership() const noexcept override { return m_owner; }
        bool requestWindows(EpochId epoch) noexcept override;
        bool releaseWindows(EpochId epoch, Sequence completedSupply) noexcept override;
        Sequence requestFailure(WindowFailureTarget target) noexcept override;
        std::expected<Pool::Handle, Pool::Failure> reserve(Plan plan, Pool::Identity id) override;
        Status stage(Pool::Handle handle, unsigned index) override { return m_proxy.stage(handle, index); }
        Status commit(Pool::Handle handle, const TrajectoryPlanner &) override { return finish(handle, false); }
        Status cancel(Pool::Handle handle) noexcept override { return finish(handle, true); }
        std::optional<PublicationReply> pollPublication() override;
        bool returned(Pool::Handle handle) const noexcept override { return m_proxy.returned(handle); }
        bool poll(Pool::Disposition &result, Plan &plan) noexcept override;
        bool pollFence(ExecutionEpochFence &fence) noexcept override { return take(fence); }
        bool pollFailure(WindowFailureReply &reply) noexcept override { return take(reply); }
        bool consumedRoute() const override { return m_consumedRoute; }
        bool tryTakeWindowEvent(WindowEvent &event) noexcept override {
            if (!take(event)) {
                return false;
            }
            m_consumedRoute = true;

            return true;
        }
        bool tryTakeWindowSnapshot(WindowSnapshot &snapshot) noexcept override { return m_proxy.snapshot(snapshot); }
    };
}
