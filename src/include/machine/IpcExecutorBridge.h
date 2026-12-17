#pragma once

#include <cstdint>
#include <optional>

#include "machine/BackendRuntime.h"
#include "machine/ExecutorDemandController.h"
#include "machine/IpcProtocol.h"
#include "machine/SharedLatestValueMailbox.h"

namespace ngc {
    class IpcExecutorPolicy {
    public:
        virtual ~IpcExecutorPolicy() = default;

        virtual void prepareExecutionItem(
            ExecutionItem &, const ExecutionSnapshot &) noexcept { }
        virtual void executionItemPublished() noexcept { }
        virtual void executionItemRejected() noexcept { }
        virtual void observeEvent(const ExecutionEvent &) noexcept { }
        virtual void observeSnapshot(
            const ExecutionSnapshot &) noexcept { }
    };

    class IpcExecutorBridge {
    public:
        IpcExecutorBridge(
            IpcSharedRegion &region,
            BackendRuntime &runtime,
            MotionBackend &backend,
            IpcExecutorPolicy *policy = nullptr, window_transport::PeerBridge *windows = nullptr) noexcept;

        // One NRT bridge thread must own service(true), which serializes plan
        // publication and ordinary controls into the executor's shared ingress.
        bool service(bool consume);
        [[nodiscard]] BackendStopResult shutdown();
        [[nodiscard]] bool failed() const noexcept { return m_failed; }
        [[nodiscard]] std::uint64_t completedControls() const noexcept;

    private:
        bool publishOutputs() noexcept;
        bool submitInputs() noexcept;

        IpcSharedRegion &m_region;
        BackendRuntime &m_runtime;
        MotionBackend &m_backend;
        ExecutorDemandController m_demand;
        SharedLatestValueConsumer<ExecutorDemand> m_demandConsumer;
        SharedLatestValueProducer<ExecutionSnapshot> m_snapshotProducer;
        IpcExecutorPolicy *m_policy = nullptr;
        window_transport::PeerBridge *m_windows;
        ExecutionSnapshot m_latestSnapshot;
        std::optional<ExecutorDemand> m_pendingDemand;
        std::optional<ExecutionItem> m_pendingItem;
        std::optional<ControlRequest> m_pendingControl;
        std::optional<ExecutionEvent> m_pendingEvent;
        std::optional<RealtimeTimingSummary> m_pendingTiming;
        std::uint64_t m_completedControls = 0;
        std::uint64_t m_acceptedItems = 0;
        std::uint64_t m_acceptedControls = 0;
        bool m_failed = false;
        bool m_pendingItemPrepared = false;
    };

}
