#include "machine/IpcExecutorBridge.h"

#include <variant>

#include "ExecutionItemOperations.h"
#include "machine/BackendLifecycleController.h"
#include "machine/WindowPeerBridge.h"

namespace ngc {
    IpcExecutorBridge::IpcExecutorBridge(
        IpcSharedRegion &region,
        BackendRuntime &runtime,
        MotionBackend &backend,
        IpcExecutorPolicy *policy, window_transport::PeerBridge *windows) noexcept
        : m_region(region),
          m_runtime(runtime),
          m_backend(backend),
          m_demand(backend),
          m_demandConsumer(region.demand),
          m_snapshotProducer(region.snapshots),
          m_policy(policy), m_windows(windows) { }

    bool IpcExecutorBridge::service(const bool consume) {
        auto progressed = publishOutputs();
        if (consume) {
            progressed = submitInputs() || progressed;
            if (m_windows && !m_failed && !m_windows->service({m_acceptedItems, m_acceptedControls})) {
                m_failed = true;
            }
        }

        return progressed;
    }

    BackendStopResult IpcExecutorBridge::shutdown() {
        if (m_windows) {
            m_windows->closeWriter();
        }
        BackendLifecycleController lifecycle(m_runtime, m_demand);
        static_cast<void>(lifecycle.disableAndStop());

        auto stopped = m_runtime.stop();
        if (m_windows) {
            m_windows->quiesce();
        }

        return stopped;
    }

    std::uint64_t IpcExecutorBridge::completedControls() const noexcept {
        return m_completedControls;
    }

    bool IpcExecutorBridge::publishOutputs() noexcept {
        auto progressed = false;
        if (!m_pendingEvent.has_value()) {
            ExecutionEvent event;
            if (m_backend.tryTakeEvent(event)) {
                if (m_policy != nullptr) {
                    m_policy->observeEvent(event);
                }
                m_pendingEvent = event;
                progressed = true;
            }
        }
        if (m_pendingEvent.has_value()
            && ipcTryPush(m_region.events, *m_pendingEvent)) {
            if (std::holds_alternative<RequestCompleted>(
                    *m_pendingEvent)) {
                ++m_completedControls;
            }
            m_pendingEvent.reset();
            progressed = true;
        }

        if (m_backend.tryTakeSnapshot(m_latestSnapshot)) {
            if (m_policy != nullptr) {
                m_policy->observeSnapshot(m_latestSnapshot);
            }
            m_snapshotProducer.publish(m_latestSnapshot);
            progressed = true;
        }

        if (!m_pendingTiming.has_value()) {
            RealtimeTimingSummary timing;
            if (m_runtime.tryTakeRealtimeTiming(timing)) {
                m_pendingTiming = timing;
                progressed = true;
            }
        }
        if (m_pendingTiming.has_value()
            && ipcTryPush(m_region.realtimeTiming, *m_pendingTiming)) {
            m_pendingTiming.reset();
            progressed = true;
        }

        return progressed;
    }

    bool IpcExecutorBridge::submitInputs() noexcept {
        // This bridge loop is the executor's sole ingress producer. Execution
        // items and transactions retain their ordered queue, while lifecycle
        // demand uses its independent latest-value mailbox.
        auto progressed = false;
        if (!m_pendingDemand.has_value()) {
            ExecutorDemand demand;
            if (m_demandConsumer.consumeLatest(demand)) {
                m_pendingDemand = demand;
                progressed = true;
            }
        }
        if (m_pendingDemand.has_value()) {
            const auto result = m_demand.publishForwarded(*m_pendingDemand);
            if (result != DemandPublishResult::Unavailable) {
                m_pendingDemand.reset();
                progressed = true;
            }
        }
        if (!m_pendingItem.has_value()) {
            ExecutionItem item;
            if (ipcTryPop(m_region.executionItems, item)) {
                m_pendingItem = item;
                progressed = true;
            }
        }
        if (m_pendingItem.has_value()) {
            if (!m_pendingItemPrepared) {
                if (m_policy != nullptr) {
                    m_policy->prepareExecutionItem(
                        *m_pendingItem, m_latestSnapshot);
                }
                m_pendingItemPrepared = true;
            }
            const auto result = m_backend.tryPublish(*m_pendingItem);
            if (result == PublishResult::Published) {
                if (!window_transport::advance(m_acceptedItems)) {
                    m_failed = true;
                }
                if (m_policy != nullptr) {
                    m_policy->executionItemPublished();
                }
                m_pendingItem.reset();
                m_pendingItemPrepared = false;
                progressed = true;
            } else if (result == PublishResult::Invalid
                       && (m_windows || !m_pendingEvent.has_value())) {
                if (m_policy != nullptr) {
                    m_policy->executionItemRejected();
                }
                const auto epoch = execution_item::epoch(*m_pendingItem);
                if (m_windows) {
                    // A synthetic rejection would corrupt the core's delivery counts.
                    if (!m_windows->abandonLegacy(epoch)) {
                        m_failed = true;
                    }
                } else {
                    m_pendingEvent = ChunkRejected{epoch, execution_item::id(*m_pendingItem)};
                }
                m_pendingItem.reset();
                m_pendingItemPrepared = false;
                progressed = true;
            }
        }

        if (!m_pendingControl.has_value()) {
            ControlRequest request;
            if (ipcTryPop(m_region.controls, request)) {
                m_pendingControl = request;
                progressed = true;
            }
        }
        if (m_pendingControl.has_value()
            && m_backend.trySubmit(*m_pendingControl)
                == SubmitResult::Submitted) {
            if (!window_transport::advance(m_acceptedControls)) {
                m_failed = true;
            }
            m_pendingControl.reset();
            progressed = true;
        }

        return progressed;
    }
}
