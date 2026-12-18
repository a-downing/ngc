#pragma once

#include <algorithm>
#include <concepts>
#include <deque>
#include <format>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "machine/TrajectoryPlanner.h"
#include "machine/WindowExecutionAccounting.h"
#include "machine/GeometryStreamProducer.h"
#include "machine/MotionBackend.h"
#include "machine/ExecutorDemandController.h"

namespace ngc {
    enum class PreparedDriverState { Running, ProgramPaused, Completed, Error };

    // Planning owner for the split pipeline. It has no InterpreterSession
    // reference: barrier results travel back through GeometryFeedbackChannel.
    class PreparedTrajectoryExecutionDriver {
        MotionBackend &m_backend;
        ExecutorDemandController &m_demand;
        PreparedGeometryForwardChannel &m_forward;
        GeometryFeedbackChannel &m_feedback;
        std::atomic<bool> &m_cancelled;
        TrajectoryPlanner m_planner;
        PlanningWindowBackend *m_windows;
        WindowPlanningCoordinator::WorkerSlot m_workerSlot;
        std::unique_ptr<WindowExecution> m_chain;
        bool m_entering = false;
        std::optional<ContinuousChainId> m_exactChain;
        DemandGeneration m_precedingDemand = 0;
        bool m_registering = false;
        bool m_unregistered = false;
        bool m_startHeld = false;
        bool m_disconnected = false;
        bool m_stationaryClosure = false;
        std::uint64_t m_session = 0;
        std::uint64_t m_failedRequest = 0;
        std::optional<ExecutionEpochFence> m_fence;
        PlanningWindowPool::Cursor m_retired{};
        bool m_drained = false;
        bool m_abandoning = false;
        std::optional<std::pair<ChunkId, PreparedCommandId>> m_probe;
        std::unique_ptr<PlannedExecution> m_pendingProbe;
        std::optional<PreparedStreamMessage> m_deferredMessage;
        std::optional<TrajectoryCommandPresentation> m_presentationUpdate;
        std::optional<std::string> m_error;
        bool m_forwardComplete = false;
        bool m_probePending = false;
        std::optional<std::uint64_t> m_probeFence;
        std::optional<ProgramPauseId> m_programPause;
        std::optional<SynchronizationFenceId> m_synchronizationFence;
        GeometryEpoch m_epoch = 0;
        GeometrySequence m_nextSequence = 1;
        bool m_backendReady = false;

        std::optional<std::string> m_protectedFailure;
        std::optional<position_t> m_failedPosition;
        bool m_observedCancellation = false;
        std::optional<std::string> m_reportedCause;

        void streamFailure(const PreparedFailure &failure) {
            if (failure.reportedByInterpreter) {
                m_reportedCause = failure.error;
            }
            streamFailure(failure.error);
        }

        void streamFailure(std::string message) {
            if (m_chain && m_windows->ownership() == WindowOwnership::Windows) {
                m_chain->streamFailure(std::move(message));
            } else {
                fail(std::move(message));
            }
        }

        void fail(std::string message) {
            if(m_error) return;
            m_error = std::move(message);
            if(!m_feedback.tryPush(std::make_unique<const GeometryFeedback>(
                    AbortGeometryRun{m_epoch, *m_error}))) m_feedback.notifyAll();
            m_cancelled.store(true, std::memory_order_release);
            m_forward.notifyAll();
            m_feedback.notifyAll();
        }

        template<typename Observe>
        void observePlanned(const PlannedExecution &planned, const std::size_t itemIndex,
                            Observe &&observe) {
            auto activation=std::ranges::lower_bound(
                planned.activations,itemIndex,{},&TimedCommandActivation::chunk);
            for(;activation!=planned.activations.end()
                    &&activation->chunk==itemIndex;++activation) {
                const auto &input=planned.inputs[activation->input];
                const auto &item = planned.items[itemIndex];
                if constexpr(std::invocable<Observe, const MachineCommand &, const ExecutionItem &,
                                             const TrajectoryPlanningMetadata &,
                                             const TrajectoryCommandPresentation &,
                                             ExecutionMarkerId>)
                    observe(input.command, item, input.metadata,
                        input.presentation, activation->marker);
                else if constexpr(std::invocable<Observe, const MachineCommand &, const ExecutionItem &,
                                                  const TrajectoryPlanningMetadata &>)
                    observe(input.command, item, input.metadata);
                else observe(input.command, item);
            }
        }

        static TrajectoryPlannerInput inputFrom(const PreparedCommandRecord &record) {
            TrajectoryPlannerInput input{record.command, record.metadata, record.presentation,
                record.presentationActivation, record.continuousScaleOverride};
            input.commandId = record.id;

            return input;
        }

        bool validateSequence(const PreparedStreamMessage &message) {
            const auto [epoch, sequence] = std::visit([](const auto &value) {
                return std::pair { value.epoch, value.sequence };
            }, message);
            if (epoch != m_epoch) {
                streamFailure(std::format("prepared geometry message has stale epoch {} expected {}", epoch, m_epoch));
                return false;
            }
            if (sequence != m_nextSequence) {
                streamFailure(std::format("prepared geometry sequence gap or duplicate: received {} expected {}", sequence, m_nextSequence));
                return false;
            }
            ++m_nextSequence;
            return true;
        }

        bool processMessage(PreparedStreamMessage message,
                            auto &&observeLifecycle, auto &&observeStatus,
                            const bool sequenceAlreadyValidated = false) {
            if(!sequenceAlreadyValidated && !validateSequence(message)) return false;
            if (m_chain && !std::holds_alternative<PreparedGeometrySlice>(message)
                    && !std::holds_alternative<PreparedContinuousEnd>(message)
                    && !std::holds_alternative<PreparedBlockLifecycleMessage>(message)
                    && !std::holds_alternative<PreparedStatusMessage>(message)
                    && !std::holds_alternative<PreparedFailure>(message)) {
                streamFailure("protected input before continuous chain end");
                return false;
            }
            return std::visit([&](auto &&value) -> bool {
                using T = std::decay_t<decltype(value)>;
                if constexpr(std::same_as<T, PreparedGeometrySlice>) {
                    if (m_chain) {
                        const auto accepted = m_chain->append(std::move(value));
                        if (!accepted) {
                            streamFailure(accepted.error());
                            return false;
                        }
                        if (!*accepted) {
                            m_deferredMessage = std::move(message);
                        }

                        return *accepted;
                    }
                    if (!value.commands.empty() && value.commands.front().metadata.pathMode == ExecutablePathMode::Continuous) {
                        m_deferredMessage = std::move(message);
                        m_entering = m_windows->requestWindows(m_epoch);

                        return false;
                    }
                    m_exactChain = value.chain;
                    if (!m_planner.enqueuePrepared(value)) {
                        fail("invalid exact-stop slice: " + m_planner.lastPreparedEnqueueError());
                        return false;
                    }

                    return true;
                } else if constexpr (std::same_as<T, PreparedStandaloneCommand>) {
                    if (!m_planner.enqueue(inputFrom(value.command))) {
                        fail("bounded prepared lookahead rejected a standalone command");
                        return false;
                    }
                    if (std::holds_alternative<ProbeMove>(value.command.command)) {
                        auto probe = m_planner.planOne();
                        if (!probe || !*probe || !(*probe)->hasItemCoverage() || (*probe)->items.size() != 1
                                || !std::holds_alternative<TriggeredMove>((*probe)->items.front())) {
                            fail(probe ? "invalid probe plan" : probe.error());
                            return false;
                        }
                        m_pendingProbe = std::move(*probe);
                    }

                    return true;
                } else if constexpr (std::same_as<T, PreparedContinuousEnd>) {
                    if (!m_chain) {
                        if (m_exactChain == value.chain) {
                            m_exactChain.reset();
                            return true;
                        }
                        fail("unexpected continuous chain end");
                        return false;
                    }
                    if (auto result = m_chain->end(value); !result) {
                        streamFailure(result.error());
                        return false;
                    }

                    return true;
                } else if constexpr(std::same_as<T, PreparedBlockLifecycleMessage>) {
                    if constexpr (std::invocable<decltype(observeLifecycle), const InterpreterBlockLifecycle &, PreparedCommandId>) {
                        observeLifecycle(value.lifecycle, value.throughCommand);
                    } else if constexpr (!std::same_as<std::remove_cvref_t<decltype(observeLifecycle)>, std::nullptr_t>) {
                        observeLifecycle(value.lifecycle);
                    }
                    return true;
                } else if constexpr(std::same_as<T, PreparedSynchronizationFence>) {
                    m_synchronizationFence = value.fence;
                    return releaseSynchronizationIfHeld();
                } else if constexpr(std::same_as<T, PreparedProbeFence>) {
                    m_probeFence = value.commandId;
                    return true;
                } else if constexpr (std::same_as<T, PreparedProgramPause>) {
                    m_programPause = value.pause;
                    return true;
                } else if constexpr(std::same_as<T, PreparedStatusMessage>) {
                    if constexpr(!std::same_as<std::remove_cvref_t<decltype(observeStatus)>,
                                               std::nullptr_t>)
                        observeStatus(value.status);
                    return true;
                } else if constexpr (std::same_as<T, PreparedPresentationUpdate>) {
                    if (m_pendingProbe || m_planner.windowSize() != 0
                        || m_synchronizationFence || m_probePending) {
                        fail("tool-change modal presentation was restored before its ordered boundary");
                        return false;
                    }
                    if (m_presentationUpdate) {
                        fail("prepared trajectory driver received overlapping presentation updates");
                        return false;
                    }
                    m_presentationUpdate = std::move(value.presentation);
                    return true;
                } else if constexpr(std::same_as<T, PreparedProgramEnd>) {
                    m_forwardComplete = true;
                    return true;
                } else if constexpr(std::same_as<T, PreparedFailure>) {
                    streamFailure(value);
                    return false;
                }
            }, std::move(message));
        }

        bool releaseSynchronizationIfHeld() {
            if (m_abandoning || m_fence || m_error) {
                return true;
            }
            if (!m_synchronizationFence || windowOutstanding() || m_pendingProbe || m_probe || m_planner.windowSize() != 0) {
                return true;
            }
            if(!m_feedback.tryPush(std::make_unique<const GeometryFeedback>(
                    ReleaseSynchronization{m_epoch, *m_synchronizationFence}))) {
                fail("geometry feedback queue is full while releasing synchronization");
                return false;
            }
            m_synchronizationFence.reset();
            return true;
        }

    public:
        PreparedTrajectoryExecutionDriver(MotionBackend &backend,
                                          ExecutorDemandController &demand,
                                          PreparedGeometryForwardChannel &forward,
                                          GeometryFeedbackChannel &feedback,
                                          std::atomic<bool> &cancelled,
                                          TrajectoryLimits limits = {}, std::size_t rollingTarget = 350)
            : m_backend(backend), m_demand(demand), m_forward(forward), m_feedback(feedback),
              m_cancelled(cancelled), m_planner(limits, rollingTarget), m_windows(backend.planningWindows()) { }

        bool begin(const GeometryEpoch epoch = 1, const position_t &position = {}) {
            // External window endpoints live for one powered connection.
            m_windows = m_backend.planningWindows();
            if (!m_windows || windowOutstanding() || m_windows->ownership() != WindowOwnership::Service) {
                return false;
            }
            if (m_session && !m_drained) {
                return false;
            }
            m_precedingDemand = m_demand.lastGeneration();
            m_session = m_windows->registerEpoch(epoch, m_precedingDemand);
            if (!m_session) {
                return false;
            }
            m_registering = m_windows->registrationStatus() == PlanningWindowPool::Status::Pending;
            m_unregistered = false;
            m_startHeld = false;
            m_fence.reset();
            m_failedRequest = 0;
            m_retired = {};
            m_drained = false;
            m_abandoning = false;
            m_probe.reset();
            m_exactChain.reset();
            m_backend.discardPendingOutput();
            m_pendingProbe.reset();
            m_deferredMessage.reset();
            m_presentationUpdate.reset();
            m_error.reset();
            m_protectedFailure.reset();
            m_reportedCause.reset();
            m_failedPosition.reset();
            m_observedCancellation = false;
            m_stationaryClosure = false;
            m_forwardComplete = false;
            m_probePending = false;
            m_probeFence.reset();
            m_programPause.reset();
            m_synchronizationFence.reset();
            m_backendReady = false;
            m_epoch = epoch;
            m_nextSequence = 1;
            m_planner.clearDiagnostics();
            m_planner.m_diagnostics.windows.epoch = epoch;
            m_planner.reset(epoch, position);
            if (m_registering) {
                return true;
            }
            m_backendReady = m_demand.request(
                epoch, ExecutorDemandMode::Run);

            if (!m_backendReady) {
                m_windows->cancelRegistration(epoch);
                m_session = 0;
            }

            return m_backendReady;
        }

        void configureWindowWorker(WindowWorkerOptions options) {
            m_workerSlot.hooks = std::move(options);
        }

        void setLimits(const TrajectoryLimits &limits) { m_planner.setLimits(limits); }
        void setContinuousPlanningEffort(const ContinuousPlanningEffort &effort) {
            m_planner.setContinuousPlanningEffort(effort);
        }
        void setContinuousDiagnosticCallback(std::function<void(
                const ContinuousTrajectoryPlan &,
                std::span<const TrajectoryPlannerInput>)> callback,
                SingleCommandDiagnostic single = {}) {
            m_planner.setContinuousDiagnosticCallback(std::move(callback), std::move(single));
        }
        bool planning() const { return m_chain && m_chain->planning(); }
        bool resultReady() const { return m_chain && m_chain->resultReady(); }
        void notifyPlanningCompletion(std::condition_variable &cv) { m_workerSlot.completion = &cv; }

        std::optional<TrajectoryCommandPresentation> takePresentationUpdate() {
            if (m_abandoning || windowOutstanding() || m_probe || m_pendingProbe
                || m_planner.windowSize() != 0 || m_synchronizationFence
                || m_probePending) {
                return std::nullopt;
            }
            return std::exchange(m_presentationUpdate, std::nullopt);
        }

        bool canInspectHeldEnd() const {
            return m_demand.mode() == ExecutorDemandMode::FeedHold && !m_programPause && !m_forwardComplete
                && !m_deferredMessage && (m_chain ? m_chain->canInspectHeldEnd() : m_stationaryClosure);
        }

        bool resumeProgram() {
            if (state() != PreparedDriverState::ProgramPaused) {
                return false;
            }
            if (!m_feedback.tryPush(std::make_unique<const GeometryFeedback>(
                    ResumeProgram {m_epoch, *m_programPause}))) {
                return false;
            }
            m_programPause.reset();

            return true;
        }

        template<typename Observe, typename ObserveLifecycle = std::nullptr_t,
                 typename ObserveStatus = std::nullptr_t>
        bool pumpOne(Observe &&observe, ObserveLifecycle &&observeLifecycle = nullptr,
                     ObserveStatus &&observeStatus = nullptr) {
            if (m_abandoning || publicationClosed() || m_error || !m_backendReady
                || m_presentationUpdate) {
                return false;
            }
            if (m_entering || m_cancelled.load(std::memory_order_acquire)
                    || (m_demand.mode() != ExecutorDemandMode::Run && !canInspectHeldEnd())) {
                return false;
            }
            if (canInspectHeldEnd()) {
                // Inspect only ordered closure records. Keep the first other
                // message in the ordinary validated inspection slot until Run.
                PreparedForwardMessage message;
                if (!m_forward.tryPop(message)) {
                    return false;
                }
                if (!message) {
                    streamFailure("null prepared record at stationary closure");
                    return false;
                }
                if (!validateSequence(*message)) {
                    return false;
                }
                const bool closure = m_chain ? std::holds_alternative<PreparedContinuousEnd>(*message)
                    : std::holds_alternative<PreparedProgramPause>(*message) || std::holds_alternative<PreparedProgramEnd>(*message);
                if (!closure && !std::holds_alternative<PreparedBlockLifecycleMessage>(*message)
                        && !std::holds_alternative<PreparedStatusMessage>(*message) && !std::holds_alternative<PreparedFailure>(*message)) {
                    m_deferredMessage = std::move(*message);
                    return false;
                }

                return processMessage(std::move(*message), std::forward<ObserveLifecycle>(observeLifecycle),
                    std::forward<ObserveStatus>(observeStatus), true);
            }
            m_stationaryClosure = false;
            if (m_chain) {
                const auto progress = m_chain->pump(m_forward.size() != 0);
                if (!progress) {
                    fail(progress.error());
                    return false;
                }
                if (*progress || !m_chain->canRead()) {
                    return *progress;
                }
            }
            if (m_pendingProbe) {
                const auto &item = m_pendingProbe->items.front();
                const auto publication = m_backend.tryPublish(item);
                if (publication == PublishResult::Full) {
                    return false;
                }
                if (publication != PublishResult::Published) {
                    fail("motion backend rejected the triggered move");
                    return false;
                }
                observePlanned(*m_pendingProbe, 0, std::forward<Observe>(observe));
                m_probePending = true;
                m_probe.emplace(std::get<TriggeredMove>(item).id, m_pendingProbe->completesThrough.front());
                m_pendingProbe.reset();

                return true;
            }
            if (!m_chain && m_planner.windowSize()) {
                m_entering = m_windows->requestWindows(m_epoch);

                return false;
            }

            if(m_deferredMessage) {
                auto deferred = std::move(*m_deferredMessage);
                m_deferredMessage.reset();
                if(!processMessage(std::move(deferred), std::forward<ObserveLifecycle>(observeLifecycle),
                                    std::forward<ObserveStatus>(observeStatus), true)) return false;
                return true;
            }


            PreparedForwardMessage message;
            if(!m_forward.tryPop(message)) return false;
            if(!message) {
                streamFailure("prepared geometry forward channel contained a null message");
                return false;
            }
            if(!processMessage(std::move(*message), std::forward<ObserveLifecycle>(observeLifecycle),
                               std::forward<ObserveStatus>(observeStatus))) return false;
            return true;
        }

        void serviceBackend() { serviceBackend([](const ExecutionEvent &) { }); }

        template<typename Observe>
        void serviceBackend(Observe &&observe, const WindowExecutionAccounting::Observer &selected = {}, bool abandon = false) {
            // Apply each delivery before asking for the next one. Return to
            // command dispatch even when the peer continuously fills the ring.
            for (unsigned pass = 0; pass < 16; ++pass) {
                serviceDelivery(observe, selected, abandon);
                if (m_disconnected || !m_chain || !m_windows->consumedRoute()) {
                    break;
                }
            }
        }

    private:
        void serviceDelivery(auto &observe, const WindowExecutionAccounting::Observer &selected, bool abandon) {
            // Acquire before draining. Earlier empty polls cannot prove that
            // all effects preceding this fence have reached their consumers.
            if (m_disconnected) {
                return;
            }
            if (!m_windows->serviceFrontend()) {
                m_disconnected = true;
                m_entering = false;
                m_registering = false;
                m_chain.reset();
                fail("planning window connection lost");
                observe(ExecutionEvent{BackendUnavailable{BackendUnavailableReason::PeerLost}});
                return;
            }
            ExecutionEpochFence fence;
            if (!m_fence && m_windows->pollFence(fence)) {
                if (fence.session != m_session || fence.epoch != m_epoch) {
                    fail("unexpected execution epoch fence");
                    return;
                }
                m_fence = fence;
            }
            const bool protective = m_demand.mode() == ExecutorDemandMode::Stop || m_demand.mode() == ExecutorDemandMode::Disabled;
            m_abandoning |= abandon || (protective && m_demand.lastGeneration() > m_precedingDemand)
                || (m_fence && m_fence->result != EpochResult::Completed && m_fence->result != EpochResult::PlanningFailed);
            ExecutionEvent event;
            while(m_backend.tryTakeEvent(event)) {
                observe(event);
                if(const auto *move = std::get_if<TriggeredMoveCompleted>(&event)) {
                    if (!m_abandoning && move->epoch == m_epoch && m_probePending) {
                        if (!m_planner.reconcileHeldPosition(
                                move->stoppedState.position)) {
                            fail("probe completed while the trajectory planner retained geometry");
                            return;
                        }
                        const auto status = [&] {
                            switch(move->status) {
                                case TriggeredMoveStatus::Triggered: return ProbeStatus::Triggered;
                                case TriggeredMoveStatus::ReachedTarget: return ProbeStatus::ReachedTarget;
                                case TriggeredMoveStatus::Aborted: return ProbeStatus::Aborted;
                                case TriggeredMoveStatus::Fault: return ProbeStatus::Fault;
                            }
                            return ProbeStatus::Fault;
                        }();
                        if(!m_feedback.tryPush(std::make_unique<const GeometryFeedback>(
                                DeliverProbeResult{m_epoch, {move->move, status,
                                    move->triggerState.position, move->stoppedState.position}})))
                            fail("geometry feedback queue is full while delivering probe result");
                        m_probePending = false;
                    }
                } else if(const auto *retired = std::get_if<ChunkRetired>(&event)) {
                    if (retired->epoch == m_epoch && m_probe) {
                        const auto [chunk, command] = *m_probe;
                        m_probe.reset();
                        if (chunk != retired->chunk) {
                            fail("unexpected triggered move retirement");
                        } else if (selected && command && !m_abandoning && !m_probePending) {
                            selected({.completed = command});
                        }
                    }
                    (void)releaseSynchronizationIfHeld();
                } else if(const auto *fault = std::get_if<BackendFault>(&event)) {
                    fail("motion backend fault " + std::to_string(fault->code));
                } else if (std::holds_alternative<BackendUnavailable>(event)) {
                    fail("motion backend became unavailable");
                    m_disconnected = true;
                    m_entering = false;
                    m_registering = false;
                    m_chain.reset();
                    return;
                } else if(const auto *rejected = std::get_if<ChunkRejected>(&event)) {
                    if(rejected->epoch == m_epoch)
                        fail("motion backend rejected chunk " + std::to_string(rejected->chunk));
                }
            }
            if (m_registering) {
                using Status = PlanningWindowPool::Status;
                const auto status = m_windows->registrationStatus();
                if (status == Status::Pending) {
                    return;
                }
                m_registering = false;
                if (status != Status::Ok) {
                    // Stop can reach the peer before registration. No live
                    // epoch exists in that case, so there can be no seal.
                    m_unregistered = true;
                    m_session = 0;
                    if (!m_abandoning || status != Status::Stale) {
                        fail("window epoch registration rejected");
                    }
                    return;
                }
                if (!m_abandoning && !m_windows->sealed() && !m_error) {
                    m_backendReady = m_demand.request(m_epoch, m_startHeld ? ExecutorDemandMode::FeedHold : ExecutorDemandMode::Run);
                    if (!m_backendReady) {
                        m_windows->cancelRegistration(m_epoch);
                        m_registering = true;
                        fail("motion backend rejected registered program demand");
                        return;
                    }
                }
            }
            if (!m_abandoning && !m_fence && !m_error && !m_observedCancellation
                    && m_cancelled.load(std::memory_order_acquire)) {
                // Preparation failure publishes its cause before signalling
                // cancellation. Never resume publication to reach that record.
                m_observedCancellation = true;
                PreparedForwardMessage pending;
                bool found = false;
                while (m_forward.tryPop(pending)) {
                    if (!pending || !validateSequence(*pending)) {
                        break;
                    }
                    if (const auto *failure = std::get_if<PreparedFailure>(pending.get())) {
                        streamFailure(*failure);
                        found = true;
                        break;
                    }
                }
                if (!found) {
                    streamFailure("prepared geometry production cancelled");
                }
            }
            if (m_entering) {
                const auto owner = m_windows->ownership();
                if (owner == WindowOwnership::Windows) {
                    m_chain = std::make_unique<WindowExecution>(*m_windows, m_planner, m_epoch, m_demand, m_workerSlot);
                    m_entering = false;
                } else if (owner == WindowOwnership::Service) {
                    m_entering = false;
                }
            }
            if (m_chain) {
                m_chain->service(m_abandoning || m_error, selected);
                if (const auto *cause = m_chain->latchedFailure(); cause && !m_protectedFailure) {
                    m_protectedFailure = *cause;
                    // Stop only the producer. The selected route still owns
                    // the execution cursor and all outstanding associations.
                    m_observedCancellation = true;
                    m_cancelled.store(true, std::memory_order_release);
                    m_forward.notifyAll();
                    m_feedback.notifyAll();
                }
                if (m_chain->error()) {
                    fail(*m_chain->error());
                }
                if (m_chain->finished()) {
                    m_retired = m_chain->retiredCursor();
                    m_failedRequest = m_chain->failedRequest();
                    m_failedPosition = m_chain->failedPosition();
                    if (m_failedPosition && !m_error) {
                        m_error = m_protectedFailure;
                    }
                    m_stationaryClosure = !m_abandoning && !m_error;
                    m_chain.reset();
                }
            }
            if (m_fence && !m_drained && m_windows->deliveryDrained() && !windowOutstanding() && m_windows->ownership() == WindowOwnership::Service) {
                if (m_fence->result == EpochResult::Completed) {
                    if (state() != PreparedDriverState::Completed || m_probe) {
                        fail("execution completed with unresolved prepared work");
                    }
                } else {
                    const auto partial = m_fence->partial;
                    if (partial.chunk && (m_probe ? m_probe->first != partial.chunk
                            : partial.chunk != m_retired.chunk || partial.polynomial != m_retired.polynomial || partial.parameter != m_retired.parameter)) {
                        fail("unmatched abandoned execution cursor");
                    }
                    m_probe.reset();
                    m_pendingProbe.reset();
                    m_deferredMessage.reset();
                    m_presentationUpdate.reset();
                    m_probePending = false;
                    m_probeFence.reset();
                    m_synchronizationFence.reset();
                    m_programPause.reset();
                }
                m_planner.m_diagnostics.windows.fence = m_fence->result;
                m_drained = true;
            }
        }

    public:
        const auto &epochFence() const { return m_fence; }
        bool epochDrained() const { return m_drained; }
        std::uint64_t failedRequest() const { return m_failedRequest; }
        bool publicationClosed() const { return m_fence || (m_windows && m_windows->sealed()); }
        bool registering() const { return m_registering; }
        void holdAtStart() { m_startHeld = true; }
        bool unregistered() const { return m_unregistered; }
        bool windowOutstanding() const { return m_registering || m_entering || m_chain != nullptr; }
        bool supplyHeld() const { return m_chain && !m_chain->protecting() && m_chain->supplyHeld(); }
        bool failureAlreadyReported() const { return m_reportedCause && m_reportedCause == m_protectedFailure; }
        const auto &protectedFailure() const { return m_protectedFailure; }
        const auto &failedPosition() const { return m_failedPosition; }

        PreparedDriverState state() const {
            if (m_error) {
                return PreparedDriverState::Error;
            }
            if (windowOutstanding() || m_pendingProbe || m_deferredMessage || m_planner.windowSize() != 0 || m_probe
                || m_probePending || m_synchronizationFence || m_presentationUpdate) {
                return PreparedDriverState::Running;
            }
            if (m_programPause) {
                return PreparedDriverState::ProgramPaused;
            }

            return m_forwardComplete ? PreparedDriverState::Completed : PreparedDriverState::Running;
        }

        const std::optional<std::string> &error() const { return m_error; }
        const TrajectoryPlanningDiagnostics &planningDiagnostics() const { return m_planner.diagnostics(); }
        const std::string &planningActivity() const { return m_planner.planningActivity(); }
        double planningActivitySeconds() const { return m_planner.planningActivitySeconds(); }
        const std::string &lastContinuousPlanSummary() const {
            return m_planner.lastContinuousPlanSummary();
        }
        const std::string &lastContinuousCorrectionHistory() const {
            return m_planner.lastContinuousCorrectionHistory();
        }
        bool hasPendingPublication() const { return m_pendingProbe != nullptr || (m_chain && m_chain->uploading()); }
        std::string activity() const {
            if(m_error) return "error: "+*m_error;
            if (m_registering) {
                return "waiting for window epoch registration";
            }
            if (m_entering) {
                return "waiting for window ownership";
            }
            if (m_chain) {
                return m_chain->activity();
            }
            if(!m_backendReady) return "waiting for backend start acknowledgement";
            if (state() == PreparedDriverState::ProgramPaused) {
                return "waiting for operator Resume after M0";
            }
            if (m_pendingProbe || m_probe) {
                return "servicing triggered move";
            }

            return std::format("prepared stream: queued={} retained={} deferred={} synchronization={}",
                m_forward.size(), m_planner.windowSize(), m_deferredMessage.has_value(), m_synchronizationFence.has_value());
        }
    };
}
