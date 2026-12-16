#include "machine/ProductionExecutorCore.h"

#include <stdexcept>

namespace ngc {
    namespace {
        bool continuous(const MotionState &left, const MotionState &right) noexcept {
            return (left.position - right.position).length() <= 1e-8
                && (left.velocity - right.velocity).length() <= 1e-7
                && (left.acceleration - right.acceleration).length() <= 1e-7;
        }

        bool atRest(const MotionState &state) noexcept {
            return state.velocity.length() <= 1e-10 && state.acceleration.length() <= 1e-10;
        }
    }

    ProductionExecutorCore::ProductionExecutorCore(const double period, ProductionExecutorConfiguration configuration,
            const std::uint64_t session) : ProductionExecutorCore(period, configuration, session, WindowMode::Isolated) { }

    ProductionExecutorCore::ProductionExecutorCore(double period, ProductionExecutorConfiguration configuration,
            const std::uint64_t session, WindowMode mode) : ProductionExecutorCore(period, configuration) {
        if (!session) {
            throw std::invalid_argument("window execution requires a nonzero session");
        }
        m_windowStorage = std::make_unique<WindowRuntime>(session, period);
        m_sharedWindows = mode == WindowMode::Shared;
        if (!m_sharedWindows) {
            m_windows = m_windowStorage.get();
            m_windows->owner.store(WindowOwnership::Windows, std::memory_order_relaxed);
        }
    }

    ProductionExecutorCore::WindowRuntime::~WindowRuntime() {
        // Both threads have quiesced. Return any interrupted upload or
        // resident route before releasing its last NRT associations.
        pool.closeWriter();
        pool.drainAfterWriterClosed(cursor);
        Pool::Disposition disposition;
        std::shared_ptr<const PlannedExecution> associations;
        while (pool.poll(disposition, associations)) { }
    }

    PlanningWindowBackend *ProductionExecutorCore::planningWindows() noexcept {
        return m_sharedWindows ? m_windowStorage.get() : nullptr;
    }

    std::uint64_t ProductionExecutorCore::WindowRuntime::registerEpoch(EpochId epoch, DemandGeneration previous) noexcept {
        if (!epoch || registered.load(std::memory_order_acquire) || !fences.empty() || closed(epoch) || ownership() != WindowOwnership::Legacy) {
            return 0;
        }
        precedingDemand.store(previous, std::memory_order_relaxed);
        registered.store(epoch, std::memory_order_release);

        return sessionId;
    }

    void ProductionExecutorCore::WindowRuntime::cancelRegistration(EpochId epoch) noexcept {
        registered.compare_exchange_strong(epoch, 0);
    }

    bool ProductionExecutorCore::WindowRuntime::pollFence(ExecutionEpochFence &fence) noexcept {
        FenceReport report;
        if (!pollFenceReport(report)) {
            return false;
        }
        fence = report.fence;

        return true;
    }

    bool ProductionExecutorCore::WindowRuntime::pollFenceReport(FenceReport &report) noexcept {
        if (!fences.tryPop(report)) {
            return false;
        }
        registered.store(0, std::memory_order_release);

        return true;
    }

    bool ProductionExecutorCore::registeredProgram() const noexcept {
        return m_sharedWindows && m_snapshot.epoch && m_windowStorage->registered.load(std::memory_order_acquire) == m_snapshot.epoch;
    }

    void ProductionExecutorCore::rememberPartial() noexcept {
        if (m_active && registeredProgram() && !m_windowStorage->partial.chunk) {
            if (executingPlan() && !m_snapshot.activeSpan) {
                m_windowStorage->partial = {m_snapshot.activeChunk, activeChunk().normalMotion[0].id, 0};
            } else {
                m_windowStorage->partial = {m_snapshot.activeChunk, m_snapshot.activeSpan, m_snapshot.spanProgress};
            }
        }
    }

    void ProductionExecutorCore::sealProgram() noexcept {
        auto &w = *m_windowStorage;
        const auto epoch = w.registered.load(std::memory_order_acquire);
        if (!epoch || w.closed(epoch)) {
            return;
        }

        EpochResult result;
        if (m_snapshot.state == BackendState::Faulted) {
            result = EpochResult::Faulted;
            discardExecution();
        } else if (!m_demandEstablished || m_demand.generation <= w.precedingDemand.load(std::memory_order_relaxed)
                || !m_snapshot.demandAccepted || hasExecution()) {
            return;
        } else if (m_demand.mode == ExecutorDemandMode::Disabled && m_snapshot.state == BackendState::Disabled) {
            result = EpochResult::Disabled;
        } else if (m_snapshot.epoch != epoch || m_demand.epoch != epoch || !stationary() || m_snapshot.state != BackendState::Held) {
            return;
        } else if (m_demand.mode == ExecutorDemandMode::Stop) {
            result = EpochResult::Stopped;
            discardExecution();
        } else if (w.phase == WindowPhase::FailedRest && w.failedEpoch == epoch) {
            result = EpochResult::PlanningFailed;
        } else if (m_demand.mode == ExecutorDemandMode::Idle && !m_windows && !m_queuedExecutionItems.load(std::memory_order_acquire)) {
            result = EpochResult::Completed;
        } else {
            return;
        }

        // Close admission before returning any last submitted work. The
        // release of the fence orders every channel, including fault paths
        // that bypass ordinary servo ingress.
        w.sealedGeneration = m_demand.generation;
        w.sealed.store(epoch, std::memory_order_release);
        if (m_windows) {
            serviceWindowFailure();
            w.pool.admit({});
        }
        if (result != EpochResult::Completed) {
            discardIngress();
        }
        const auto request = result == EpochResult::PlanningFailed ? w.failedRequest : 0;
        const ExecutionEpochFence fence{w.sessionId, epoch, result, m_demand.generation, request, std::exchange(w.partial, {})};
        if (!w.fences.tryPush({fence, w.pool.progress()})) {
            std::terminate();
        }
    }

    bool ProductionExecutorCore::legacyPublicationAllowed() const noexcept {
        return !m_windowStorage || m_windowStorage->ownership() == WindowOwnership::Legacy;
    }

    std::uint64_t ProductionExecutorCore::WindowRuntime::requestFailure(WindowFailureTarget target) noexcept {
        if (lastRequest == UINT64_MAX || !submitFailure({target, lastRequest + 1})) {
            return 0;
        }

        return lastRequest;
    }

    bool ProductionExecutorCore::WindowRuntime::submitFailure(WindowFailureRequest request) noexcept {
        const auto epoch = request.target.epoch;
        if (ownership() != WindowOwnership::Windows || epoch != ownedEpoch || !publicationAllowed(epoch) || outstandingFailure
                || request.request <= lastRequest || !requests.tryPush(request)) {
            return false;
        }
        lastRequest = request.request;
        outstandingFailure = true;

        return true;
    }

    bool ProductionExecutorCore::WindowRuntime::pollFailure(WindowFailureReply &reply) noexcept {
        FailureReport report;
        if (!pollFailureReport(report)) {
            return false;
        }
        reply = report.reply;

        return true;
    }

    bool ProductionExecutorCore::WindowRuntime::pollFailureReport(FailureReport &report) noexcept {
        if (!replies.tryPop(report)) {
            return false;
        }
        outstandingFailure = report.reply.status == WindowFailureStatus::Latched;

        return true;
    }

    bool ProductionExecutorCore::WindowRuntime::requestWindows(const EpochId epoch) noexcept {
        if (!epoch || ownership() != WindowOwnership::Legacy || epoch == failedEpoch || !publicationAllowed(epoch)) {
            return false;
        }
        requestedEpoch = epoch;
        owner.store(WindowOwnership::Entering, std::memory_order_release);

        return true;
    }

    bool ProductionExecutorCore::WindowRuntime::requestLegacy(const EpochId epoch, const std::uint64_t completed) noexcept {
        if (ownership() != WindowOwnership::Windows || epoch != ownedEpoch || outstandingFailure || pool.hasTickets() || !events.empty()) {
            return false;
        }
        completedSupply = completed;
        owner.store(WindowOwnership::Leaving, std::memory_order_release);

        return true;
    }

    std::expected<PlanningWindowPool::Handle, PlanningWindowPool::Failure> ProductionExecutorCore::WindowRuntime::reserve(
            std::shared_ptr<const PlannedExecution> plan, const Pool::Identity id) {
        if (ownership() != WindowOwnership::Windows || id.epoch != ownedEpoch || !publicationAllowed(id.epoch)) {
            return std::unexpected(Pool::Failure{Pool::Status::Stale});
        }

        return pool.reserve(std::move(plan), id);
    }

    void ProductionExecutorCore::serviceWindowOwnership() noexcept {
        if (!m_sharedWindows) {
            return;
        }
        auto &w = *m_windowStorage;
        const auto owner = w.ownership();
        if (owner == WindowOwnership::Entering) {
            // The writer stopped publishing legacy items before requesting
            // entry. Include any item still waiting for the next ingress batch.
            const bool allowed = stationary() && m_snapshot.state == BackendState::Held
                && !hasExecution() && !m_queuedExecutionItems.load(std::memory_order_acquire)
                && !m_queuedControls.load(std::memory_order_acquire) && !m_events.occupied()
                && m_demandEstablished && m_snapshot.demandAccepted && demandAllowsActivation()
                && m_snapshot.epoch == w.requestedEpoch && w.requestedEpoch != w.failedEpoch;
            if (allowed) {
                // A completed legacy StopAllowed tail leaves this cursor
                // selected until the next ordinary activation.
                m_stopping = false;
                w.ownedEpoch = w.requestedEpoch;
                m_windows = &w;
            }
            w.handoff = w.pool.progress();
            w.owner.store(allowed ? WindowOwnership::Windows : WindowOwnership::Legacy, std::memory_order_release);
        } else if (owner == WindowOwnership::Leaving) {
            // The publisher has drained all tickets and route effects. A
            // supply hold still owns the path even after the slot returned.
            const bool exhausted = w.completedSupply && w.supply && w.completedSupply == w.id
                && w.phase == WindowPhase::SupplyHeld && m_snapshot.epoch == w.ownedEpoch
                && m_snapshot.state == BackendState::Held && m_snapshot.demandAccepted
                && (demandAllowsActivation() || (m_demandEstablished && m_demand.epoch == w.ownedEpoch
                    && m_demand.mode == ExecutorDemandMode::FeedHold && w.publicationAllowed(w.ownedEpoch)));
            const bool allowed = (stationary() || m_snapshot.state == BackendState::Faulted)
                && !hasExecution() && !w.pool.ready()
                && (exhausted || (!w.completedSupply && (w.phase == WindowPhase::None || w.phase == WindowPhase::Terminal || w.phase == WindowPhase::FailedRest)));
            if (allowed) {
                discardWindows();
                m_windows = nullptr;
            }
            w.handoff = w.pool.progress();
            w.owner.store(allowed ? WindowOwnership::Legacy : WindowOwnership::Windows, std::memory_order_release);
        }
    }

    PlanningWindowPool *ProductionExecutorCore::windowPool() noexcept {
        return !m_sharedWindows && m_windowStorage ? &m_windowStorage->pool : nullptr;
    }

    bool ProductionExecutorCore::tryTakeWindowEvent(WindowEvent &event) noexcept {
        return m_windowStorage && m_windowStorage->tryTakeWindowEvent(event);
    }

    bool ProductionExecutorCore::tryTakeWindowSnapshot(WindowSnapshot &snapshot) noexcept {
        return m_windowStorage && m_windowStorage->tryTakeWindowSnapshot(snapshot);
    }

    void ProductionExecutorCore::emitWindow(const WindowEvent &event) noexcept {
        // Admission reserves every route effect through rest. Controls and
        // pool dispositions cannot consume any of these entries.
        if (!m_windows->events.tryPush(event)) {
            std::terminate();
        }
        // Saturation invalidates peer delivery without interrupting the
        // selected route or permitting the connection count to wrap.
        if (m_windows->pool.m_routes != UINT64_MAX) {
            ++m_windows->pool.m_routes;
        }
        ++m_windows->emitted;
    }

    ProductionExecutorCore::Pool::Boundary ProductionExecutorCore::stationaryWindowBoundary() const noexcept {
        if (const auto &supply = m_windows->supply) {
            auto boundary = *supply;
            boundary.demand = m_demand;

            return boundary;
        }

        return {m_demand, Pool::Entry::Initial, 0, m_snapshot.lastBranch, m_snapshot.commanded};
    }

    void ProductionExecutorCore::reportWindowFailure(WindowFailureStatus status) noexcept {
        auto &w = *m_windows;
        const WindowFailureReply reply{w.failure->target.epoch, w.failure->request, status, w.id, m_snapshot.lastBranch, m_snapshot.commanded};
        const auto through = w.pool.progress();
        // Advance before releasing the ticket back to the publisher.
        if (through.failures != UINT64_MAX) {
            w.pool.m_failures.store(through.failures + 1, std::memory_order_release);
        }
        if (!w.replies.tryPush({reply, through})) {
            std::terminate();
        }
        if (status != WindowFailureStatus::Latched) {
            w.failure.reset();
        }
    }

    void ProductionExecutorCore::finishWindowFailure() noexcept {
        auto &w = *m_windows;
        w.supply.reset();
        w.phase = WindowPhase::FailedRest;
        m_outputState = {};
        w.failedRequest = w.failure->request;
        reportWindowFailure(WindowFailureStatus::AtRest);
    }

    void ProductionExecutorCore::serviceWindowFailure() noexcept {
        auto &w = *m_windows;
        WindowFailureRequest request;
        if (!w.requests.tryPop(request)) {
            return;
        }
        w.failure = request;
        const auto &target = request.target;
        if (m_snapshot.state == BackendState::Faulted || m_snapshot.state == BackendState::Disabled
                || m_planStop || m_stopTailFaultCode || m_demand.mode == ExecutorDemandMode::Stop
                || m_demand.mode == ExecutorDemandMode::Disabled) {
            reportWindowFailure(WindowFailureStatus::Interrupted);
            return;
        }

        const bool current = target.scope == WindowFailureScope::Epoch
            || (target.scope == WindowFailureScope::Initial && !target.predecessor && w.phase == WindowPhase::None)
            || (target.predecessor == w.id && target.predecessor && (
                (target.scope == WindowFailureScope::Moving && w.phase == WindowPhase::Normal && !w.active->terminal())
                || (target.scope == WindowFailureScope::Restart && (w.phase == WindowPhase::Alternative || w.phase == WindowPhase::SupplyHeld))));
        if (!current || target.epoch != m_snapshot.epoch || w.failedEpoch == target.epoch) {
            reportWindowFailure(WindowFailureStatus::Stale);
            return;
        }

        w.failedEpoch = target.epoch;
        reportWindowFailure(WindowFailureStatus::Latched);
        if (!w.active) {
            if (!stationary() || m_snapshot.state != BackendState::Held) {
                fault(PLAN_START_DISCONTINUITY_FAULT);
                return;
            }
            finishWindowFailure();
        }
    }

    void ProductionExecutorCore::serviceWindows() noexcept {
        auto &w = *m_windows;
        serviceWindowFailure();
        if (w.closed(w.ownedEpoch) || (w.failedEpoch && w.failedEpoch == w.ownedEpoch)) {
            if (const auto ready = w.pool.ready()) {
                w.pool.revoke(*ready);
            }
            // A submitted or deferred descriptor still needs its final reply.
            w.pool.admit({});
            return;
        }
        const bool running = (!m_sharedWindows || w.ownedEpoch == m_snapshot.epoch)
            && m_demandEstablished && m_snapshot.demandAccepted && demandAllowsActivation() && m_snapshot.state != BackendState::Faulted;
        const bool moving = w.phase == WindowPhase::Normal && !w.active->terminal()
            && !m_planStop && !m_stopTailFaultCode && m_demand.epoch == m_snapshot.epoch
            && (running || m_demand.mode == ExecutorDemandMode::FeedHold);
        const bool initial = running && stationary() && m_snapshot.state == BackendState::Held
            && (w.phase == WindowPhase::None || w.phase == WindowPhase::Terminal);

        const bool restart = running && w.phase == WindowPhase::SupplyHeld && stationary()
            && m_snapshot.state == BackendState::Held && w.supply && w.supply->demand.epoch == m_snapshot.epoch;
        if (restart && (w.supply->branch != m_snapshot.lastBranch || !continuous(w.supply->state, m_snapshot.commanded))) {
            fault(PLAN_START_DISCONTINUITY_FAULT);

            return;
        }
        if (const auto ready = w.pool.ready()) {
            const auto &id = w.pool.readyDescriptor()->id;
            if (id.entry == Pool::Entry::Restart) {
                if (!restart || id.run != m_demand.generation) {
                    w.pool.revoke(*ready);
                }
            } else if (!moving && !initial && !(m_demand.mode == ExecutorDemandMode::FeedHold
                    && m_demand.epoch == m_snapshot.epoch && !w.active)) {
                w.pool.revoke(*ready);
            }

            return;
        }

        // Feed Hold suspends the selected path. The original Run still
        // identifies its moving entry, even while braking across B.
        Pool::Boundary boundary{};
        if (moving) {
            boundary = {w.run, Pool::Entry::Moving, w.id, w.active->normalBranch, w.active->normalExit};
            boundary.emittedNormal = w.emitted;
        } else if (initial || restart) {
            boundary = stationaryWindowBoundary();
        }
        boundary.occupied = static_cast<unsigned>(w.events.occupied());
        const auto status = w.pool.admit(boundary);
        if (status == Pool::Status::ProtocolFault || status == Pool::Status::Discontinuity) {
            if (moving) {
                // The current packet and its independent tail are trusted.
                m_stopTailFaultCode = PLAN_CONTINUATION_DISCONTINUITY_FAULT;
            } else {
                fault(PLAN_START_DISCONTINUITY_FAULT);
            }
        }
    }

    void ProductionExecutorCore::enterWindow(const Pool::Boundary boundary) noexcept {
        auto &w = *m_windows;
        const auto handle = w.pool.ready();
        if (!handle || w.pool.activate(*handle, boundary) != Pool::Status::Ok) {
            fault(PLAN_UNDERRUN_FAULT);

            return;
        }
        w.active = w.pool.active(*handle);
        w.id = w.active->id.window;
        w.phase = WindowPhase::Normal;
        w.run = boundary.demand;
        w.emitted = 0;
        if (boundary.entry != Pool::Entry::Moving) {
            w.supply.reset();
            resetFeedRetiming();
            m_snapshot.state = BackendState::Running;
            m_outputState.safeOutputsRequired = false;
        }
        enterWindowChunk(0);
    }

    void ProductionExecutorCore::enterWindowChunk(const unsigned index) noexcept {
        auto &w = *m_windows;
        w.index = index;
        w.chunk = w.pool.chunk(w.active->handle, index);
        if (!w.chunk) {
            fault(PLAN_UNDERRUN_FAULT);

            return;
        }
        const auto &chunk = *w.chunk;
        m_span = 0;
        m_spanElapsed = 0;
        m_nextMarker = 0;
        m_nextScheduledEvent = 0;
        w.cursor = {chunk.id, chunk.normalMotion[0].id, 0};
        m_snapshot.activeChunk = chunk.id;
        m_snapshot.activeSpan = w.cursor.polynomial;
        m_snapshot.spanProgress = 0;
        emitWindow({chunk.epoch, w.id, ChunkAccepted{chunk.epoch, chunk.id}});
        applyScheduledEventsForCurrentSpan();
        emitExecutionMarkersThrough(0);
    }

    void ProductionExecutorCore::returnWindow() noexcept {
        auto &w = *m_windows;
        const auto handle = w.active->handle;
        w.active = nullptr;
        w.chunk = nullptr;
        if (!w.pool.retire(handle, w.cursor)) {
            std::terminate();
        }
        w.cursor = {};
        m_snapshot.activeChunk = 0;
        m_snapshot.activeSpan = 0;
        m_snapshot.spanProgress = 0;
    }

    void ProductionExecutorCore::discardWindows() noexcept {
        auto &w = *m_windows;
        if (w.failure) {
            reportWindowFailure(WindowFailureStatus::Interrupted);
        }
        if (w.active) {
            returnWindow();
        }
        if (const auto ready = w.pool.ready()) {
            w.pool.revoke(*ready);
        }
        w.supply.reset();
        w.phase = WindowPhase::None;
        w.id = 0;
    }

    bool ProductionExecutorCore::verifyWindowSeam(const MotionState &entry) noexcept {
        const auto exit = executionSpanEnd(activeChunk().normalMotion[m_span - 1]);
        ExecutionPolynomialEvaluation reference{};
        reference.state = entry;

        return continuous(exit, entry) && continuous(m_snapshot.commanded, retimedState(reference));
    }

    void ProductionExecutorCore::completeWindowChunk() noexcept {
        auto &w = *m_windows;
        const auto &d = *w.active;
        const auto &chunk = *w.chunk;
        const auto epoch = chunk.epoch;
        const auto next = w.index + 1;
        const bool rest = next == d.normal.chunks + d.alternative.chunks;
        const bool fork = !rest && next == d.normal.chunks;
        const auto *successor = fork && !w.failure ? w.pool.readyDescriptor() : nullptr;
        auto choice = WindowChoice::Internal;
        if (rest) {
            choice = WindowChoice::Complete;
        } else if (fork) {
            choice = successor ? WindowChoice::Successor : WindowChoice::Alternative;
        }

        if (!rest) {
            const auto *outgoing = successor ? nullptr : w.pool.chunk(d.handle, next);
            if (!outgoing && !successor) {
                m_stopTailFaultCode = PLAN_UNDERRUN_FAULT;
            } else if (!verifyWindowSeam(successor ? successor->entry : executionSpanStart(outgoing->normalMotion[0]))) {
                m_stopTailFaultCode = PLAN_CONTINUATION_DISCONTINUITY_FAULT;
            }
        }
        if (m_stopTailFaultCode) {
            if (m_feedRetiming.holding || m_feedRetiming.resuming) {
                faultFeedRetimingAtStopBranch();

                return;
            }
            emitWindow({epoch, w.id, WindowDecision{chunk.branch, WindowChoice::FaultTail}});
            m_stopping = true;
            m_span = 0;

            return;
        }

        if (rest) {
            auto endpoint = executionSpanEnd(chunk.normalMotion[m_span - 1]);
            if (!continuous(endpoint, d.rest) || !atRest(endpoint) || !atRest(m_snapshot.commanded)) {
                fault(PLAN_CONTINUATION_DISCONTINUITY_FAULT);

                return;
            }
            endpoint.velocity = {};
            endpoint.acceleration = {};
            if (!applyAxisMotionState(endpoint)) {
                return;
            }
            m_tickObservation.commanded = endpoint;
        }

        m_snapshot.lastBranch = chunk.branch;
        emitWindow({epoch, w.id, WindowDecision{chunk.branch, choice, successor ? successor->id.window : 0}});
        emitWindow({epoch, w.id, ChunkRetired{epoch, chunk.id}});
        if (rest) {
            const bool supply = !d.terminal();
            w.phase = supply ? WindowPhase::SupplyHeld : WindowPhase::Terminal;
            resetFeedRetiming();
            m_snapshot.state = BackendState::Held;
            if (supply) {
                w.supply = Pool::Boundary{w.run, Pool::Entry::Restart, w.id, chunk.branch, m_snapshot.commanded};
            }
            emitWindow({epoch, w.id, WindowRest{m_snapshot.commanded, supply}});
            returnWindow();
            if (w.failure) {
                finishWindowFailure();
            }
        } else if (successor) {
            const Pool::Boundary boundary{w.run, Pool::Entry::Moving, w.id, chunk.branch, d.normalExit};
            returnWindow();
            enterWindow(boundary);
        } else {
            if (fork) {
                w.phase = WindowPhase::Alternative;
                w.pool.rejectDeferred();
            }
            enterWindowChunk(next);
        }
    }
}
