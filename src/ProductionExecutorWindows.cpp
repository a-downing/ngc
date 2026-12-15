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
            const std::uint64_t session) : ProductionExecutorCore(period, configuration) {
        if (!session) {
            throw std::invalid_argument("window execution requires a nonzero session");
        }
        m_windows = std::make_unique<WindowRuntime>(session, period);
    }

    PlanningWindowPool *ProductionExecutorCore::windowPool() noexcept {
        return m_windows ? &m_windows->pool : nullptr;
    }

    bool ProductionExecutorCore::tryTakeWindowEvent(WindowEvent &event) noexcept {
        return m_windows && m_windows->events.tryPop(event);
    }

    bool ProductionExecutorCore::tryTakeWindowSnapshot(WindowSnapshot &snapshot) noexcept {
        return m_windows && m_windows->snapshots.consumeLatest(snapshot);
    }

    void ProductionExecutorCore::emitWindow(const WindowEvent &event) noexcept {
        // Admission reserves every route effect through rest. Controls and
        // pool dispositions cannot consume any of these entries.
        if (!m_windows->events.tryPush(event)) {
            std::terminate();
        }
        ++m_windows->emitted;
    }

    void ProductionExecutorCore::serviceWindows() noexcept {
        auto &w = *m_windows;
        const bool running = m_demandEstablished && m_snapshot.demandAccepted && demandAllowsActivation() && m_snapshot.state != BackendState::Faulted;
        const bool moving = w.phase == WindowPhase::Normal && !w.active->terminal()
            && !m_planStop && !m_stopTailFaultCode && m_demand.epoch == m_snapshot.epoch
            && (running || m_demand.mode == ExecutorDemandMode::FeedHold);
        const bool initial = running && stationary() && m_snapshot.state == BackendState::Held
            && (w.phase == WindowPhase::None || w.phase == WindowPhase::Terminal);

        if (const auto ready = w.pool.ready()) {
            if (!moving && !initial && !(m_demand.mode == ExecutorDemandMode::FeedHold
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
        } else if (initial) {
            boundary = {m_demand, Pool::Entry::Initial, 0, m_snapshot.lastBranch, m_snapshot.commanded};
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
        if (boundary.entry == Pool::Entry::Initial) {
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
        if (w.active) {
            returnWindow();
        }
        if (const auto ready = w.pool.ready()) {
            w.pool.revoke(*ready);
        }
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
        const auto *successor = fork ? w.pool.readyDescriptor() : nullptr;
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
            emitWindow({epoch, w.id, WindowRest{m_snapshot.commanded, supply}});
            returnWindow();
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
