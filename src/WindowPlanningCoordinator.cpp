#include "machine/WindowPlanningCoordinator.h"

#include <semaphore>
#include <stdexcept>
#include <thread>

namespace ngc {
    namespace {
        struct Retention {
            std::size_t bytes = 0;
            std::size_t commands = 0;
            std::size_t pieces = 0;
            std::unordered_set<const PreparedCurve *> curves;

            template<typename T>
            void charge(const std::vector<T> &v) {
                bytes += v.capacity() * sizeof(T);
            }

            void curve(const std::shared_ptr<const PreparedCurve> &value) {
                if (!value || !curves.insert(value.get()).second) {
                    return;
                }
                bytes += sizeof(PreparedCurve);
                if (const auto *spline = std::get_if<PreparedSplineCurve>(&value->value)) {
                    charge(spline->controls);
                    charge(spline->knots);
                    charge(spline->parameters);
                    charge(spline->distances);
                    for (const auto &net : spline->derivatives) {
                        charge(net.controls);
                        charge(net.knots);
                    }
                }
            }

            void presentation(const TrajectoryCommandPresentation &p) {
                charge(p.activeBlocks);
                charge(p.modalGCodes);
                for (const auto &block : p.activeBlocks) {
                    bytes += block.source.capacity() + block.text.capacity() + 2;
                }
                for (const auto &code : p.modalGCodes) {
                    bytes += code.capacity() + 1;
                }
                if (p.workCoordinateSystem) {
                    bytes += p.workCoordinateSystem->name.capacity() + 1;
                }
            }

            void geometry(const auto &g) {
                bytes += sizeof(g);
                charge(g.commands);
                charge(g.pieces);
                commands += g.commands.size();
                for (const auto &record : g.commands) {
                    presentation(record.presentation);
                }
                for (const auto &piece : g.pieces) {
                    pieces += piece.timingPieceCount();
                    curve(piece.curve);
                    charge(piece.activationStations);
                    charge(piece.sourceCommands);
                    charge(piece.geometricSamples);
                    charge(piece.splineKnotIntervals);
                    charge(piece.replacedSourceIntervals);
                    for (const auto &source : piece.replacedSourceIntervals) {
                        curve(source.curve);
                    }
                }
            }
        };
    }

    // The session writes the single slot before release. Until done is
    // acquired it may only signal cancellation. No work queues or backend
    // references cross this boundary.
    struct WindowPlanningCoordinator::Worker {
        struct Job {
            TrajectoryPlanner planner;
            WindowFailureTarget target;
            GeometrySequence sequence;
            std::shared_ptr<const PreparedContinuousGeometry> cursor;
            std::size_t retry;
            std::size_t upper;
            Result result{};
            double seconds = 0;
            std::exception_ptr exception{};
        };

        std::counting_semaphore<2> wake{0};
        std::atomic<bool> cancel{false};
        std::atomic<bool> done{false};
        std::optional<Job> job;
        WindowWorkerOptions options;
        std::jthread thread;

        explicit Worker(WindowWorkerOptions config, std::condition_variable *completion) : options(std::move(config)), thread([this, completion](std::stop_token stop) {
            for (;;) {
                wake.acquire();
                if (stop.stop_requested()) {
                    return;
                }
                auto &work = *job;
                const auto started = std::chrono::steady_clock::now();
                try {
                    if (options.checkpoint) {
                        options.checkpoint(work.target.scope, false, cancel);
                    }
                    work.planner.m_compiler.checkCancellation();
                    work.result = !work.planner.m_preparedChain ? work.planner.compileOne(true)
                        : work.planner.planPreparedCandidate(work.planner.m_preparedChainEnded, work.retry, work.upper);
                    if (options.checkpoint) {
                        options.checkpoint(work.target.scope, true, cancel);
                    }
                } catch (const TrajectoryCompiler::Cancelled &) {
                    // Only abandonment or irrevocable alternative selection.
                } catch (...) {
                    work.exception = std::current_exception();
                }
                work.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
                done.store(true, std::memory_order_release);
                if (completion) {
                    completion->notify_one();
                }
            }
        }) { }

        ~Worker() {
            if (thread.joinable()) {
                shutdown();
            }
        }

        void shutdown() {
            cancel.store(true);
            thread.request_stop();
            wake.release();
            thread.join();
        }
    };

    WindowPlanningCoordinator::WorkerSlot::WorkerSlot() = default;
    WindowPlanningCoordinator::WorkerSlot::~WorkerSlot() = default;

    bool WindowPlanningCoordinator::ready() const {
        return !m_worker || !m_worker->job || m_worker->done.load(std::memory_order_acquire);
    }

    void WindowPlanningCoordinator::cancelSolve() {
        if (m_worker && m_worker->job) {
            m_worker->cancel.store(true, std::memory_order_relaxed);
        }
    }

    void WindowPlanningCoordinator::receive() {
        auto &job = *m_worker->job;
        auto &planner = job.planner;
        // No other allocator can run while the chain owns the epoch.
        // Even an obsolete verified candidate spends its entire range.
        m_planner.m_compiler.m_ids = planner.m_compiler.m_ids;
        m_planner.m_nextWindow = planner.m_nextWindow;
        planner.m_diagnostics.windows = m_stats;
        m_planner.m_diagnostics = std::move(planner.m_diagnostics);
        const auto target = entryTarget();
        const auto cursor = m_active ? (m_alternative ? m_active->stopped : m_active->moving)->geometry : nullptr;
        if (!m_obsolete && (job.target.epoch != target.epoch || job.target.scope != target.scope
                || job.target.predecessor != target.predecessor || job.sequence != m_sequence || job.cursor != cursor)) {
            m_streamFailure = "planning worker returned for a different prepared cursor";
        } else if (job.exception) {
            m_streamFailure = "planning worker threw an exception";
        } else {
            if (!m_obsolete) {
                m_planner.m_failedPrefixes = std::move(planner.m_failedPrefixes);
                m_planner.m_lastRollingFailure = std::move(planner.m_lastRollingFailure);
            }
            collect(planner, std::move(job.result), job.seconds);
        }
        m_worker->job.reset();
    }

    WindowPlanningCoordinator::WindowPlanningCoordinator(TrajectoryPlanner &planner, Limits limits, WindowWorkerOptions worker, WorkerSlot *slot)
        : m_planner(planner), m_stats(planner.m_diagnostics.windows), m_limits(limits), m_epoch(planner.m_compiler.nextRouteIds().epoch),
          m_slot(slot ? *slot : m_local), m_worker(m_slot.worker) {
        m_local.hooks = std::move(worker);
        if (planner.m_preparedChain || planner.m_preparedWindow) {
            throw std::logic_error("window planning requires an empty planner");
        }
    }

    WindowPlanningCoordinator::~WindowPlanningCoordinator() {
        close();
    }

    std::optional<std::string> WindowPlanningCoordinator::capacity(const PreparedGeometrySlice *extra) const {
        Retention used;
        for (const auto &slice : m_later) {
            used.geometry(slice);
        }
        if (extra) {
            used.geometry(*extra);
        }
        std::size_t entryCommands = used.commands;
        for (const auto *window : {&m_active, &m_next}) {
            if (!*window) {
                continue;
            }
            const auto &plan = *(*window)->plan;
            used.charge(plan.activations);
            used.charge(plan.completesThrough);
            used.charge(plan.inputs);
            used.commands += plan.inputs.size();
            for (const auto &input : plan.inputs) {
                used.presentation(input.presentation);
            }
            if ((*window)->moving) {
                used.geometry(*(*window)->moving->geometry);
            }
            if (const auto &stop = plan.window->alternative) {
                used.charge(stop->activations);
                used.charge(stop->completesThrough);
                used.geometry(stop->geometry);
                used.geometry(stop->remainder);
            }
            if (window == &m_active) {
                entryCommands = used.commands;
            }
        }
        const auto excess = [](const char *resource, std::size_t required, std::size_t allowed) {
            return std::format("prepared history {} capacity exceeded: required={} allowed={}", resource, required, allowed);
        };
        const auto messages = m_later.size() + (extra ? 1 : 0);
        if (messages > m_limits.messages) {
            return excess("message", messages, m_limits.messages);
        }
        if (used.pieces > m_limits.timingPieces) {
            return excess("timing piece", used.pieces, m_limits.timingPieces);
        }
        const auto candidateCommands = used.commands - entryCommands;
        if (entryCommands > m_limits.entryCommands) {
            return excess("entry command", entryCommands, m_limits.entryCommands);
        }
        if (candidateCommands > m_limits.entryCommands) {
            return excess("candidate command", candidateCommands, m_limits.entryCommands);
        }
        if (used.commands > m_limits.commands) {
            return excess("command", used.commands, m_limits.commands);
        }
        if (used.bytes > m_limits.bytes) {
            return excess("byte", used.bytes, m_limits.bytes);
        }
        m_stats.peakBytes = std::max(m_stats.peakBytes, used.bytes);
        m_stats.peakMessages = std::max(m_stats.peakMessages, messages);
        m_stats.peakCommands = std::max(m_stats.peakCommands, used.commands);
        m_stats.peakTimingPieces = std::max(m_stats.peakTimingPieces, used.pieces);

        return {};
    }

    std::expected<bool, std::string> WindowPlanningCoordinator::append(PreparedGeometrySlice &&slice) {
        if (m_closed || m_ended || slice.epoch != m_epoch || slice.sequence <= m_sequence
                || (m_chain && slice.chain != *m_chain) || slice.commands.empty() || slice.pieces.empty()
                || !std::ranges::all_of(slice.commands, [](const auto &command) {
                    return command.metadata.pathMode == ExecutablePathMode::Continuous;
                })) {
            return std::unexpected("invalid continuous planning input");
        }
        // A committed moving upload may still await stale disposition
        // after the alternative wins. Solves cannot progress until it settles.
        if (m_upload || m_next || m_solving || (m_active && !m_active->stopped)) {
            return false;
        }
        if (auto failure = capacity(&slice)) {
            return std::unexpected(*failure);
        }
        m_dirty = true;
        m_chain = slice.chain;
        m_stats.chain = slice.chain;
        if (m_stats.epoch) {
            m_planner.m_diagnostics.continuousModeInputs += std::ranges::count(slice.commands, true,
                &PreparedCommandRecord::presentationActivation);
        }
        m_sequence = slice.sequence;
        m_later.push_back(std::move(slice));
        m_emptyPolls = 0;

        return true;
    }

    std::expected<void, std::string> WindowPlanningCoordinator::end(const PreparedContinuousEnd &end) {
        if (m_closed || m_ended || m_solving || end.epoch != m_epoch || end.sequence <= m_sequence || end.chain != m_chain) {
            return std::unexpected("invalid prepared chain end");
        }
        m_sequence = end.sequence;
        m_dirty = true;
        m_ended = true;

        return {};
    }

    void WindowPlanningCoordinator::clearWorkingGeometry() {
        m_planner.m_window.clear();
        m_planner.m_preparedWindow.reset();
        m_planner.m_windowTimingPieces = 0;
        m_planner.m_preparedChain.reset();
        m_planner.m_preparedChainEnded = false;
    }

    void WindowPlanningCoordinator::selectBoundary(const Cursor &cursor) {
        m_planner.m_compiler.selectBoundary(cursor.solver.position, cursor.branch);
        m_planner.m_continuousBoundary = cursor.solver;
        m_planner.m_lastRollingVelocityFraction = cursor.velocityFraction;
        m_planner.m_movingPredecessor = m_alternative ? std::nullopt : std::optional{m_active->plan->window->id};
        m_planner.m_emittedExit = cursor.emitted;
    }

    void WindowPlanningCoordinator::load() {
        m_planner.m_preparedChain = m_chain;
        m_planner.m_lastPreparedSlice = 0;
        if (m_active) {
            const auto &cursor = m_alternative ? *m_active->stopped : *m_active->moving;
            selectBoundary(cursor);
            m_planner.m_lastPreparedSlice = m_active->plan->window->throughSlice;
            m_planner.m_preparedWindow = *cursor.geometry;
            m_planner.m_windowTimingPieces = TrajectoryPlanner::preparedTimingPieceCount(*cursor.geometry);
            m_planner.retainPreparedInputs(*cursor.geometry);
        }
        for (const auto &slice : m_later) {
            if (slice.sequence > m_planner.m_lastPreparedSlice && !m_planner.enqueuePrepared(slice)) {
                m_streamFailure = m_planner.lastPreparedEnqueueError();
                return;
            }
        }
        m_planner.m_preparedChainEnded = m_ended;
    }

    WindowPlanningCoordinator::Outcome WindowPlanningCoordinator::solve(bool inputReady) {
        if (m_closed) {
            return Outcome::Closed;
        }
        if (m_solving || m_next || m_upload || m_failure || m_streamFailure || (m_active && !m_active->stopped)) {
            return Outcome::Waiting;
        }
        m_solveTarget = entryTarget();
        const auto upper = m_attemptedTarget;
        if (m_chain) {
            if (!m_dirty) {
                return Outcome::Waiting;
            }
            // After a failed initial search, allow a partial batch to survive
            // a transiently empty channel. Two empty polls give the host a
            // chance to yield and service controls. Never require more input.
            if (!m_active && !m_ended && m_later.size() < m_nextSearch && (inputReady || m_emptyPolls++ < 2)) {
                return Outcome::Waiting;
            }
            m_dirty = false;
            m_nextSearch = 0;

            // Count the selected remainder and later slices before copying
            // their geometry and presentation. load() still validates all
            // slices before a job can be posted, including at chain end.
            if (!m_ended) {
                std::size_t pieces = 0;
                if (m_active) {
                    const auto &cursor = m_alternative ? *m_active->stopped : *m_active->moving;
                    pieces = TrajectoryPlanner::preparedTimingPieceCount(*cursor.geometry);
                }
                for (const auto &slice : m_later) {
                    pieces += TrajectoryPlanner::preparedTimingPieceCount(slice);
                }
                if (!m_planner.enoughRollingPieces(pieces)) {
                    return Outcome::Waiting;
                }
            }
            load();
            if (m_streamFailure) {
                clearWorkingGeometry();
                m_solving = true;
                return Outcome::Pending;
            }
            if (!m_planner.windowSize()) {
                clearWorkingGeometry();
                return m_ended ? Outcome::Exhausted : Outcome::Waiting;
            }
            if (!m_planner.shouldPlanRollingPrefix()) {
                clearWorkingGeometry();
                return Outcome::Waiting;
            }

            m_attemptedTarget = m_retryTarget ? m_retryTarget : std::min(m_planner.m_rollingTarget, m_planner.m_windowTimingPieces);
            if (m_retryTarget) {
                m_planner.m_lastRollingFailure.clear();
            }
        } else if (m_planner.m_window.empty()) {
            return Outcome::Waiting;
        }

        m_solving = true;
        try {
            if (!m_worker) {
                m_worker = std::make_unique<Worker>(m_slot.hooks, m_slot.completion);
            }
            auto &worker = *m_worker;
            worker.cancel.store(false);
            worker.done.store(false);
            auto &job = worker.job.emplace(Worker::Job{
                .planner = TrajectoryPlanner(m_planner.limits(), m_planner.m_rollingTarget),
                .target = m_solveTarget,
                .sequence = m_sequence,
                .cursor = m_active ? (m_alternative ? m_active->stopped : m_active->moving)->geometry : nullptr,
                .retry = m_retryTarget,
                .upper = upper,
            });
            auto &planner = job.planner;
            planner.m_compiler.m_ids = m_planner.m_compiler.m_ids;
            planner.m_compiler.selectBoundary(m_planner.m_compiler.plannedPosition(), m_planner.m_compiler.nextRouteIds().predecessor);
            planner.m_compiler.setContinuousPlanningEffort(m_planner.m_compiler.continuousPlanningEffort());
            planner.m_compiler.m_cancel = &worker.cancel;
            if (worker.options.timingCheckpoint) {
                planner.m_compiler.m_timingCheckpoint = &worker.options.timingCheckpoint;
            }
            planner.m_continuousDiagnosticCallback = m_planner.m_continuousDiagnosticCallback;
            planner.m_nextWindow = m_planner.m_nextWindow;
            planner.m_continuousBoundary = m_planner.m_continuousBoundary;
            planner.m_emittedExit = m_planner.m_emittedExit;
            planner.m_movingPredecessor = m_planner.m_movingPredecessor;
            planner.m_lastRollingVelocityFraction = m_planner.m_lastRollingVelocityFraction;
            planner.m_diagnostics = m_planner.m_diagnostics;
            planner.m_lastRollingFailure = m_planner.m_lastRollingFailure;
            planner.m_failedPrefixes = std::move(m_planner.m_failedPrefixes);
            if (m_chain) {
                planner.m_window = std::move(m_planner.m_window);
                planner.m_windowTimingPieces = m_planner.m_windowTimingPieces;
                planner.m_preparedWindow = std::move(m_planner.m_preparedWindow);
                planner.m_preparedChain = m_chain;
                planner.m_preparedChainEnded = m_ended;
                planner.m_lastPreparedSlice = m_planner.m_lastPreparedSlice;
                clearWorkingGeometry();
            } else {
                // The session retains the exact input until activation, including
                // across revocation. The job sees only the front command.
                planner.m_window.push_back(m_planner.m_window.front());
            }
            worker.wake.release();
        } catch (...) {
            m_worker.reset();
            if (m_chain) {
                clearWorkingGeometry();
            }
            m_streamFailure = "could not start planning worker";
        }

        return Outcome::Pending;
    }

    void WindowPlanningCoordinator::collect(TrajectoryPlanner &planner, Result result, double seconds) {
        ++m_stats.solves;
        m_stats.recoverySolves += m_solveTarget.scope == WindowFailureScope::Restart;
        m_stats.solveSeconds += seconds;
        m_stats.maximumSolveSeconds = std::max(m_stats.maximumSolveSeconds, seconds);
        if (result && *result) {
            ++m_stats.verifiedCandidates;
            m_stats.candidate = (*result)->window->id;
        } else {
            ++m_stats.unsuccessfulSearches;
        }
        if (m_obsolete) {
            m_stats.obsoleteFailures += !result;
            m_stats.obsoleteCandidates += result && *result;
            m_stats.candidate = 0;
            return;
        }
        if (!result) {
            m_failure = result.error();
        } else if (!*result && !m_active && !m_ended) {
            m_nextSearch = std::min(m_limits.messages, m_later.size() + 4);
        } else if (*result) {
            auto &next = m_next.emplace();
            next.seconds = seconds;
            next.plan = std::move(*result);
            const auto &window = *next.plan->window;
            if (const auto &stop = window.alternative) {
                next.moving = Cursor{
                    std::make_shared<const PreparedContinuousGeometry>(std::move(*planner.m_preparedWindow)),
                    planner.m_continuousBoundary, *planner.m_emittedExit,
                    std::get<PlanChunk>(next.plan->items.back()).branch, planner.m_lastRollingVelocityFraction};
                // Alias the winning split. The owning plan pins the exact right
                // piece even after the executor has returned its slot.
                next.stopped = Cursor{{next.plan, &stop->remainder}, stop->rest, stop->rest,
                    stop->chunks.back().branch, std::nullopt};
            }
            const auto incoming = m_active && !m_alternative ? m_active->normalSuffix : Pool::Work{};
            const auto measured = Pool::measure(*next.plan, m_limits.referencePeriod, incoming,
                std::min(m_limits.chunks, Pool::CHUNKS), std::min(m_limits.markers, Pool::MARKERS));
            if (!measured) {
                ++m_stats.capacityRejections;
                m_excess = measured.error();
            } else {
                next.normalSuffix = *measured;
                m_excess.reset();
                m_failure = capacity(nullptr);
            }
            if (m_alternative && (!(window.entry.velocity.length() <= 1e-10)
                    || !(window.entry.acceleration.length() <= 1e-10))) {
                m_failure = "uncertified stationary recovery entry";
            }
        }
    }

    WindowFailureTarget WindowPlanningCoordinator::entryTarget() const {
        if (!m_active) {
            return {m_epoch, WindowFailureScope::Initial};
        }

        return {m_epoch, m_alternative ? WindowFailureScope::Restart : WindowFailureScope::Moving, m_active->plan->window->id};
    }

    std::expected<WindowPlanningCoordinator::Outcome, WindowPlanningCoordinator::Failure> WindowPlanningCoordinator::finish() {
        if (m_closed) {
            return Outcome::Closed;
        }
        if (!ready()) {
            return Outcome::Pending;
        }
        if (m_worker && m_worker->job) {
            receive();
        }
        if (!std::exchange(m_solving, false)) {
            // No entry owns a protocol error. Keep it off the protected path.
            return std::unexpected(Failure{{}, "no pending planning result"});
        }
        if (m_streamFailure) {
            return std::unexpected(Failure{{m_epoch, WindowFailureScope::Epoch}, *m_streamFailure});
        }
        if (std::exchange(m_obsolete, false)) {
            m_failure.reset();
            return Outcome::Obsolete;
        }
        if (m_excess && !m_failure) {
            // Yield to the session between searches. Reconstruct only the
            // working view from the original exact cursor and later slices.
            // The verified candidate has already spent its physical IDs.
            m_next.reset();
            m_stats.candidate = 0;
            if (std::isinf(m_planner.limits().lookaheadDuration)) {
                m_failure = *m_excess;
            } else if (m_attemptedTarget > 2 && m_retries < 5) {
                m_retryTarget = std::max<std::size_t>(2, m_attemptedTarget / 2);
                ++m_retries;
                ++m_stats.capacityRetries;
                m_dirty = true;
                return Outcome::Waiting;
            } else {
                m_failure = std::format("bounded capacity search exhausted after {} retries: {}", m_retries, *m_excess);
                if (m_retryTarget && !m_planner.lastRollingFailure().empty()) {
                    *m_failure += std::format(". Last earlier-cut proof failure: {}", m_planner.lastRollingFailure());
                }
            }
        }
        if (m_failure) {
            m_stats.candidate = 0;
            m_next.reset();
            return std::unexpected(Failure{m_solveTarget, *m_failure});
        }

        m_retryTarget = 0;
        m_retries = 0;
        return m_next ? Outcome::Candidate : Outcome::Waiting;
    }

    bool WindowPlanningCoordinator::acknowledgeRest(WindowId window, BranchSequence branch, const MotionState &state) {
        if (!m_alternative || !m_active || !m_active->stopped || m_active->plan->window->id != window) {
            return false;
        }
        auto &cursor = *m_active->stopped;
        if (branch != cursor.branch || !((cursor.emitted.position - state.position).length() <= 1e-8)
                || !(state.velocity.length() == 0) || !(state.acceleration.length() == 0)) {
            return false;
        }
        if (m_next) {
            const auto &entry = m_next->plan->window->entry;
            if (!((entry.position - state.position).length() <= 1e-8) || !(entry.velocity.length() <= 1e-10)
                    || !(entry.acceleration.length() <= 1e-10)
                    || std::get<PlanChunk>(m_next->plan->items.front()).predecessorBranch != branch) {
                return false;
            }
        }
        cursor.solver = cursor.emitted = state;
        selectBoundary(cursor);
        m_acknowledged = true;

        return true;
    }

    bool WindowPlanningCoordinator::bindUpload(Pool::Handle handle, DemandGeneration restartRun) {
        const bool eligible = restartRun ? m_acknowledged && recovery() : candidate() != nullptr;
        if (m_upload || !eligible || !handle.session || !handle.generation || handle.slot >= Pool::SLOTS) {
            return false;
        }
        m_restartRun = restartRun;
        m_upload = handle;

        return true;
    }

    bool WindowPlanningCoordinator::cancelled(Pool::Handle handle) {
        if (m_upload != handle) {
            return false;
        }
        m_upload.reset();
        if (std::exchange(m_restartRun, 0)) {
            m_stats.candidate = 0;
            m_next.reset();
            m_dirty = true;
        }

        return true;
    }

    WindowPlanningCoordinator::Plan WindowPlanningCoordinator::candidate() const {
        return m_next && !m_solving && !m_alternative && !m_upload && !m_next->activated && !m_next->selected
            ? m_next->plan : nullptr;
    }

    WindowPlanningCoordinator::Plan WindowPlanningCoordinator::recovery() const {
        return m_next && !m_solving && !m_upload && m_alternative ? m_next->plan : nullptr;
    }

    void WindowPlanningCoordinator::promote() {
        if (!m_next->activated || (m_active && !m_next->selected)) {
            return;
        }
        m_active = std::exchange(m_next, std::nullopt);
        if (m_chain) {
            const auto &plan = *m_active->plan;
            auto &stats = m_planner.m_diagnostics;
            ++stats.blendedWindows;
            stats.blendedCommands += plan.activations.size();
            stats.spatial += plan.window->diagnostics.spatial;
            for (std::size_t i = 0; i < plan.items.size(); ++i) {
                m_planner.record(plan.items[i], i ? 0 : plan.activations.size());
            }
            m_planner.recordPlanningTime(m_active->seconds, true);
            if (plan.diagnostic && m_planner.m_continuousDiagnosticCallback) {
                m_planner.m_continuousDiagnosticCallback(*plan.diagnostic, plan.inputs);
            }
        }
        m_stats.candidate = 0;
        m_alternative = false;
        m_acknowledged = false;
        m_later.clear();
        m_dirty = true;
        if (m_active->alternative) {
            selectAlternative();
        } else if (m_active->moving) {
            selectBoundary(*m_active->moving);
        } else {
            if (!m_chain) {
                m_planner.recordSingle(m_planner.m_window.front(), m_active->plan->items.front(), m_active->seconds);
                m_planner.m_window.pop_front();
            }
            const auto &last = std::get<PlanChunk>(m_active->plan->items.back());
            m_planner.m_compiler.selectBoundary(last.branchState.position, last.branch);
            m_planner.m_continuousBoundary = last.branchState;
            m_planner.m_emittedExit.reset();
            m_planner.m_movingPredecessor.reset();
        }
    }

    void WindowPlanningCoordinator::selectAlternative() {
        m_alternative = true;
        m_obsolete = m_solving;
        cancelSolve();
        m_excess.reset();
        m_retryTarget = 0;
        m_retries = 0;
        if (m_solving && m_failure) {
            ++m_stats.obsoleteFailures;
        } else if (m_next) {
            ++m_stats.obsoleteCandidates;
        }
        m_stats.candidate = 0;
        // Selection can arrive even after finish returned a moving error.
        m_failure.reset();
        m_next.reset();
        m_active->moving.reset();
        m_planner.m_failedPrefixes.clear();
        selectBoundary(*m_active->stopped);
        m_dirty = true;
        clearWorkingGeometry();
    }

    bool WindowPlanningCoordinator::observe(const Pool::Disposition &reply) {
        if (m_closed || m_solving || reply.id.epoch != m_epoch || m_upload != reply.handle) {
            return false;
        }
        if (reply.status != Pool::Status::Ok && reply.status != Pool::Status::Activated) {
            if (m_restartRun) {
                return cancelled(reply.handle);
            }
            m_upload.reset();
            // Feed Hold may close initial admission before the first tick.
            // The original slices are still owned. Rebuild with fresh IDs.
            if (!m_active && reply.status == Pool::Status::Stale) {
                m_stats.candidate = 0;
                m_next.reset();
                m_dirty = true;
            }
            return true;
        }
        if (!m_next || reply.status != Pool::Status::Activated) {
            return false;
        }
        const auto &window = *m_next->plan->window;
        const auto kind = m_alternative ? Pool::Entry::Restart : (m_active ? Pool::Entry::Moving : Pool::Entry::Initial);
        if (reply.id.window != window.id || m_next->activated || reply.id.run != m_restartRun
                || (m_alternative && (!m_acknowledged || !m_restartRun))
                || reply.id.predecessor != (m_alternative ? m_active->plan->window->id : window.predecessor.value_or(0))
                || reply.id.entry != kind) {
            return false;
        }
        m_upload.reset();
        if (std::exchange(m_restartRun, 0)) {
            m_next->selected = true;
        }
        m_next->activated = true;
        promote();

        return true;
    }

    bool WindowPlanningCoordinator::observe(const WindowEvent &event) {
        const auto *decision = std::get_if<WindowDecision>(&event.effect);
        if (m_closed || m_alternative || event.epoch != m_epoch || !decision) {
            return false;
        }
        // The route ring can be drained ahead of the activation replies,
        // even through two moving exits in the same tick.
        if (m_next && m_upload && !m_solving && event.window == m_next->plan->window->id) {
            if (decision->choice != WindowChoice::Alternative || !m_next->stopped || m_next->alternative
                    || (m_active && !m_next->selected)
                    || decision->branch != m_next->moving->branch || decision->successor) {
                return false;
            }
            m_next->alternative = true;
            return true;
        }
        if (!m_active || event.window != m_active->plan->window->id || !m_active->moving
                || decision->branch != m_active->moving->branch || (m_next && m_next->selected)) {
            return false;
        }
        if (decision->choice == WindowChoice::Alternative && !decision->successor && (!m_next || !m_next->activated)) {
            selectAlternative();
            return true;
        }
        if (decision->choice == WindowChoice::Successor && m_next && (m_upload || m_next->activated) && !m_solving
                && decision->successor == m_next->plan->window->id) {
            m_next->selected = true;
            promote();
            return true;
        }

        return false;
    }

    void WindowPlanningCoordinator::close() {
        if (m_closed) {
            return;
        }
        m_closed = true;
        cancelSolve();
        if (m_worker && m_worker->job) {
            if (!ready()) {
                m_worker->shutdown();
            }
            {
                const auto &planner = m_worker->job->planner;
                m_planner.m_compiler.m_ids = planner.m_compiler.m_ids;
                m_planner.m_nextWindow = planner.m_nextWindow;
            }
            m_worker->job.reset();
            if (!m_worker->thread.joinable()) {
                m_worker.reset();
            }
        }
        m_planner.m_failedPrefixes.clear();
        if (m_alternative) {
            selectBoundary(*m_active->stopped);
            m_planner.m_emittedExit.reset();
        }
        m_active.reset();
        m_next.reset();
        m_later.clear();
        if (m_chain) {
            clearWorkingGeometry();
        }
    }
}
