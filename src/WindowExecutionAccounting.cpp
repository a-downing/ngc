#include "machine/WindowExecutionAccounting.h"

namespace ngc {
    void WindowExecutionAccounting::stage(Plan plan, Pool::Handle handle, Pool::Identity identity) {
        const auto id = plan->window->id;
        if (identity.entry == Pool::Entry::Initial) {
            m_selected = id;
        }
        m_tickets.emplace(id, Ticket{std::move(plan), handle, identity});
        ++m_stats.reservations;
        m_stats.liveTickets = m_tickets.size();
        m_stats.peakTickets = std::max(m_stats.peakTickets, m_tickets.size());
    }

    bool WindowExecutionAccounting::disposition(const Pool::Disposition &reply, const Plan &plan) {
        const auto found = m_tickets.find(reply.id.window);
        if (found == m_tickets.end() || found->second.plan != plan || found->second.handle != reply.handle) {
            return false;
        }
        auto &ticket = found->second;
        if (ticket.final || reply.id != ticket.identity) {
            return false;
        }
        if (reply.status == Pool::Status::Ok) {
            if (std::exchange(ticket.admitted, true)) {
                return false;
            }
            ++m_stats.admissions;

            return true;
        }
        if (reply.status == Pool::Status::Activated) {
            if (!ticket.admitted || std::exchange(ticket.activated, true)) {
                return false;
            }
            if (reply.id.entry == Pool::Entry::Restart) {
                if (!m_rest || !m_rest->supply || reply.id.predecessor != m_selected) {
                    return false;
                }
                // Complete already reset the physical chunk cursor. Keep the
                // logical activation and completion watermarks across S.
                m_selected = reply.id.window;
                ++m_stats.restartActivations;
                m_rest.reset();
                m_awaitingRest = false;
                m_alternative = false;
            }

            ++m_stats.activations;
            return true;
        }
        if (reply.status == Pool::Status::Revoked) {
            ++m_stats.revocations;
        } else if (reply.status != Pool::Status::Retired) {
            ++m_stats.rejections;
        }
        ticket.final = true;

        return ticket.activated == (reply.status == Pool::Status::Retired);
    }

    bool WindowExecutionAccounting::observe(const WindowEvent &event, const Observer &notify) {
        const auto found = m_tickets.find(event.window);
        if (found == m_tickets.end() || event.window != m_selected || m_rest) {
            return false;
        }
        auto &ticket = found->second;
        const auto &plan = *ticket.plan;
        const auto &window = *plan.window;
        if (event.epoch != window.epoch || ticket.finished || (m_alternative && !window.alternative)) {
            return false;
        }
        const auto *stop = m_alternative ? &*window.alternative : nullptr;
        if (m_awaitingRest) {
            const auto *rest = std::get_if<WindowRest>(&event.effect);
            const auto &expected = stop ? stop->rest : window.normalExit;
            if (!rest || rest->supply != m_alternative || (!stop && (!window.chainEnded || m_completed != m_lastActivation))
                    || !(rest->commanded.velocity.length() == 0)
                    || !(rest->commanded.acceleration.length() == 0)
                    || !((rest->commanded.position - expected.position).length() <= 1e-8)) {
                return false;
            }
            ticket.finished = true;
            m_rest = *rest;
            m_stats.supplyRests += rest->supply;
            m_stats.terminalRests += !rest->supply;
            m_stats.phase = rest->supply ? WindowPhase::SupplyHeld : WindowPhase::Terminal;
            m_awaitingRest = false;

            return true;
        }

        const auto count = stop ? stop->chunks.size() : plan.items.size();
        if (m_index >= count) {
            return false;
        }
        const auto &chunk = stop ? stop->chunks[m_index] : std::get<PlanChunk>(plan.items[m_index]);
        if (!m_entered) {
            const auto *accepted = std::get_if<ChunkAccepted>(&event.effect);
            if (!accepted || accepted->epoch != event.epoch || accepted->chunk != chunk.id) {
                return false;
            }
            m_entered = true;
            ++m_stats.enteredChunks;
            if (!m_index) {
                if (stop) {
                    m_stats.enteredAlternative += stop->diagnostics;
                } else {
                    m_stats.enteredNormal += window.diagnostics;
                }
            }
            m_stats.selected = event.window;
            m_stats.phase = stop ? WindowPhase::Alternative : WindowPhase::Normal;
            m_marker = 0;
            if (notify) {
                notify({.entered = &chunk});
            }
            return true;
        }
        if (m_marker < chunk.markers.size) {
            const auto *hit = std::get_if<ExecutionMarkerReached>(&event.effect);
            const auto &marker = chunk.markers[m_marker];
            if (!hit || hit->epoch != event.epoch || hit->chunk != chunk.id || hit->marker != marker.id
                    || hit->span != chunk.normalMotion[marker.span].id || hit->parameter != marker.parameter) {
                return false;
            }
            const auto &records = stop ? stop->activations : plan.activations;
            const auto record = std::ranges::find(records, marker.id, &TimedCommandActivation::marker);
            if (record == records.end() || record->chunk != m_index) {
                return false;
            }
            const auto input = record->input;
            const auto id = stop ? stop->geometry.commands[input].id : plan.inputs[input].commandId;
            if (id <= m_lastActivation) {
                return false;
            }
            m_lastActivation = id;
            ++m_marker;
            ++m_stats.markers;
            if (notify) {
                const auto &presentation = stop ? stop->geometry.commands[input].presentation : plan.inputs[input].presentation;
                notify({.presentation = &presentation, .activated = id});
            }
            return true;
        }
        if (!m_decision) {
            const auto *choice = std::get_if<WindowDecision>(&event.effect);
            if (!choice || choice->branch != chunk.branch || (choice->choice != WindowChoice::Successor && choice->successor)) {
                return false;
            }
            if (choice->choice != WindowChoice::FaultTail) {
                if (m_index + 1 < count) {
                    if (choice->choice != WindowChoice::Internal) {
                        return false;
                    }
                } else if (stop || !window.alternative) {
                    if (choice->choice != WindowChoice::Complete) {
                        return false;
                    }
                } else if (choice->choice == WindowChoice::Successor) {
                    const auto next = m_tickets.find(choice->successor);
                    if (next == m_tickets.end() || next->second.plan->window->predecessor != window.id) {
                        return false;
                    }
                } else if (choice->choice != WindowChoice::Alternative) {
                    return false;
                }
            }
            m_decision = *choice;
            m_stats.alternatives += choice->choice == WindowChoice::Alternative;
            m_stats.successors += choice->choice == WindowChoice::Successor;

            return true;
        }

        const auto *retired = std::get_if<ChunkRetired>(&event.effect);
        const auto &coverage = stop ? stop->completesThrough : plan.completesThrough;
        if (!retired || retired->epoch != event.epoch || retired->chunk != chunk.id
                || m_decision->choice == WindowChoice::FaultTail || coverage.size() != count) {
            return false;
        }
        if (const auto completed = coverage[m_index]) {
            if (completed <= m_completed || completed > m_lastActivation) {
                return false;
            }
            m_completed = completed;
            if (notify) {
                notify({.completed = completed});
            }
        }
        // A returned ticket or a partial cursor never earns a full packet.
        ++m_stats.completedChunks;
        (stop ? m_stats.alternativeSpans : m_stats.normalSpans) += chunk.normalMotion.size;
        auto &seconds = stop ? m_stats.alternativeSeconds : m_stats.normalSeconds;
        for (const auto &span : chunk.normalMotion) {
            seconds += span.duration;
        }
        m_lastBranch = chunk.branch;
        m_entered = false;
        m_index = m_decision->choice == WindowChoice::Internal ? m_index + 1 : 0;
        switch (m_decision->choice) {
            case WindowChoice::Internal: break;
            case WindowChoice::Alternative: m_alternative = true; break;
            case WindowChoice::Successor:
                ticket.finished = true;
                m_selected = m_decision->successor;
                break;
            case WindowChoice::Complete: m_awaitingRest = true; break;
            case WindowChoice::FaultTail: return false;
        }
        m_decision.reset();

        return true;
    }

    bool WindowExecutionAccounting::matchesFailedRest(const WindowFailureReply &reply) const {
        if (m_entered || m_awaitingRest || m_decision || !(reply.commanded.velocity.length() == 0)
                || !(reply.commanded.acceleration.length() == 0)) {
            return false;
        }
        if (!reply.window) {
            // Failure before initial activation has no selected route effects.
            return !m_rest && !m_lastBranch;
        }

        return m_rest && reply.window == m_selected && reply.branch == m_lastBranch
            && (reply.commanded.position - m_rest->commanded.position).length() == 0;
    }

    void WindowExecutionAccounting::sample(const WindowSnapshot &snapshot) {
        m_stats.sampledChunk = 0;
        m_stats.remainingNormal = 0;
        m_stats.remainingAlternative = 0;
        m_stats.readySuccessor = 0;
        m_stats.independentTail = 0;
        const auto active = m_tickets.find(m_selected);
        if (!m_entered || snapshot.window != m_selected || active == m_tickets.end()
                || snapshot.execution.epoch != active->second.identity.epoch || snapshot.phase != m_stats.phase) {
            return;
        }
        const auto &plan = *active->second.plan;
        const auto &stop = plan.window->alternative;
        const auto &chunk = m_alternative ? stop->chunks[m_index] : std::get<PlanChunk>(plan.items[m_index]);
        if (chunk.id != snapshot.execution.activeChunk) {
            return;
        }
        m_stats.sampledChunk = chunk.id;
        m_stats.independentTail = snapshot.execution.stopBranchRemainingSeconds;
        const auto duration = [](const PlanChunk &packet) {
            double seconds = 0;
            for (const auto &span : packet.normalMotion) {
                seconds += span.duration;
            }

            return seconds;
        };
        if (!m_alternative) {
            m_stats.remainingNormal = snapshot.execution.activeNormalMotionRemainingSeconds;
            for (auto i = m_index + 1; i < plan.items.size(); ++i) {
                m_stats.remainingNormal += duration(std::get<PlanChunk>(plan.items[i]));
            }
            for (const auto &[id, ticket] : m_tickets) {
                if (ticket.admitted && !ticket.final && ticket.identity.entry == Pool::Entry::Moving
                        && ticket.identity.predecessor == m_selected) {
                    for (const auto &item : ticket.plan->items) {
                        m_stats.readySuccessor += duration(std::get<PlanChunk>(item));
                    }
                }
            }
        }
        if (stop) {
            m_stats.remainingAlternative = m_alternative ? snapshot.execution.activeNormalMotionRemainingSeconds : 0;
            for (auto i = m_alternative ? m_index + 1 : 0; i < stop->chunks.size(); ++i) {
                m_stats.remainingAlternative += duration(stop->chunks[i]);
            }
        }
    }

    bool WindowExecutionAccounting::drained(bool abandoning) {
        // Poll final dispositions first, then drain the route ring. The final
        // reader has published all preceding effects before returning a ticket.
        for (auto it = m_tickets.begin(); it != m_tickets.end();) {
            const auto &ticket = it->second;
            if (!ticket.final) {
                ++it;
            } else if (!abandoning && ticket.activated && !ticket.finished) {
                return false;
            } else {
                it = m_tickets.erase(it);
                m_stats.liveTickets = m_tickets.size();
            }
        }

        return true;
    }

    WindowExecution::WindowExecution(PlanningWindowBackend &backend, TrajectoryPlanner &planner, EpochId epoch, const ExecutorDemandController &demand, WindowPlanningCoordinator::WorkerSlot &slot)
        : m_backend(backend), m_planner(planner), m_demand(demand), m_stats(planner.m_diagnostics.windows),
          m_coordinator(planner, {.referencePeriod = backend.referencePeriod()}, {}, &slot), m_accounting(m_stats), m_epoch(epoch), m_ended(planner.windowSize() != 0) { }

    WindowExecution::~WindowExecution() {
        cancel();
        if (finished() && m_closingSupply && supplyHeld() && !m_abandoning && !m_protection) {
            ++m_stats.exhaustedClosures;
        }
        m_accounting.sample({});
        m_stats.phase = WindowPhase::None;
        m_stats.liveTickets = 0;
        m_stats.chain = 0;
        m_stats.selected = 0;
        m_stats.candidate = 0;
        m_stats.restartPending = false;
        m_stats.protecting = false;
        m_stats.operatorHold = false;
    }

    void WindowExecution::fail(std::string error) {
        if (!m_error) {
            m_error = std::move(error);
        }
    }

    void WindowExecution::protect(WindowPlanningCoordinator::Failure failure) {
        if (m_abandoning || m_protection || m_error) {
            return;
        }
        if (failure.target.epoch != m_epoch) {
            fail(std::move(failure.message));
            return;
        }
        cancel();
        if (m_error) {
            return;
        }
        m_authorized = 0;
        const auto request = m_backend.requestFailure(failure.target);
        if (!request) {
            fail("planning failure transaction rejected");
            return;
        }
        m_protection.emplace(Protection{std::move(failure), request, false, std::nullopt});
    }

    void WindowExecution::streamFailure(std::string message) {
        if (m_protection) {
            if (!m_streamError) {
                m_streamError = std::move(message);
            }
            return;
        }
        protect({{m_epoch, WindowFailureScope::Epoch}, std::move(message)});
    }

    bool WindowExecution::pollProtection() {
        bool stale = false;
        WindowFailureReply reply;
        while (m_backend.pollFailure(reply)) {
            if (!m_protection || reply.epoch != m_epoch || reply.request != m_protection->request) {
                fail("unmatched planning failure disposition");
                continue;
            }
            switch (reply.status) {
                case WindowFailureStatus::Stale:
                    if (m_protection->failure.target.scope != WindowFailureScope::Moving
                            || reply.window != m_protection->failure.target.predecessor) {
                        fail("unexpected stale planning failure");
                    }
                    ++m_stats.staleFailures;
                    stale = true;
                    break;
                case WindowFailureStatus::Latched:
                    ++m_stats.latchedFailures;
                    m_protection->latched = true;
                    break;
                case WindowFailureStatus::AtRest:
                    if (!m_protection->latched) {
                        fail("unacknowledged planning failure rest");
                    }
                    ++m_stats.failedRests;
                    m_protection->rest = reply;
                    break;
                case WindowFailureStatus::Interrupted:
                    ++m_stats.interruptedFailures;
                    if (!m_abandoning) {
                        fail("protected execution interrupted by backend");
                    }
                    break;
            }
        }

        return stale;
    }

    void WindowExecution::cancel() {
        if (!m_upload) {
            return;
        }
        m_upload->discard = true;
        if (m_upload->phase != Upload::Phase::Writing) {
            return;
        }
        const auto status = m_backend.cancel(m_upload->handle);
        if (status == Pool::Status::Pending) {
            m_upload->phase = Upload::Phase::Cancelling;
        } else if (status == Pool::Status::Ok) {
            cancelled();
        } else if (status != Pool::Status::Busy) {
            fail("planning window private cancellation failed");
        }
    }

    void WindowExecution::cancelled() {
        if (m_upload->bound && !m_coordinator.cancelled(m_upload->handle)) {
            fail("planning window cancellation identity mismatch");
        }
        ++m_stats.cancellations;
        m_accounting.cancel(m_upload->identity.window);
        m_upload.reset();
    }

    void WindowExecution::committed() {
        ++m_stats.commits;
        m_restartSubmitted = m_upload->identity.run != 0;
        m_stats.restartCommits += m_restartSubmitted;
        m_stats.restartPending = m_restartSubmitted;
        m_upload.reset();
    }

    void WindowExecution::reserved(Pool::Handle handle) {
        auto &upload = *m_upload;
        upload.handle = handle;
        upload.phase = Upload::Phase::Writing;
        // A moving decision may have discarded the candidate during Reserve.
        // Keep the private writer until the peer confirms cancellation.
        if (upload.identity.entry == Pool::Entry::Moving && m_coordinator.selectedAlternative()) {
            upload.discard = true;
        } else {
            upload.bound = m_coordinator.bindUpload(handle, upload.identity.run);
            if (!upload.bound) {
                upload.discard = true;
                fail("planning window reservation identity mismatch");
            }
        }
        m_accounting.stage(upload.plan, handle, upload.identity);
    }

    void WindowExecution::servicePublication() {
        using Status = Pool::Status;
        const auto reply = m_backend.pollPublication();
        if (!reply) {
            return;
        }
        if (!m_upload || m_upload->phase == Upload::Phase::Writing) {
            fail("unexpected window publication reply");
            return;
        }
        const auto status = reply->status;
        if (m_upload->phase == Upload::Phase::Reserving) {
            if (status == Status::Ok) {
                reserved(reply->handle);
            } else {
                if (status != Status::Busy && !(status == Status::Stale && (m_upload->discard || m_abandoning || m_backend.sealed()))) {
                    fail("peer rejected planning window reservation");
                }
                m_upload.reset();
            }
            return;
        }
        if (reply->handle != m_upload->handle) {
            fail("unexpected window publication handle");
            return;
        }
        const bool cancelling = m_upload->phase == Upload::Phase::Cancelling;
        if (status == Status::Ok) {
            // A successful Finish wins even when Stop arrived in flight.
            // Only a disposition can now settle the associations.
            if (cancelling) {
                cancelled();
            } else {
                committed();
            }
            return;
        }
        m_upload->phase = Upload::Phase::Writing;
        if (status == Status::Busy) {
            return;
        }
        if (!cancelling && status == Status::WorkCapacity && !m_upload->discard && !m_abandoning) {
            protect({m_coordinator.entryTarget(), "planning window exceeds executor work capacity"});
            return;
        }
        if (cancelling || (status != Status::Stale && status != Status::WorkCapacity)
                || !(m_upload->discard || m_abandoning || m_backend.sealed())) {
            fail("peer rejected planning window finish");
        }
        m_upload->discard = true;
    }

    WindowExecution::Result WindowExecution::append(PreparedGeometrySlice &&slice) {
        return m_coordinator.append(std::move(slice));
    }

    std::expected<void, std::string> WindowExecution::end(const PreparedContinuousEnd &end) {
        auto result = m_coordinator.end(end);
        m_ended = result.has_value();

        return result;
    }

    WindowExecution::Result WindowExecution::publish() {
        if (!m_upload) {
            const bool restart = m_coordinator.selectedAlternative();
            auto plan = restart ? m_coordinator.recovery() : m_coordinator.candidate();
            const auto &w = *plan->window;
            const auto entry = restart ? Pool::Entry::Restart : (w.predecessor ? Pool::Entry::Moving : Pool::Entry::Initial);
            const Pool::Identity identity{w.epoch, w.id, entry, restart ? m_accounting.selected() : w.predecessor.value_or(0),
                restart ? m_authorized : 0};
            auto handle = m_backend.reserve(plan, identity);
            if (!handle) {
                const auto &failure = handle.error();
                if (failure.status == Pool::Status::Pending) {
                    m_upload = Upload{std::move(plan), {}, identity, Upload::Phase::Reserving};
                    return false;
                }
                if (failure.status == Pool::Status::Busy) {
                    return false;
                }
                auto message = std::format("window {} reservation failed: status={} required={} allowed={}",
                    w.id, static_cast<int>(failure.status), failure.required, failure.allowed);
                if (failure.status == Pool::Status::ChunkCapacity || failure.status == Pool::Status::MarkerCapacity) {
                    protect({m_coordinator.entryTarget(), std::move(message)});
                    return false;
                }

                return std::unexpected(std::move(message));
            }
            m_upload = Upload{std::move(plan), {}, identity};
            reserved(*handle);

            return true;
        }
        auto &upload = *m_upload;
        const auto &stop = upload.plan->window->alternative;
        const auto count = upload.plan->items.size() + (stop ? stop->chunks.size() : 0);
        const bool committing = upload.index == count;
        if (committing && upload.identity.run && !std::exchange(upload.yielded, true)) {
            // Only a subsequent service pass can renew this generation.
            m_authorized = 0;

            return false;
        }
        const auto status = committing ? m_backend.commit(upload.handle, m_planner) : m_backend.stage(upload.handle, upload.index);
        if (committing && status == Pool::Status::Pending) {
            upload.phase = Upload::Phase::Committing;
            return false;
        }
        if (status == Pool::Status::Busy) {
            return false;
        }
        if (status == Pool::Status::WorkCapacity) {
            protect({m_coordinator.entryTarget(), "planning window exceeds executor work capacity"});
            return false;
        }
        if (status != Pool::Status::Ok) {
            cancel();
            return std::unexpected(std::format("planning window {} failed: status={}",
                committing ? "commit" : "stage", static_cast<int>(status)));
        }
        if (committing) {
            committed();
        } else {
            ++upload.index;
        }

        return true;
    }

    WindowExecution::Result WindowExecution::pump(bool inputReady) {
        if (m_protection || m_abandoning || m_pending || m_leaving || m_restartSubmitted || m_error) {
            return false;
        }
        if (m_upload && (m_upload->phase != Upload::Phase::Writing || m_upload->discard)) {
            return false;
        }
        if (m_upload || m_coordinator.candidate() || m_coordinator.recovery()) {
            if (m_coordinator.selectedAlternative() && (!m_authorized || m_demand.mode() != ExecutorDemandMode::Run
                    || m_authorized != m_demand.lastGeneration())) {
                return false;
            }
            return publish();
        }
        // Classification belongs to the next service pass, after commands
        // and ordered observations have had an opportunity to supersede it.
        const auto outcome = m_coordinator.solve(inputReady);
        m_pending = outcome == WindowPlanningCoordinator::Outcome::Pending;

        return false;
    }

    void WindowExecution::authorizeRecovery() {
        m_authorized = 0;
        m_heldAtRest = false;
        if (!supplyHeld() || !m_snapshot || m_snapshot->window != m_accounting.selected()
                || m_snapshot->phase != WindowPhase::SupplyHeld || m_snapshot->execution.epoch != m_epoch
                || m_restartSubmitted || m_abandoning || m_error || (!m_upload && !m_accounting.empty())) {
            return;
        }
        const auto &s = m_snapshot->execution;
        const auto &rest = m_accounting.rest()->commanded;
        if (s.state != BackendState::Held || s.activeChunk || s.activeJoints || s.queuedExecutionItems
                || !((s.commanded.position - rest.position).length() == 0)
                || !m_coordinator.acknowledgeRest(m_snapshot->window, s.lastBranch, s.commanded)) {
            fail("stationary window recovery does not match selected rest");

            return;
        }
        m_heldAtRest = m_demand.epoch() == m_epoch && m_demand.mode() == ExecutorDemandMode::FeedHold
            && s.demandAccepted && s.demandedMode == ExecutorDemandMode::FeedHold
            && s.acknowledgedDemandGeneration == m_demand.lastGeneration();
        if (m_demand.epoch() == m_epoch && m_demand.mode() == ExecutorDemandMode::Run
                && s.demandAccepted && s.demandedMode == ExecutorDemandMode::Run
                && s.acknowledgedDemandGeneration == m_demand.lastGeneration()) {
            m_authorized = s.acknowledgedDemandGeneration;
        }
    }

    void WindowExecution::service(bool abandon, const WindowExecutionAccounting::Observer &notify) {
        using Status = Pool::Status;
        m_stats.operatorHold = m_demand.mode() == ExecutorDemandMode::FeedHold;
        m_abandoning |= abandon;
        if (m_leaving) {
            if (m_backend.ownership() == WindowOwnership::Windows) {
                m_leaving = false;
            } else {
                return;
            }
        }
        servicePublication();
        // Acquire failure dispositions first. A stale moving reply follows
        // its irreversible decision, and failed rest follows route effects.
        const bool stale = pollProtection();
        Pool::Disposition reply;
        Plan plan;
        std::optional<Status> rejection;
        while (m_backend.poll(reply, plan)) {
            if (!m_accounting.disposition(reply, plan)) {
                fail("invalid planning window disposition");
            } else if (reply.status == Status::Retired) {
                m_retired = reply.cursor;
            } else if (reply.status != Status::Ok) {
                if (!m_coordinator.observe(reply)) {
                    fail("unmatched planning window transaction");
                }
                const bool restart = reply.id.entry == Pool::Entry::Restart;
                if (restart) {
                    m_restartSubmitted = false;
                    m_stats.restartPending = false;
                }
                const bool heldInitial = m_demand.mode() == ExecutorDemandMode::FeedHold && reply.status == Status::Stale
                    && reply.id.entry == Pool::Entry::Initial;
                const bool retry = restart && (reply.status == Status::Stale || reply.status == Status::Revoked);
                if (reply.status != Status::Activated && !heldInitial && !retry) {
                    if (reply.status == Status::WorkCapacity) {
                        // The alternative decision may already have been
                        // observed on the other channel. Keep the original B.
                        protect({{reply.id.epoch, WindowFailureScope::Moving, reply.id.predecessor},
                            "moving seam exceeds executor work capacity"});
                    } else {
                        rejection = reply.status;
                    }
                }
            }
        }
        WindowEvent event;
        // A restart is submitted only after the previous route drains. If
        // activation raced the poll, leave its effects in the bounded ring.
        while (!m_restartSubmitted && m_backend.tryTakeWindowEvent(event)) {
            if (!m_accounting.observe(event, notify)) {
                fail("invalid selected planning window effect");
                continue;
            }
            const auto *choice = std::get_if<WindowDecision>(&event.effect);
            if (choice && (choice->choice == WindowChoice::Successor || choice->choice == WindowChoice::Alternative)
                    && !m_coordinator.observe(event)) {
                fail("invalid moving window decision");
            }
        }
        if (m_abandoning || (m_upload && (m_upload->discard || (m_coordinator.selectedAlternative() && !m_upload->identity.run)))) {
            cancel();
        }
        if (!m_accounting.drained(m_abandoning || m_error.has_value())) {
            fail("active planning window returned without selected completion");
        }
        if (stale) {
            if (!m_coordinator.selectedAlternative() && !m_abandoning) {
                fail("stale planning failure without alternative selection");
            }
            m_protection.reset();
            if (m_streamError) {
                streamFailure(std::move(*m_streamError));
                m_streamError.reset();
            }
        }
        const bool cancelledForFailure = m_protection && (rejection == Status::Stale || rejection == Status::Revoked);
        if (rejection && !cancelledForFailure && !m_abandoning && !(*rejection == Status::Stale && m_coordinator.selectedAlternative())) {
            fail(std::format("executor rejected planning window: status={}", static_cast<int>(*rejection)));
        }
        if (m_abandoning || m_protection || m_error) {
            m_coordinator.cancelSolve();
        } else if (m_pending && m_coordinator.ready()) {
            m_pending = false;
            if (auto result = m_coordinator.finish(); !result) {
                protect(std::move(result.error()));
            }
        }
        WindowSnapshot snapshot;
        if (m_backend.tryTakeWindowSnapshot(snapshot)) {
            m_snapshot = snapshot;
        }
        if (m_snapshot) {
            m_accounting.sample(*m_snapshot);
        }
        m_stats.protecting = m_protection.has_value();
        if (m_protection && !m_abandoning) {
            if (m_protection->rest && !m_upload && m_accounting.empty() && !m_error) {
                if (!m_accounting.matchesFailedRest(*m_protection->rest)) {
                    fail("protected rest does not match selected execution");
                } else {
                    m_stats.phase = WindowPhase::FailedRest;
                    m_leaving = m_backend.releaseWindows(m_epoch);
                }
            }
            return;
        }
        authorizeRecovery();
        if (m_upload && m_upload->identity.run && m_upload->identity.run != m_authorized) {
            cancel();
        }
        if (m_accounting.empty() && !m_upload) {
            if (m_abandoning || (!m_error && m_ended && m_accounting.rest() && !supplyHeld())) {
                m_leaving = m_backend.releaseWindows(m_epoch);
            } else if ((m_authorized || m_heldAtRest) && m_ended && m_coordinator.emptyAtRest()) {
                m_closingSupply = true;
                if (!m_accounting.settled()) {
                    fail("exhausted supply rest has incomplete command obligations");
                } else {
                    m_leaving = m_backend.releaseWindows(m_epoch, m_accounting.selected());
                }
            }
        }
    }

    std::string WindowExecution::activity() const {
        if (m_leaving) {
            return "waiting for service ownership";
        }
        if (m_protection) {
            return m_protection->latched ? "planning failed, finishing protected route" : "awaiting planning failure disposition";
        }
        if (supplyHeld()) {
            if (m_abandoning) {
                return "abandoning supply hold";
            }
            if (m_demand.mode() == ExecutorDemandMode::FeedHold) {
                return "supply held awaiting operator Resume";
            }
            if (m_restartSubmitted) {
                return "supply held awaiting automatic restart activation";
            }
            if (!m_authorized) {
                return "supply held awaiting acknowledged Run";
            }

            return m_upload ? "supply held uploading automatic restart" : "supply held awaiting geometry or automatic restart";
        }
        if (m_coordinator.selectedAlternative()) {
            return "executing on-path alternative";
        }
        if (m_upload) {
            return std::format("uploading window {} at chunk {}", m_upload->plan->window->id, m_upload->index);
        }

        return m_pending ? "awaiting planning result classification" : "servicing continuous planning windows";
    }
}
