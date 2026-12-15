#include "machine/WindowExecutionAccounting.h"

namespace ngc {
    void WindowExecutionAccounting::stage(Plan plan, Pool::Handle handle, Pool::Identity identity) {
        const auto id = plan->window->id;
        if (identity.entry == Pool::Entry::Initial) {
            m_selected = id;
        }
        m_tickets.emplace(id, Ticket{std::move(plan), handle, identity});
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
            return !std::exchange(ticket.admitted, true);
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
                m_rest.reset();
                m_awaitingRest = false;
                m_alternative = false;
            }

            return true;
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
            }
        }

        return true;
    }

    WindowExecution::WindowExecution(PlanningWindowBackend &backend, TrajectoryPlanner &planner, EpochId epoch, const ExecutorDemandController &demand)
        : m_backend(backend), m_planner(planner), m_demand(demand), m_coordinator(planner, {}), m_epoch(epoch) { }

    WindowExecution::~WindowExecution() {
        cancel();
    }

    void WindowExecution::fail(std::string error) {
        if (!m_error) {
            m_error = std::move(error);
        }
    }

    void WindowExecution::cancel() {
        if (m_upload) {
            const auto handle = m_upload->handle;
            if (m_backend.cancel(handle) != Pool::Status::Ok || !m_coordinator.cancelled(handle)) {
                fail("planning window private cancellation failed");
                return;
            }
            m_accounting.cancel(m_upload->plan->window->id);
            m_upload.reset();
        }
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
                if (failure.status == Pool::Status::Busy) {
                    return false;
                }
                return std::unexpected(std::format("window {} reservation failed: status={} required={} allowed={}",
                    w.id, static_cast<int>(failure.status), failure.required, failure.allowed));
            }
            if (!m_coordinator.bindUpload(*handle, identity.run)) {
                m_backend.cancel(*handle);
                return std::unexpected("planning window reservation identity mismatch");
            }
            m_accounting.stage(plan, *handle, identity);
            m_upload = Upload{std::move(plan), *handle, identity.run};

            return true;
        }
        auto &upload = *m_upload;
        const auto &stop = upload.plan->window->alternative;
        const auto count = upload.plan->items.size() + (stop ? stop->chunks.size() : 0);
        const bool committing = upload.index == count;
        if (committing && upload.run && !std::exchange(upload.yielded, true)) {
            // Only a subsequent service pass can renew this generation.
            m_authorized = 0;

            return false;
        }
        const auto status = committing ? m_backend.commit(upload.handle, m_planner) : m_backend.stage(upload.handle, upload.index);
        if (status == Pool::Status::Busy) {
            return false;
        }
        if (status != Pool::Status::Ok) {
            cancel();
            return std::unexpected(std::format("planning window {} failed: status={}",
                committing ? "commit" : "stage", static_cast<int>(status)));
        }
        if (committing) {
            m_restartSubmitted = upload.run != 0;
            m_upload.reset();
        } else {
            ++upload.index;
        }

        return true;
    }

    WindowExecution::Result WindowExecution::pump() {
        if (m_abandoning || m_pending || m_leaving || m_restartSubmitted || m_error) {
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
        const auto outcome = m_coordinator.solve();
        m_pending = outcome == WindowPlanningCoordinator::Outcome::Pending;
        m_exhausted |= outcome == WindowPlanningCoordinator::Outcome::Exhausted;

        return false;
    }

    void WindowExecution::authorizeRecovery() {
        m_authorized = 0;
        WindowSnapshot snapshot;
        if (m_backend.tryTakeWindowSnapshot(snapshot)) {
            m_snapshot = snapshot;
        }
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
        if (m_demand.epoch() == m_epoch && m_demand.mode() == ExecutorDemandMode::Run
                && s.demandAccepted && s.demandedMode == ExecutorDemandMode::Run
                && s.acknowledgedDemandGeneration == m_demand.lastGeneration()) {
            m_authorized = s.acknowledgedDemandGeneration;
        }
    }

    void WindowExecution::service(bool abandon, const WindowExecutionAccounting::Observer &notify) {
        using Status = Pool::Status;
        m_abandoning |= abandon;
        if (m_leaving) {
            if (m_backend.ownership() == WindowOwnership::Windows) {
                m_leaving = false;
            } else {
                return;
            }
        }
        Pool::Disposition reply;
        Plan plan;
        std::optional<Status> rejection;
        while (m_backend.poll(reply, plan)) {
            if (!m_accounting.disposition(reply, plan)) {
                fail("invalid planning window disposition");
            } else if (reply.status != Status::Ok && reply.status != Status::Retired) {
                if (!m_coordinator.observe(reply)) {
                    fail("unmatched planning window transaction");
                }
                const bool restart = reply.id.entry == Pool::Entry::Restart;
                if (restart) {
                    m_restartSubmitted = false;
                }
                const bool heldInitial = m_demand.mode() == ExecutorDemandMode::FeedHold && reply.status == Status::Stale
                    && reply.id.entry == Pool::Entry::Initial;
                const bool retry = restart && (reply.status == Status::Stale || reply.status == Status::Revoked);
                if (reply.status != Status::Activated && !heldInitial && !retry) {
                    rejection = reply.status;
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
        if (m_abandoning || (m_coordinator.selectedAlternative() && m_upload && !m_upload->run)) {
            cancel();
        }
        if (!m_accounting.drained(m_abandoning || m_error.has_value())) {
            fail("active planning window returned without selected completion");
        }
        if (rejection && !m_abandoning && !(*rejection == Status::Stale && m_coordinator.selectedAlternative())) {
            fail(std::format("executor rejected planning window: status={}", static_cast<int>(*rejection)));
        }
        if (m_pending && !m_abandoning) {
            m_pending = false;
            if (auto result = m_coordinator.finish(); !result) {
                fail(result.error());
            }
        }
        authorizeRecovery();
        if (m_upload && m_upload->run && m_upload->run != m_authorized) {
            cancel();
        }
        if (m_accounting.empty() && !m_upload) {
            if (m_abandoning || (!m_error && m_ended && m_accounting.rest() && !supplyHeld())) {
                m_leaving = m_backend.requestLegacy(m_epoch);
            } else if (m_authorized && m_ended && m_exhausted) {
                if (!m_accounting.settled()) {
                    fail("exhausted supply rest has incomplete command obligations");
                } else {
                    m_leaving = m_backend.requestLegacy(m_epoch, m_accounting.selected());
                }
            }
        }
    }

    std::string WindowExecution::activity() const {
        if (m_leaving) {
            return "waiting for legacy ownership";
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
