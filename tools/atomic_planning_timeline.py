"""Add bounded Phase 7.6 probes to a private Phase 7.5 latency tree."""
from pathlib import Path
import sys

root = Path(sys.argv[1])
assert root.name == 'source' and (root / 'src/include/LatencyProbe.h').exists()


def edit(file, *changes):
    path = root / 'src' / file
    text = path.read_text()
    for old, new in changes:
        assert text.count(old) == 1, (file, old, text.count(old))
        text = text.replace(old, new)
    path.write_text('#include "LatencyProbe.h"\n' + text if file.endswith('.cpp') and 'LatencyProbe.h' not in text else text)


edit('include/LatencyProbe.h', ('records[8192]', 'records[131072]'),
     ('    inline void demand(', '''
    inline thread_local unsigned long batch{}, index{}, ticks{};
    inline void point(const char *name, unsigned long id = 0, unsigned long value = 0, double seconds = 0, double extra = 0) {
        mark(name, batch, index, ticks, id, value, seconds, extra);
    }
    inline void demand('''))
edit('../tools/ngc_simulation_diagnostic.cpp', ('ToolTable tools;', '''if (const auto period = std::getenv("PERIOD_MS")) {
        config.simulation.schedulerPeriod = std::stoi(period) * config.simulation.servoPeriod;
    }
    ToolTable tools;'''))
edit('InProcessSimulationRuntime.cpp',
     ('if (multiplier > 1) {\n                    for', '''++latency::batch;
                latency::ticks = ticksThisPeriod;
                latency::index = 0;
                latency::point("wake", m_nrtRefillActive.load(), timing.missedPeriods, timing.latenessSeconds, m_rollingSupplyActive.load());
                if (multiplier > 1) {
                    for'''),
     ('for (std::uint64_t tick = 0;\n                     tick < ticksThisPeriod', '''latency::point("batch");
                double program = 0;
                for (std::uint64_t tick = 0;\n                     tick < ticksThisPeriod'''),
     ('const auto started = clock::now();\n                    serviceEmergencyStop();', '''latency::index = tick + 1;
                    const auto started = clock::now();
                    serviceEmergencyStop();'''),
     ('if (crossedChunk && tick + 1 < ticksThisPeriod)', '''program += m_executor->lastProgramSeconds();
                    if (crossedChunk) {
                        latency::point("cross");
                    }
                    if (crossedChunk && tick + 1 < ticksThisPeriod)'''),
     ('m_executorBatchActive.store(true, std::memory_order_release);\n                    }\n                }', '''latency::point("released");
                        m_executorBatchActive.store(true, std::memory_order_release);
                    }
                }
                latency::point("batchEnd", 0, 0, program);'''),
     ('const auto observation = m_core.lastTickObservation();', '''static thread_local unsigned long advancing{};
            static thread_local unsigned long heldBatch{}, heldTicks{};
            if (latency::batch != heldBatch) {
                heldBatch = latency::batch;
                heldTicks = 0;
            }
            heldTicks += after.state == BackendState::Held;
            if (latency::index == latency::ticks && latency::ticks) {
                latency::point("held", heldTicks);
            }
            const auto observation = m_core.lastTickObservation();
            if (route.second && route.second != advancing && observation.programSeconds > 0 && after.commanded.velocity.length() > 0) {
                advancing = route.second;
                latency::point("motion", advancing, after.lastBranch, observation.programSeconds);
            }'''))
edit('WindowPlanningCoordinator.cpp',
     ('        load();', '''        latency::mark("load", m_epoch, m_sequence, m_alternative);
        load();
        latency::mark("loaded", m_epoch, m_sequence, m_planner.m_windowTimingPieces);'''),
     ('const auto measured = Pool::measure', '''latency::mark("measure", m_epoch, window.id);
            const auto measured = Pool::measure'''),
     ('m_failure = capacity(nullptr);', '''latency::mark("measured", m_epoch, window.id);
                m_failure = capacity(nullptr);
                latency::mark("capacity", m_epoch, window.id);'''))
edit('WindowExecutionAccounting.cpp',
     ('auto handle = m_backend.reserve(plan, identity);', '''latency::mark("reserve", w.epoch, w.id, unsigned(entry), identity.predecessor, identity.run);
            auto handle = m_backend.reserve(plan, identity);'''),
     ('// Only a subsequent service pass', '''latency::mark("renew", m_epoch, upload.identity.window);
            // Only a subsequent service pass'''),
     ('const auto status = committing ?', '''latency::mark(committing ? "verifyCommit" : "stage", m_epoch, upload.identity.window, upload.index);
        const auto status = committing ?'''),
     ('m_authorized = s.acknowledgedDemandGeneration;', '''m_authorized = s.acknowledgedDemandGeneration;
            latency::mark("authorized", m_epoch, m_authorized, 0, m_snapshot->window, s.lastBranch);'''),
     ('if (!m_accounting.observe(event, notify))', '''if (std::holds_alternative<WindowRest>(event.effect) || std::holds_alternative<WindowDecision>(event.effect)) {
                latency::mark("ordered", m_epoch, event.window, event.effect.index());
            }
            if (!m_accounting.observe(event, notify))'''),
     ('if (!m_accounting.disposition(reply, plan))', '''latency::mark("reply", m_epoch, reply.id.window, unsigned(reply.status));
            if (!m_accounting.disposition(reply, plan))'''),
     ('if (auto result = m_coordinator.finish(); !result) {', '''auto result = m_coordinator.finish();
            latency::mark("classified", m_epoch, result ? unsigned(*result) : 99);
            if (!result) {'''),
     ('m_snapshot = snapshot;', '''latency::mark("windowSnapshot", m_epoch, snapshot.window, unsigned(snapshot.phase), snapshot.execution.acknowledgedDemandGeneration, snapshot.execution.lastBranch);
            m_snapshot = snapshot;'''))
edit('PlanningWindowPool.cpp',
     ('if (!m_ingress.tryPush(handle))', '''latency::mark("submit", d.id.epoch, d.id.window);
        if (!m_ingress.tryPush(handle))'''),
     ('m_lastChunk = ids.chunk;', '''latency::mark("commit", d.id.epoch, d.id.window);
        m_lastChunk = ids.chunk;'''),
     ('m_ready = handle;', '''latency::point("admit", d.id.window, d.id.predecessor);
            m_ready = handle;'''))
edit('ProductionExecutorWindows.cpp',
     ('w.id = w.active->id.window;', '''w.id = w.active->id.window;
        latency::point("activate", w.id, w.active->id.predecessor);'''),
     ('emitWindow({epoch, w.id, WindowDecision{chunk.branch, choice,', '''latency::point("decision", w.id, chunk.branch, unsigned(choice));
        emitWindow({epoch, w.id, WindowDecision{chunk.branch, choice,'''),
     ('emitWindow({epoch, w.id, WindowRest', '''latency::point("stationary", w.id, chunk.branch, supply);
            emitWindow({epoch, w.id, WindowRest'''))
edit('include/machine/MachineSessionManager.h',
     ('m_latestTimedBackendSnapshot = *latest;', '''latency::sample("reader", *latest);
                    m_latestTimedBackendSnapshot = *latest;'''),
     ('auto serviceResult = m_machineSession.serviceProgramOperation(', '''if (backendWorkAllowed) {
                    latency::mark("pass", epoch);
                }
                auto serviceResult = m_machineSession.serviceProgramOperation('''),
     ('const auto &operation = serviceResult.update;', '''const auto &operation = serviceResult.update;
                if (backendWorkAllowed || !operation.workDeferred) {
                    latency::mark("serviced", epoch, operation.pumped, unsigned(operation.state), operation.workDeferred);
                }'''),
     ('if(filled) {', '''latency::mark(filled ? "yield" : "sleep", epoch);
                if(filled) {'''))
edit('include/machine/PreparedTrajectoryExecutionDriver.h',
     ('m_fence = fence;', 'latency::mark("fenceSeen", m_epoch);\n                    m_fence = fence;'),
     ('m_drained = true;', 'latency::mark("drained", m_epoch);\n                m_drained = true;'))

if '--guard' in sys.argv:
    # Counterfactual at batch entry only. Exercise initial and recovery
    # searches, with the pacing source and every moving wait left intact.
    edit('include/LatencyProbe.h',
         ('inline bool delay{};', '''inline bool delay{};
    inline bool bypass{};
    inline std::atomic<unsigned long> committed{};'''))
    edit('../tools/ngc_simulation_diagnostic.cpp',
         ('ToolTable tools;', '''latency::bypass = std::getenv("BYPASS") != nullptr;
    ToolTable tools;'''))
    edit('InProcessSimulationRuntime.cpp',
         ('while ((m_nrtRefillActive.load(std::memory_order_acquire)', '''const auto guarded = [&] {
                            const auto kind = latency::solving.load();
                            return m_nrtRefillActive.load(std::memory_order_acquire)
                                && !(latency::bypass && (kind == 1 || kind == 3));
                        };
                        while ((guarded()'''),
         ('if (!m_nrtRefillActive.load(std::memory_order_acquire)', 'if (!guarded()'),
         ('m_core.servoTick(publishSnapshot);', '''static thread_local unsigned long observed{};
            const auto submitted = latency::committed.load();
            if (submitted != observed) {
                observed = submitted;
                latency::point("nextTick", observed);
            }
            m_core.servoTick(publishSnapshot);'''))
    edit('PlanningWindowPool.cpp',
         ('latency::mark("commit", d.id.epoch, d.id.window);', '''latency::mark("commit", d.id.epoch, d.id.window);
        latency::committed.store(d.id.window);'''))
    edit('include/machine/PreparedTrajectoryExecutionDriver.h',
         ('if(!m_forward.tryPop(message)) return false;', '''if (!m_forward.tryPop(message)) {
                latency::mark("empty", m_epoch);
                return false;
            }'''))
    edit('include/machine/GeometryStreamProducer.h',
         ('#pragma once', '#pragma once\n#include "LatencyProbe.h"'),
         ('++m_diagnostics.messagesPublished;', '''latency::mark("produced", m_epoch, m_sequence, m_forward.size());
            ++m_diagnostics.messagesPublished;'''))
