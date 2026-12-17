"""Extend the disposable 7.6 timeline. Run against a fresh latency tree."""
from pathlib import Path
import sys
import runpy

root = Path(sys.argv[1])
assert root.resolve().is_relative_to(Path('build').resolve())
edit = runpy.run_path(str(Path(__file__).with_name('atomic_planning_timeline.py')))['edit']
edit('include/LatencyProbe.h', ('records[131072]', 'records[262144]'))
edit('include/machine/GeometryStreamProducer.h',
     ('#pragma once', '#pragma once\n#include "LatencyProbe.h"'),
     ('auto value = std::make_unique<PreparedStreamMessage>', '''const auto sequence = m_sequence - 1;
            const auto *slice = std::get_if<PreparedGeometrySlice>(&message);
            latency::mark("offer", m_epoch, sequence, message.index(), m_chain, m_nextCommand - 1,
                slice ? slice->pieces.size() : 0, slice ? slice->commands.front().id : 0, m_forward.size());
            auto value = std::make_unique<PreparedStreamMessage>'''),
     ('++m_diagnostics.messagesPublished;', '''latency::mark("produced", m_epoch, sequence, m_forward.size());
            ++m_diagnostics.messagesPublished;'''),
     ('auto prepared = m_geometryPathMode', '''latency::mark("prepare", m_epoch, m_sequence, m_chain, m_continuous.front().id, m_continuous.size());
            auto prepared = m_geometryPathMode'''),
     ('return prepared;', '''latency::mark("prepared", m_epoch, m_sequence);
            return prepared;'''),
     ('if(!m_feedback.waitPop', '''latency::mark("barrier", m_epoch, m_sequence);
                if(!m_feedback.waitPop'''),
     ('if(predicate(value))', '''latency::mark("feedback", m_epoch, m_sequence);
                if(predicate(value))'''))
edit('include/machine/OwningSpscChannel.h',
     ('#pragma once', '#pragma once\n#include "LatencyProbe.h"'),
     ('while(!tryPush(std::move(value))) {', '''while(!tryPush(std::move(value))) {
                latency::mark("full", Capacity, m_head.load());'''),
     ('m_producerWaiting.store(false', '''latency::mark("space", Capacity, m_head.load());
                m_producerWaiting.store(false'''))
edit('include/machine/PreparedTrajectoryExecutionDriver.h',
     ('if (sequence != m_nextSequence)', '''latency::mark("consume", epoch, sequence, message.index(), m_forward.size());
            if (sequence != m_nextSequence)'''),
     ('if(!m_forward.tryPop(message)) return false;', '''if (!m_forward.tryPop(message)) {
                latency::mark("empty", m_epoch);
                return false;
            }'''))
edit('WindowPlanningCoordinator.cpp',
     ('if (auto failure = capacity(&slice))', '''latency::mark("scan", m_epoch, slice.sequence, m_later.size());
        if (auto failure = capacity(&slice))'''),
     ('m_sequence = slice.sequence;', '''latency::mark("scanned", m_epoch, slice.sequence);
        m_sequence = slice.sequence;'''),
     ('m_solving = true;\n        const auto entry', '''latency::mark("legal", m_epoch, m_sequence, m_ended, m_solveTarget.predecessor, m_planner.m_windowTimingPieces);
        m_solving = true;
        const auto entry'''))
edit('WindowExecutionAccounting.cpp',
     ('m_accounting.stage(upload.plan, handle, upload.identity);', '''latency::mark("associate", m_epoch, upload.identity.window);
        m_accounting.stage(upload.plan, handle, upload.identity);
        latency::mark("associated", m_epoch, upload.identity.window);'''))
edit('PlanningWindowPool.cpp',
     ('if (m_writer->plan && !verifyAssociations', '''latency::mark("executable", d.id.epoch, d.id.window);
        if (m_writer->plan && !verifyAssociations'''),
     ('slot.chunks[index] = index', '''latency::mark("copy", d.id.epoch, d.id.window, index, sizeof(PlanChunk));
        slot.chunks[index] = index'''),
     ('plan.window->alternative->chunks[index - d.normal.chunks];', '''plan.window->alternative->chunks[index - d.normal.chunks];
        latency::mark("copied", d.id.epoch, d.id.window, index);'''),
     ('const auto &chunk = chunks[i];\n                if (chunk.events', '''const auto &chunk = chunks[i];
                latency::mark("packet", d.id.epoch, d.id.window, i, chunk.normalMotion.size, chunk.markers.size);
                if (chunk.events'''),
     ('ids.chunk = chunk.id;', '''latency::mark("proof", d.id.epoch, d.id.window, i);
                ids.chunk = chunk.id;'''),
     ('if (path.packet(chunk))', '''latency::mark("ids", d.id.epoch, d.id.window, i);
                if (path.packet(chunk))'''),
     ('auto tailState = previous;', '''latency::mark("traversed", d.id.epoch, d.id.window, i);
                auto tailState = previous;'''),
     ('Handle handle;\n        if (m_deferred)', '''latency::point("poll");
        Handle handle;
        if (m_deferred)'''))
edit('include/machine/TrajectoryPlanner.h',
     ('&& chunk.events.size == 0 && verifyContinuousNormalMotion', '''&& chunk.events.size == 0 && (latency::mark("normal"), true) && verifyContinuousNormalMotion'''),
     ('&& verifyStopBranch(chunk, policy.limits) && trajectory_detail::withinPositionLimits', '''&& (latency::mark("tail"), true) && verifyStopBranch(chunk, policy.limits)
                && (latency::mark("position"), true) && trajectory_detail::withinPositionLimits'''))
