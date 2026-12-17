"""Add intrusive Phase 7.5 timing only to a disposable latency source tree."""
from pathlib import Path
import sys

root = Path(sys.argv[1]).resolve()
assert root.is_relative_to(Path("build").resolve()) and (root / "src/include/LatencyProbe.h").exists()
assert not (root / "path_tempo").is_symlink() and not (root / "path_tempo/.git").exists()


def patch(name, pairs):
    path = root / name
    data = path.read_text()
    for old, new in pairs:
        assert data.count(old) == 1, old
        data = data.replace(old, new)
    path.write_text(data)


header = '''#pragma once
void traceStage(const char *name);
struct StageScope {
    const char *end;
    StageScope(const char *begin, const char *finish) : end(finish) {
        traceStage(begin);
    }

    ~StageScope() {
        traceStage(end);
    }
};
'''
(root / "src/include/StageScope.h").write_text(header)
patch("src/WindowPlanningCoordinator.cpp", [
    ('#include "LatencyProbe.h"', '''#include "LatencyProbe.h"
#include <ctime>

thread_local unsigned long traceEpoch{}, traceJob{};

void traceStage(const char *name) {
    timespec cpu{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu);
    latency::mark(name, traceEpoch, traceJob, cpu.tv_sec * 1000000000UL + cpu.tv_nsec);
}
'''),
    ('latency::mark("beginJob"', 'traceEpoch = work.target.epoch;\n                traceJob = serial;\n                latency::mark("beginJob"'),
    ('// Only abandonment', 'traceStage("caught");\n                    // Only abandonment'),
    ('thread.join();', 'thread.join();\n            latency::mark("workerJoin", job ? job->target.epoch : 0, serial);'),
    ('m_worker->job.reset();', 'm_worker->job.reset();\n        latency::mark("disposed", m_epoch, m_worker->serial);'),
    ('m_worker->shutdown();', 'const auto closing = m_worker->serial;\n            m_worker->shutdown();'),
    ('m_worker.reset();\n        }', 'm_worker.reset();\n            latency::mark("closed", m_epoch, closing);\n        }')])
patch("src/include/machine/TrajectoryCompiler.h", [
    ('#pragma once', '#pragma once\n#include "StageScope.h"'),
    ('throw Cancelled{};', 'traceStage("seen");\n                throw Cancelled{};')])
patch("src/TrajectoryCompiler.cpp", [
    ('const StageTimer compilationTimer', 'StageScope compileScope("compile", "compileEnd");\n        const StageTimer compilationTimer'),
    ('const StageTimer callbackTimer', 'StageScope callbackScope("callback", "callbackEnd");\n            const StageTimer callbackTimer'),
    ('quintic.shadowSpans.reserve(pieces.size());', 'StageScope proofScope("proof", "proofEnd");\n                quintic.shadowSpans.reserve(pieces.size());'),
    ('const auto planned = pathPlanner.solve', 'const auto planned = [&] {\n            StageScope solveScope("tempo", "tempoEnd");\n            return pathPlanner.solve'),
    ('pathTempoRequest, materializationCorrection);', 'pathTempoRequest, materializationCorrection);\n        }();'),
    ('const auto packetRanges =', 'StageScope packets("packets", "packetsEnd");\n        const auto packetRanges =')])
planner = root / "path_tempo/src/Planner.cpp"
refine = "groups.refine(settings);" if "groups.refine(settings);" in planner.read_text() else "groups.refine();"
patch("path_tempo/src/Planner.cpp", [
    ('std::vector<double> stationCaps(stationCount,', 'traceStage("pass");\n            std::vector<double> stationCaps(stationCount,'),
    ('auto floor = conservativeVelocityFloor', 'traceStage("floor");\n            auto floor = conservativeVelocityFloor'),
    ('auto maximumBaselineCorrection =', 'traceStage("baseline");\n            auto maximumBaselineCorrection ='),
    ('const bool proposed = detail::spatial::optimize', 'StageScope optimizeScope("optimize", "optimizeEnd");\n                    const bool proposed = detail::spatial::optimize'),
    ('for (std::size_t repairRound =', 'traceStage("repair");\n                for (std::size_t repairRound ='),
    (refine, 'StageScope refineScope("refine", "refineEnd");\n                    ' + refine)])
planner.write_text('#include "../../src/include/StageScope.h"\n' + planner.read_text())
patch("src/include/machine/PreparedTrajectoryExecutionDriver.h", [
    ("m_fence = fence;", 'latency::mark("fenceSeen", m_epoch);\n                    m_fence = fence;'),
    ("m_drained = true;", 'latency::mark("drained", m_epoch);\n                m_drained = true;')])
patch("src/include/LatencyProbe.h", [
    ("inline Record records[8192];", "inline Record records[32768];\n    inline std::atomic<bool> optimizing{};")])
patch("src/WindowPlanningCoordinator.cpp", [
    ('timespec cpu{};', '''if (std::string_view(name) == "optimize") {
        latency::optimizing = true;
    } else if (std::string_view(name) == "optimizeEnd") {
        latency::optimizing = false;
    }
    timespec cpu{};''')])
patch("tools/ngc_simulation_diagnostic.cpp", [
    ('(target == "ended"', '(target == "spatial" && solve == 4 && latency::optimizing)\n                || (target == "ended"')])
if "groups.refine(settings);" in planner.read_text():
    patch("src/include/machine/TrajectoryPlanner.h", [
        ('if (auto result = verifyContinuousPlan(plan.chunks);', 'StageScope routeScope("verify", "verifyEnd");\n            if (auto result = verifyContinuousPlan(plan.chunks);'),
        ('if (!continuousSeam(entry, executionSpanStart(plan.chunks.front()', 'traceStage("tails");\n            if (!continuousSeam(entry, executionSpanStart(plan.chunks.front()')])
    patch("src/include/LatencyProbe.h", [('inline std::atomic<bool> optimizing{};', 'inline std::atomic<bool> optimizing{}, verifying{};')])
    patch("src/WindowPlanningCoordinator.cpp", [
        ('timespec cpu{};', '''if (std::string_view(name) == "verify") {
        latency::verifying = true;
    } else if (std::string_view(name) == "verifyEnd") {
        latency::verifying = false;
    }
    timespec cpu{};''')])
    patch("tools/ngc_simulation_diagnostic.cpp", [
        ('(target == "ended"', '(target == "verify" && solve == 4 && latency::verifying)\n                || (target == "ended"')])
patch("src/WindowPlanningCoordinator.cpp", [
    ('            thread.join();', '            latency::mark("joining", job ? job->target.epoch : 0, serial);\n            thread.join();'),
    ('        m_worker->job.reset();', '        latency::mark("disposing", m_epoch, m_worker->serial);\n        m_worker->job.reset();')])
