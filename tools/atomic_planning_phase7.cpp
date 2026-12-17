#include <array>
#include <chrono>
#include <filesystem>
#include <print>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <vector>

#include "machine/MachineSessionManager.h"
#include "machine/MachineConfiguration.h"
#include "machine/ToolTable.h"
#include "utils.h"
#include "SimulationBenchmark.h"

int main(int argc, char **argv) {
    using namespace ngc;
    using namespace std::string_view_literals;
    if (argc != 5 || (argv[2] != "20"sv && argv[2] != "86400"sv)
            || (argv[3] != "1"sv && argv[3] != "50"sv) || (argv[4] != "legacy"sv && argv[4] != "shared"sv)) {
        std::println(stderr, "Expected program, limit (20 or 86400), multiplier (1 or 50), mode (legacy or shared)");
        return 2;
    }
    const auto limit = argv[2] == "20"sv ? 20.0 : 86400.0;
    const auto windows = argv[4] == "shared"sv ? SimulationWindowMode::Shared : SimulationWindowMode::Legacy;
    auto configuration = loadMachineConfiguration("machine.toml");
    ToolTable tools;
    if (!configuration || !tools.load()) {
        std::println(stderr, "Cannot load isolated configuration or tool table");
        return 1;
    }
    configuration->machineExecutor.reset();
    std::vector<std::tuple<std::string, std::string>> programs;
    for (const auto &path : std::array<std::filesystem::path, 4>{
            "autoload/hello.ngc", "autoload/world.ngc", "autoload/tool_change.ngc", argv[1]}) {
        auto source = readFile(path);
        if (!source) {
            std::println(stderr, "Cannot read {}", path.string());
            return 1;
        }
        programs.emplace_back(std::move(*source), path.string());
    }

    MachineSessionManager worker(*configuration, windows);
    const auto authority = worker.state().authority;
    worker.setTickMultiplier(argv[3] == "1"sv ? 1 : 50);
    ContinuousPlanningEffort effort;
    effort.boundaryAccelerationMode = ContinuousBoundaryAccelerationMode::Spatial;
    if (!worker.setSplineFitSolver(spline_detail::SplineFitSolver::VelocityTargetedBandedFairness)
            || !worker.setContinuousPlanningEffort(effort) || !worker.powerOn(authority)) {
        std::println(stderr, "Cannot configure or power Simulation");
        return 1;
    }

    std::size_t automaticResumes = 0;
    benchmark::start = benchmark::Clock::now();
    if (!worker.start(authority, programs, tools, true)) {
        std::println(stderr, "Simulation rejected program");
        return 1;
    }
    for (;;) {
        const auto snapshot = worker.snapshot();
        if (snapshot.status == SimulationStatus::Completed || snapshot.status == SimulationStatus::Error
                || snapshot.programElapsedSeconds >= limit) {
            break;
        }
        if (snapshot.status == SimulationStatus::Paused) {
            if (!worker.resume(authority)) {
                std::println(stderr, "Cannot resume program pause");
                return 1;
            }
            ++automaticResumes;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const auto observed = benchmark::elapsed();
    worker.stop(authority);
    worker.join();
    const auto finalSnapshot = worker.snapshot();
    const auto status = finalSnapshot.status == SimulationStatus::Completed ? "Completed"
        : finalSnapshot.status == SimulationStatus::Stopped ? "Stopped" : "Error";
    using namespace ngc::benchmark;
    const auto &p = finalSnapshot.trajectoryPlanning;
    const auto &w = p.windows;
    const auto &point = finalSnapshot.machinePosition;
    std::println("METRIC status={} observed={} wall={} executed={} resumes={} geometry={} worstTick={} ticks={}",
        status, observed, elapsed(), finalSnapshot.programElapsedSeconds, automaticResumes,
        finalSnapshot.geometryStream.preparationSeconds, finalSnapshot.maximumTickExecutionSeconds, finalSnapshot.servoTicks);
    std::println("METRIC x={} y={} z={} a={} b={} c={}", point.x, point.y, point.z, point.a, point.b, point.c);
    std::println("METRIC singleSeconds={} singlePlanned={} shared={}",
        p.totalPlanningSeconds - p.totalContinuousHorizonSeconds - p.rollingSearchSeconds,
        p.plannedDuration - (w.epoch ? 0 : planning.normal.seconds), w.epoch != 0);
    planning.normal.report("normal");
    planning.alternative.report("alternative");
    planning.published.report("published");
    planning.committedAlternative.report("committedAlternative");
    const auto compilation = [](const char *name, const ngc::ContinuousCompilationTiming &t) {
        std::println("METRIC {}Calls={} {}Seconds={} {}Tails={}", name, t.calls, name, t.totalSeconds, name, t.stopTailSeconds);
    };
    compilation("prefix", p.rollingPrefixProbeTimeLaw.compilation);
    compilation("suffix", p.rollingSuffixProbeTimeLaw.compilation);
    compilation("failed", p.failedRollingProbes);
    compilation("all", p.timeLaw.compilation);
    std::println("METRIC verified={} unsuccessful={} fingerprint={} peakChunks={}",
        planning.verified, planning.unsuccessful, planning.fingerprint, planning.peakChunks);
    std::println("METRIC peakMarkers={} successfulSeconds={} unsuccessfulSeconds={} maximumSolve={}",
        planning.peakMarkers, planning.successfulSeconds, planning.unsuccessfulSeconds, planning.maximumSolve);
    std::println("METRIC firstVerified={} firstPublication={} obsoleteSeconds={} minimumShared={}",
        planning.firstVerified, planning.firstPublication, planning.obsoleteSeconds, planning.minimumShared);
    std::println("METRIC firstMotion={} minimumLegacy={} waitBatch={} waitRefill={}",
        servo.firstMotion, servo.minimumLegacy, servo.waitBatch, servo.waitRefill);
    std::println("METRIC restartSum={} restartMax={} restarts={} spans={}",
        servo.restartSum, servo.restartMax, servo.restarts, servo.spans);
    std::println("METRIC markers={} chunks={} events={} peakLegacy={}",
        servo.markers, servo.chunks, servo.events, servo.peakLegacy);
    std::println("METRIC peakRoute={} maxSpans={} maxMarkers={} maxEvents={}",
        servo.peakRoute, servo.maxSpans, servo.maxMarkers, servo.maxEvents);
    std::println("METRIC rollingBoundaryCandidates={} rollingPrefixCacheHits={} rollingPrefixProbeFailures={} rollingSuffixProbeFailures={}",
        p.rollingBoundaryCandidates, p.rollingPrefixCacheHits, p.rollingPrefixProbeFailures, p.rollingSuffixProbeFailures);
    std::println("METRIC rollingSearchSeconds={}",
        p.rollingSearchSeconds);
    std::println("METRIC window_solves={} window_recoverySolves={} window_verifiedCandidates={} window_unsuccessfulSearches={}",
        w.solves, w.recoverySolves, w.verifiedCandidates, w.unsuccessfulSearches);
    std::println("METRIC window_obsoleteCandidates={} window_obsoleteFailures={} window_solveSeconds={} window_maximumSolveSeconds={}",
        w.obsoleteCandidates, w.obsoleteFailures, w.solveSeconds, w.maximumSolveSeconds);
    std::println("METRIC window_capacityRejections={} window_capacityRetries={} window_reservations={} window_commits={}",
        w.capacityRejections, w.capacityRetries, w.reservations, w.commits);
    std::println("METRIC window_admissions={} window_activations={} window_cancellations={} window_rejections={}",
        w.admissions, w.activations, w.cancellations, w.rejections);
    std::println("METRIC window_revocations={} window_successors={} window_alternatives={} window_terminalRests={}",
        w.revocations, w.successors, w.alternatives, w.terminalRests);
    std::println("METRIC window_supplyRests={} window_restartCommits={} window_restartActivations={} window_exhaustedClosures={}",
        w.supplyRests, w.restartCommits, w.restartActivations, w.exhaustedClosures);
    std::println("METRIC window_enteredChunks={} window_completedChunks={} window_markers={} window_normalSpans={}",
        w.enteredChunks, w.completedChunks, w.markers, w.normalSpans);
    std::println("METRIC window_alternativeSpans={} window_normalSeconds={} window_alternativeSeconds={} window_latchedFailures={}",
        w.alternativeSpans, w.normalSeconds, w.alternativeSeconds, w.latchedFailures);
    std::println("METRIC window_peakBytes={} window_peakTimingPieces={} window_peakCommands={} window_peakMessages={}",
        w.peakBytes, w.peakTimingPieces, w.peakCommands, w.peakMessages);
    std::println("METRIC window_peakTickets={} window_liveTickets={}",
        w.peakTickets, w.liveTickets);
    std::println("METRIC trigger={} braking={} tail={} polynomial={} tailSpans={}",
        servo.trigger, servo.braking, servo.tail, servo.polynomial, servo.tailSpans);
    std::println("METRIC forks={} forkSum={} forkMin={} forkMax={}", servo.forks, servo.forkSum, servo.forkMin, servo.forkMax);
    if (!finalSnapshot.error.empty()) {
        std::println(stderr, "{}", finalSnapshot.error);
    }

    return finalSnapshot.status == ngc::SimulationStatus::Error ? 1 : 0;
}
