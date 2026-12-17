// Standalone Simulation probe. Run in a fresh fixture directory.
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


int main(int argc, char **argv) {
    using namespace ngc;
    using namespace std::string_view_literals;
    if (argc != 4 || (argv[3] != "legacy"sv && argv[3] != "shared"sv && argv[3] != "worker"sv)) {
        std::println(stderr, "usage: validation program multiplier legacy|shared|worker");
        return 2;
    }
    const auto windows = argv[3] == "legacy"sv ? SimulationWindowMode::Legacy : SimulationWindowMode::Shared;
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

    MachineSessionManager worker(*configuration, windows, WindowWorkerOptions{.enabled = argv[3] == "worker"sv});
    const auto authority = worker.state().authority;
    worker.setTickMultiplier(std::stoi(argv[2]));
    ContinuousPlanningEffort effort;
    effort.boundaryAccelerationMode = ContinuousBoundaryAccelerationMode::Spatial;
    if (!worker.setSplineFitSolver(spline_detail::SplineFitSolver::VelocityTargetedBandedFairness)
            || !worker.setContinuousPlanningEffort(effort) || !worker.powerOn(authority)) {
        std::println(stderr, "Cannot configure or power Simulation");
        return 1;
    }

    const bool sparse = std::filesystem::file_size(argv[1]) > 10000000;
    std::size_t automaticResumes = 0;
    const auto start = std::chrono::steady_clock::now();
    if (!worker.start(authority, programs, tools, true)) {
        std::println(stderr, "Simulation rejected program");
        return 1;
    }
    for (;;) {
        const auto snapshot = worker.snapshot();
        if (snapshot.status == SimulationStatus::Completed || snapshot.status == SimulationStatus::Error || snapshot.status == SimulationStatus::Stopped) {
            break;
        }
        if (std::chrono::steady_clock::now() - start > std::chrono::seconds(1500)) {
            (void)worker.stop(authority);
            worker.join();
            std::println(stderr, "Simulation timeout");
            return 1;
        }
        if (snapshot.status == SimulationStatus::Paused) {
            if (!worker.resume(authority)) {
                (void)worker.stop(authority);
                worker.join();
                std::println(stderr, "Cannot resume program pause");
                return 1;
            }
            ++automaticResumes;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(sparse ? 5000 : 10));
    }
    const auto observed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

    worker.join();
    const auto finalSnapshot = worker.snapshot();
    const auto status = finalSnapshot.status == SimulationStatus::Completed ? "Completed"
        : finalSnapshot.status == SimulationStatus::Stopped ? "Stopped" : "Error";

    const auto &p = finalSnapshot.trajectoryPlanning;
    const auto &w = p.windows;
    const auto &point = finalSnapshot.machinePosition;
    std::println("METRIC status={} observed={} wall={} executed={} resumes={} geometry={} worstTick={} ticks={}",
        status, observed, observed, finalSnapshot.programElapsedSeconds, automaticResumes,
        finalSnapshot.geometryStream.preparationSeconds, finalSnapshot.maximumTickExecutionSeconds, finalSnapshot.servoTicks);
    std::println("METRIC x={} y={} z={} a={} b={} c={}", point.x, point.y, point.z, point.a, point.b, point.c);
    std::uint64_t hash = 14695981039346656037ULL;
    for (const auto &block : finalSnapshot.completedBlocks) {
        hash = (hash ^ block.id) * 1099511628211ULL;
    }
    std::println("METRIC velocity={} acceleration={} queued={} blocks={} order={} markers={} entered={} completed={} terminal={} admissions={} activations={} revocations={}",
        finalSnapshot.trajectoryBackendVelocity, finalSnapshot.trajectoryBackendAcceleration, finalSnapshot.trajectoryBackendQueuedExecutionItems,
        finalSnapshot.completedBlocks.size(), hash, w.markers, w.enteredChunks, w.completedChunks, w.terminalRests, w.admissions, w.activations, w.revocations);
    std::println("METRIC rate={} mode={} solves={} solveSeconds={} maxSolve={} commits={} successors={} alternatives={} rests={} restarts={} rejected={} obsolete={} tickets={} fence={} error={}", argv[2], argv[3], w.solves, w.solveSeconds, w.maximumSolveSeconds, w.commits, w.successors, w.alternatives, w.supplyRests, w.restartActivations, w.rejections, w.obsoleteCandidates, w.liveTickets, w.fence ? int(*w.fence) : -1, finalSnapshot.error);

    return finalSnapshot.status == SimulationStatus::Completed && !finalSnapshot.hasActiveMotion
        && !finalSnapshot.trajectoryBackendVelocity && !finalSnapshot.trajectoryBackendAcceleration
        && !finalSnapshot.trajectoryBackendQueuedExecutionItems && !w.liveTickets && w.enteredChunks == w.completedChunks
        && (windows == SimulationWindowMode::Legacy || (w.fence && int(*w.fence) == 0)) ? 0 : 1;
}
