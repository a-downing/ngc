#include <LatencyProbe.h>
#include "machine/MachineSessionManager.h"
#include "machine/ToolTable.h"
#include "utils.h"

#include <print>
#include <sys/resource.h>
#include <string_view>

int main(int argc, char **argv) {
    using namespace ngc;
    using namespace std::chrono_literals;
    using namespace std::string_view_literals;
    if (argc != 6) {
        return 2;
    }

    const bool machine = std::string_view(argv[2]).starts_with("peer");
    const WindowWorkerOptions options{.enabled = std::string_view(argv[2]).ends_with("worker")};
    const bool hold = argv[4] == "hold"sv;
    const std::string_view target = argv[5];
    latency::delay = target == "obsolete" || target == "alternative" || target == "recovery";
    auto config = loadMachineConfiguration("machine.toml").value();
    if (target == "single") {
        config.simulation.schedulerPeriod = config.simulation.servoPeriod;
        latency::delay = true;
    }
    ToolTable tools;
    if (!tools.load()) {
        return 2;
    }
    std::vector<std::tuple<std::string, std::string>> programs;
    for (const auto path : {"autoload/hello.ngc", "autoload/world.ngc", "autoload/tool_change.ngc", static_cast<const char *>(argv[1])}) {
        programs.emplace_back(readFile(path).value(), path);
    }

    std::atomic<bool> starve{target == "supply"};
    std::unique_ptr<MachineSessionManager> host;
    if (machine) {
        host = std::make_unique<MachineSessionManager>(SharedMachinePeerForTesting{
            .executable = std::filesystem::absolute("../bin/ngc_ipc_test_peer.exe"),
            .deferPlanningAfterCommit = [&] { return starve.load(); },
            .worker = options
        }, config);
    } else {
        config.machineExecutor.reset();
        host = std::make_unique<MachineSessionManager>(config, argv[2] == "legacy"sv ? SimulationWindowMode::Legacy : SimulationWindowMode::Shared, options);
    }
    auto &worker = *host;
    const auto authority = machine ? worker.selectControlTarget(MachineControlTarget::Machine).value() : worker.state().authority;
    worker.setTickMultiplier(std::stoi(argv[3]));
    if (!worker.setSplineFitSolver(spline_detail::SplineFitSolver::VelocityTargetedBandedFairness)
            || !worker.setContinuousPlanningEffort({.boundaryAccelerationMode = ContinuousBoundaryAccelerationMode::Spatial})
            || !worker.powerOn(authority) || !worker.start(authority, programs, tools, true)) {
        return 2;
    }

    unsigned reads = 0;
    std::jthread reader([&](std::stop_token stop) {
        while (target == "busy" && !stop.stop_requested()) {
            (void)worker.snapshot();
            ++reads;
            std::this_thread::yield();
        }
    });
    const auto deadline = std::chrono::steady_clock::now() + 8s;
    std::optional<std::chrono::steady_clock::time_point> ended;
    bool requested = false;
    bool resumed = false;
    const char *result = "timeout";
    auto snapshot = worker.snapshot();
    while (std::chrono::steady_clock::now() < deadline) {
        snapshot = worker.snapshot();
        const int solve = latency::solving;
        const int route = latency::route;
        const auto speed = snapshot.trajectoryBackendVelocity;
        if (snapshot.status == SimulationStatus::Error || snapshot.status == SimulationStatus::Completed || snapshot.status == SimulationStatus::Stopped) {
            result = snapshot.status == SimulationStatus::Error ? "error" : snapshot.status == SimulationStatus::Stopped ? "stopped" : "completed";
            break;
        }
        if (requested && snapshot.status == SimulationStatus::Paused && !resumed) {
            latency::mark("paused");
            if (target != "supply") {
                result = "paused";
                break;
            }
            if (!worker.resume(authority)) {
                result = "resumeRejected";
                break;
            }
            resumed = true;
            latency::mark("resume");
        }
        if (resumed && speed > 0 && snapshot.trajectoryPlanning.windows.restartActivations) {
            result = "restarted";
            break;
        }
        if (!requested && snapshot.status == SimulationStatus::Paused) {
            (void)worker.resume(authority);
        }
        if (target == "late" && solve == 4 && !ended) {
            ended = std::chrono::steady_clock::now();
        }
        if (!requested && ((ended && solve == 4 && std::chrono::steady_clock::now() - *ended >= 30ms)
                || (target == "stationary" && (solve == 1 || solve == 4) && !speed)
                || (target == "initial" && (solve == 1 || solve == 4))
                || (target == "ended" && solve == 4)
                || ((target == "busy" || target == "outside") && !solve && speed > 0
                    && (argv[1] != "100k.nc"sv || snapshot.trajectoryPlanning.windows.commits >= 12 || (argv[2] == "legacy"sv && snapshot.servoTicks > 15000)))
                || (target == "moving" && solve == 2 && speed > 0)
                || (target == "relief" && solve == 2 && speed > 0.4)
                || ((target == "obsolete" || target == "single") && solve == 2 && (route == 2 || route == 4))
                || (target == "alternative" && route == 2 && speed > 0)
                || (target == "recovery" && solve == 3)
                || (target == "supply" && (machine ? snapshot.supplyHeld : route == 4)))) {
            latency::mark("entry", 0, solve, hold ? 3 : 4, route, snapshot.servoTicks, speed, snapshot.machinePosition.x);
            const auto accepted = hold ? worker.feedHold(authority) : worker.stop(authority);
            latency::mark(accepted ? "accepted" : "rejected", 0, latency::solving);
            starve = false;
            if (!accepted) {
                result = "rejected";
                break;
            }
            requested = true;
        }
        std::this_thread::sleep_for(200us);
    }
    latency::mark("visible");
    reader.request_stop();
    reader.join();
    if (snapshot.status != SimulationStatus::Stopped && snapshot.status != SimulationStatus::Completed && snapshot.status != SimulationStatus::Error) {
        (void)worker.stop(authority);
    }
    worker.join();
    latency::mark("joined");
    const auto final = worker.snapshot();
    const auto &w = final.trajectoryPlanning.windows;
    host.reset();
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    latency::mark("memory", w.epoch, usage.ru_maxrss, w.peakBytes, w.solves, w.commits, w.solveSeconds, w.normalSeconds, w.alternativeSeconds);
    latency::dump();
    std::println("{} {} {} {} {} {} {} {} {} {} {}", result, requested, reads, w.obsoleteCandidates, w.obsoleteFailures,
        w.alternatives, w.supplyRests, w.restartActivations, w.liveTickets, w.fence ? int(*w.fence) : -1, final.error);
}
