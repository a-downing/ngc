// Linux/glibc standalone NRT diagnostic. Link only into this test executable.
#include <malloc.h>
#include <sys/resource.h>

#include <atomic>
#include <fstream>
#include <print>

#include "machine/MachineSessionManager.h"
#include "machine/HostedExecutorRuntime.h"
#include "utils.h"

#define main poolTestMain
#include "PlanningWindowPoolTests.cpp"
#undef main

namespace {
    std::atomic_size_t live{}, peak{};

    void *track(void *pointer) {
        if (!pointer) {
            throw std::bad_alloc();
        }

        const auto bytes = malloc_usable_size(pointer);
        const auto current = live.fetch_add(bytes) + bytes;
        auto previous = peak.load();
        while (current > previous && !peak.compare_exchange_weak(previous, current)) { }

        return pointer;
    }

    void release(void *pointer) noexcept {
        if (pointer) {
            live -= malloc_usable_size(pointer);
            std::free(pointer);
        }
    }
}

void *operator new(std::size_t bytes) {
    return track(std::malloc(bytes ? bytes : 1));
}

void *operator new(std::size_t bytes, std::align_val_t alignment) {
    void *pointer = nullptr;
    if (posix_memalign(&pointer, static_cast<std::size_t>(alignment), bytes ? bytes : 1)) {
        throw std::bad_alloc();
    }

    return track(pointer);
}

void operator delete(void *pointer) noexcept { release(pointer); }
void operator delete(void *pointer, std::size_t) noexcept { release(pointer); }
void operator delete(void *pointer, std::align_val_t) noexcept { release(pointer); }
void operator delete(void *pointer, std::size_t, std::align_val_t) noexcept { release(pointer); }

namespace {
    const char *stateMode = "fixture";

    void report(const char *mode, const char *phase, unsigned iteration, std::size_t start, WindowExecutionDiagnostics stats = {}, std::size_t blocks = 0) {
        const auto end = live.load();
        const auto high = peak.load();
        rusage usage{};
        getrusage(RUSAGE_SELF, &usage);
        std::ifstream input("/proc/self/smaps_rollup");
        std::string line;
        std::size_t rss = 0;
        while (std::getline(input, line)) {
            if (line.starts_with("Rss:")) {
                rss = std::stoull(line.substr(4));
            }
        }
        std::println("{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}", stateMode, mode, phase, iteration, start, high, end, rss,
            usage.ru_maxrss, stats.commits, stats.alternatives, stats.obsoleteCandidates, stats.peakTickets, stats.liveTickets, blocks);
    }

    void verify(const Fixture &fixture, unsigned count) {
        PeerFixture peer;
        auto plan = packets(fixture, count, count == 1 ? 2 : 4096);
        if (count == 40) {
            SpanId id = 100;
            for (auto &item : plan->items) {
                auto &chunk = std::get<PlanChunk>(item);
                auto fill = [&](auto &array) {
                    auto polynomial = array[0];
                    do {
                        polynomial.id = ++id;
                    } while (array.push(polynomial));
                };
                fill(chunk.normalMotion);
                fill(chunk.stopTail);
            }
        }
        const auto handle = peer.stage(plan);
        const auto start = live.load();
        peak = start;
        check(peer.finish(handle) == Status::Ok, "peer Finish");
        report("portable", "finish", count, start);
        check(peer.pool.admit(boundary(plan)) == Status::Ok && peer.pool.revoke(handle), "peer admission");
        peer.acknowledge(handle);
        peer.reply(handle, Status::Ok);
        peer.reply(handle, Status::Revoked);
    }

    void simulate(const char *path, const char *mode, bool preserve) {
        const bool asynchronous = std::string_view(mode) == "worker";
        const bool shared = asynchronous || std::string_view(mode) == "shared";
        auto configuration = loadMachineConfiguration("machine.toml").value();
        configuration.machineExecutor.reset();
        ToolTable tools;
        check(tools.load().has_value(), "tools");
        std::vector<std::tuple<std::string, std::string>> programs;
        for (auto name : {"autoload/hello.ngc", "autoload/world.ngc", "autoload/tool_change.ngc", path}) {
            programs.emplace_back(readFile(name).value(), name);
        }
        MachineSessionManager worker(configuration, shared ? SimulationWindowMode::Shared : SimulationWindowMode::Legacy, {.enabled = asynchronous});
        auto authority = worker.state().authority;
        worker.setTickMultiplier(50);
        ContinuousPlanningEffort effort;
        effort.boundaryAccelerationMode = ContinuousBoundaryAccelerationMode::Spatial;
        check(worker.setSplineFitSolver(spline_detail::SplineFitSolver::VelocityTargetedBandedFairness)
            && worker.setContinuousPlanningEffort(effort) && worker.powerOn(authority), "power");
        for (unsigned i = 1; i <= 3; ++i) {
            auto start = live.load();
            peak = start;
            check(worker.start(authority, programs, tools, preserve), "start");
            WindowExecutionDiagnostics stats;
            std::size_t blocks = 0;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
            for (;;) {
                check(std::chrono::steady_clock::now() < deadline, "epoch timeout");
                auto snapshot = worker.snapshot();
                check(snapshot.status != SimulationStatus::Error, "execution");
                if (snapshot.status == SimulationStatus::Completed) {
                    blocks = snapshot.completedBlocks.size();
                    stats = snapshot.trajectoryPlanning.windows;
                    break;
                }
                if (snapshot.status == SimulationStatus::Paused) {
                    check(worker.resume(authority), "resume");
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            check(!stats.liveTickets && (!shared || stats.commits), "unsettled epoch");
            report(mode, path, i, start, stats, blocks);
        }
        worker.join();
    }
}

int main(int argc, char **argv) {
    if (argc == 1) {
        std::println("type,bytes");
#define SIZE(T) std::println(#T ",{}", sizeof(T))
        SIZE(Core);
        SIZE(Core::PlanSlot);
        SIZE(Core::WindowRuntime);
        SIZE(decltype(Core::m_events));
        SIZE(decltype(Core::WindowRuntime::events));
        SIZE(Pool::Slot);
        SIZE(HostedExecutorRuntime);
        SIZE(ngc::detail::MachineSessionHost);
        SIZE(MachineSession);
        SIZE(GeometryStreamProducer);
        SIZE(PreparedTrajectoryExecutionDriver);
        SIZE(WindowExecution);
        SIZE(TrajectoryPlanner);
        SIZE(PresentationTracker);
#undef SIZE
        return 0;
    }
    std::println("state,mode,phase,iteration,start,peak,end,rssKiB,hwmKiB,commits,alternatives,obsolete,peakTickets,liveTickets,completedBlocks");
    const auto baseline = live.load();
    if (argc == 2 && std::string_view(argv[1]) == "pool") {
        Fixture fixture;
        verify(fixture, 1);
        verify(fixture, 40);
        for (unsigned i = 1; i <= 3; ++i) {
            const auto start = live.load();
            peak = start;
            denseAdmission(fixture, DenseCase::Exact);
            denseAdmission(fixture, DenseCase::Miss);
            speculativeStaging(fixture);
            report("portable", "turnover", i, start);
        }
    } else if (argc == 4) {
        const auto state = std::string_view(argv[3]);
        check(state == "preserve" || state == "reset", "state");
        check(std::string_view(argv[2]) == "legacy" || std::string_view(argv[2]) == "shared" || std::string_view(argv[2]) == "worker", "mode");
        stateMode = argv[3];
        simulate(argv[1], argv[2], state == "preserve");
    } else {
        return 2;
    }
    report(argc == 2 ? "portable" : argv[2], "destroyed", 0, baseline);
}
