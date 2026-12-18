"""Build a private Linux NRT probe from the Phase 8 copier and runner."""
from pathlib import Path
import sys
import shutil

root = Path(sys.argv[1]).resolve()
dest = root / "source"
dest.mkdir(parents=True)
for directory in ("src", "tools", "tests"):
    shutil.copytree(directory, dest / directory)
shutil.copyfile("1002_3d.ngc", dest / "1002_3d.ngc")
cmake = Path("CMakeLists.txt").read_text().replace("set(IMGUI_DIR imgui)", f'set(IMGUI_DIR "{Path.cwd()}/imgui")')
for name in ("glfw", "tomlplusplus", "path_tempo"):
    cmake = cmake.replace(f"add_subdirectory({name}", f'add_subdirectory("{Path.cwd()}/{name}" {name}')
(dest / "CMakeLists.txt").write_text(cmake)


def edit(name, *pairs):
    path = dest / "src" / name
    data = path.read_text()
    for key, replacement in pairs:
        if data.count(key) != 1:
            raise ValueError((name, key))
        data = data.replace(key, replacement)
    path.write_text('#include <Bench.h>\n' + data)


edit("WindowPlanningCoordinator.cpp",
     ("try {\n                    if (options.checkpoint)", """bench::begin(work.planner.m_preparedChain ? int(work.target.scope) : -1, !work.planner.m_preparedChain || work.planner.m_preparedChainEnded, work.planner.m_preparedChain ? work.planner.m_windowTimingPieces : 1);
                try {
                    if (options.checkpoint)"""),
     ("worker.wake.release();", 'bench::mark("posted");\n            worker.wake.release();'),
     ("work.seconds =", "bench::finish();\n                work.seconds ="),
     ("++m_stats.obsoleteCandidates;", 'bench::mark("discard");\n            ++m_stats.obsoleteCandidates;'),
     ("++m_stats.solves;", """bench::mark("solve", long(seconds * 1e9), result && *result, m_obsolete);
        ++m_stats.solves;"""),
     ("m_worker->cancel.store(true,", 'bench::mark("cancel");\n            m_worker->cancel.store(true,'))
edit("WindowExecutionAccounting.cpp",
     ("auto handle = m_backend.reserve(plan, identity);", """bench::mark("reserve", w.id, plan->items.size() + (w.alternative ? w.alternative->chunks.size() : 0), int(entry));
            auto handle = m_backend.reserve(plan, identity);"""),
     ("++m_stats.commits;", 'bench::mark("commit", m_upload->identity.window);\n        ++m_stats.commits;'),
     ("++m_stats.admissions;", 'bench::mark("admit", reply.id.window);\n            ++m_stats.admissions;'),
     ("++m_stats.activations;", 'bench::mark("activate", reply.id.window);\n            ++m_stats.activations;'),
     ("++m_stats.restartActivations;", 'bench::mark("restart", reply.id.predecessor);\n                ++m_stats.restartActivations;'),
     ("m_stats.supplyRests += rest->supply;", """if (rest->supply) {
                bench::mark("rest", event.window);
            }
            m_stats.supplyRests += rest->supply;"""))
edit("MachineSession.cpp", ("m_commands.push_back(std::move(command));", """m_commands.push_back(std::move(command));
        bench::mark("queued");"""))
edit("ProgramExecutionController.cpp",
     ("while (auto command = m_commands.tryPop()) {", """while (auto command = m_commands.tryPop()) {
            bench::mark("dispatch");"""))
edit("include/machine/ExecutorDemandController.h",
     ("if (m_backend.publishDemand(demand)", """bench::mark("publish", demand.generation, int(mode), epoch);
            if (m_backend.publishDemand(demand)"""),
     ("const auto result = m_backend.publishDemand(demand);", """const auto result = m_backend.publishDemand(demand);
            bench::mark("forward", demand.generation, int(demand.mode), demand.epoch);"""))
edit("include/machine/MachineSessionManager.h",
     ("latest = backendSnapshot;", """bench::observe("frontend", backendSnapshot);
                    latest = backendSnapshot;"""))
edit("IpcExecutorBridge.cpp",
     ("m_snapshotProducer.publish(m_latestSnapshot);", """bench::observe("peer", m_latestSnapshot);
            m_snapshotProducer.publish(m_latestSnapshot);"""))
edit("WindowPeerBridge.cpp",
     ("++m_sent.routes;", """bench::mark("sent", m_sent.routes);
                ++m_sent.routes;"""),
     ("if (ipcTryPop(m_channels.uploads, *m_packet)) {", """if (const auto pending = ipcPending(m_channels.uploads)) {
                bench::mark("uploads", pending);
            }
            if (ipcTryPop(m_channels.uploads, *m_packet)) {"""))
edit("WindowFrontendProxy.cpp",
     ("++m_uploaded;", """bench::mark("upload", m_writer->id.window, index);
        ++m_uploaded;"""),
     ("m_writer->handle = handle;", """bench::mark("reserved", m_writer->id.window);
            m_writer->handle = handle;"""),
     ("acquire(m_channels.routes, m_route);", """if (ipcPending(m_channels.routes)) {
            if (bench::delay) {
                bench::delay = false;
                bench::mark("delay");
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            bench::mark("routes", ipcPending(m_channels.routes));
        }
        acquire(m_channels.routes, m_route);"""),
     ("if (!countDelivery(m_delivered.routes)) {", """bench::mark("delivered", m_delivered.routes);
                if (!countDelivery(m_delivered.routes)) {"""))
program = Path("tools/atomic_planning_validation.cpp").read_text()
program = program.replace("configuration->machineExecutor.reset();", """
    const auto requested = std::getenv("ACTION");
    const std::string_view action = requested ? requested : "normal";
    const bool ipc = std::getenv("PEER");
    const bool stop = action.starts_with("stop");
    const bool control = stop || action.starts_with("hold");
    const bool mdi = std::string_view(argv[1]) == "mdi.nc";
    bench::delay = action == "delay";
    std::atomic<bool> starve{action == "starve"};
    if (!ipc) {
        configuration->machineExecutor.reset();
    }""")
i = program.index("    MachineSessionManager worker")
j = program.index("    ContinuousPlanningEffort", i)
program = program[:i] + """
    if (mdi) {
        std::get<1>(programs.back()) = "<MDI>";
    }
    std::unique_ptr<MachineSessionManager> owner;
    if (ipc) {
        const std::filesystem::path peer = std::getenv("PEER");
        if (peer.filename() != "ngc_ipc_test_peer.exe" || !peer.is_absolute()) {
            return 2;
        }
        owner = std::make_unique<MachineSessionManager>(MachinePeerForTesting{
            .executable = peer, .deferPlanningAfterCommit = [&] { return starve.load(); }}, *configuration);
    } else {
        owner = std::make_unique<MachineSessionManager>(*configuration);
    }
    auto &worker = *owner;
    const auto authority = ipc ? worker.selectControlTarget(MachineControlTarget::Machine).value() : worker.state().authority;
    if (!ipc) {
        worker.setTickMultiplier(std::stoi(argv[2]));
    }
    bool sent = false;
    bool resumed = false;
    bool released = false;
""" + program[j:]
program = program.replace("    bool sent = false;", """    long polls = 0, snapshotTime = 0, longestSnapshot = 0;
    bool sent = false;""").replace("        const auto snapshot = worker.snapshot();", """        const auto beforeSnapshot = bench::now();
        const auto snapshot = worker.snapshot();
        const auto elapsed = bench::now() - beforeSnapshot;
        snapshotTime += elapsed;
        longestSnapshot = std::max(longestSnapshot, elapsed);
        ++polls;""")
program = program.replace("        if (snapshot.status == SimulationStatus::Paused) {", """
        if (starve && snapshot.supplyHeld) {
            bench::mark("release");
            starve = false;
            released = true;
        }
        if (control && !sent) {
            const auto since = bench::active.load();
            const bool target = action.ends_with("late") ? bench::ended && bench::now() - since >= 30000000
                : bench::scope == (action.ends_with("rest") ? 2 : 1) && (action.ends_with("rest") || snapshot.trajectoryBackendVelocity > 0);
            if (since && target && bench::active == since) {
                bench::mark("api", since, bench::scope, long(snapshot.trajectoryBackendVelocity * 1e6));
                const auto accepted = stop ? worker.stop(authority) : worker.feedHold(authority);
                bench::mark("return", bool(accepted));
                if (!accepted) {
                    return 3;
                }
                sent = true;
            }
        }
        if (snapshot.status == SimulationStatus::Paused) {
            bench::mark("paused");
            resumed = true;""")
program = program.replace("std::chrono::milliseconds(sparse ? 5000 : 10)", """std::chrono::microseconds(control || starve ? 250 : sparse ? 500000 : 10000)""")
program = program.replace("    worker.join();\n    const auto finalSnapshot", """    bench::mark("visible");
    bench::mark("snapshots", polls, snapshotTime, longestSnapshot);
    const bool resumedStopped = stop && worker.resume(authority);
    worker.join();
    const auto finalSnapshot""")
program = program[:program.index("    return finalSnapshot.status ==")] + """
    std::println("METRIC peakTickets={} pieces={} bytes={} commands={} messages={} recovery={} misses={} stale={} exhausted={} spans={} chunkSize={} region={} channels={}",
        w.peakTickets, w.peakTimingPieces, w.peakBytes, w.peakCommands, w.peakMessages, w.recoverySolves, w.unsuccessfulSearches,
        w.obsoleteFailures, w.exhaustedClosures, w.normalSpans + w.alternativeSpans, sizeof(PlanChunk), sizeof(IpcSharedRegion), sizeof(window_transport::Channels));
    if ((control && (!sent || (!stop && !resumed))) || (action == "starve" && (!released || !w.restartActivations))
            || resumedStopped || finalSnapshot.powerState != MachinePowerState::Off) {
        return 4;
    }

    return finalSnapshot.status == (stop ? SimulationStatus::Stopped : SimulationStatus::Completed) && !finalSnapshot.hasActiveMotion
        && !finalSnapshot.trajectoryBackendVelocity && !finalSnapshot.trajectoryBackendAcceleration
        && !finalSnapshot.trajectoryBackendQueuedExecutionItems && !w.liveTickets && (stop || w.enteredChunks == w.completedChunks)
        && (w.fence && int(*w.fence) == int(stop)) ? 0 : 1;
}
"""
(dest / "tools/ngc_simulation_diagnostic.cpp").write_text('#include <Bench.h>\n#include "machine/IpcProtocol.h"\n' + program)
