#include "WindowTestProgram.h"
#include "machine/PlanningWindowPool.h"
#include "machine/WindowTransport.h"
#include "machine/WindowPeerBridge.h"
#include "machine/WindowFrontendProxy.h"
#include "machine/WindowFrontendBackend.h"
#include "machine/PreparedTrajectoryExecutionDriver.h"
#include "machine/PresentationTracker.h"
#include "machine/MachineSession.h"
#include "machine/WindowPlanningCoordinator.h"
#include "machine/SimulationExecutor.h"
#include "machine/InProcessSimulationRuntime.h"
#include "machine/ProductionExecutorCore.h"
#include "machine/TrajectoryPlanner.h"

#ifdef __linux__
#include "machine/IpcExecutorBridge.h"
#endif

#include "utils.h"

#include <chrono>
#include <format>
#include <iostream>
#include <semaphore>
#include <stdexcept>
#include <thread>
#include <unordered_set>

namespace {
    using namespace ngc;
    using Pool = PlanningWindowPool;
    using Status = Pool::Status;
    using Entry = Pool::Entry;
    using Plan = std::shared_ptr<PlannedExecution>;

    void check(const bool condition, const char *message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    void physicalIdentifiers() {
        constexpr auto last = std::numeric_limits<std::uint64_t>::max();
        const PhysicalIds ids{7, last - 1, last - 3, last - 2};
        check(ids.fits(1, 3, 2), "final representable allocation");
        check(!ids.fits(2, 3, 2) && !ids.fits(1, 4, 2) && !ids.fits(1, 3, 3), "reject wrapping allocations");

        TrajectoryCompiler compiler;
        compiler.reset(7);
        const auto first = compiler.compile(SpindleStop{}).value();
        const auto abandoned = compiler.compile(MoveLine{{}, {1, 0, 0, 0, 0, 0}, 60}).value();
        const auto next = compiler.nextRouteIds();
        compiler.selectBoundary(first.branchState.position, first.branch);
        const auto selected = compiler.compile(SpindleStop{}).value();
        check(selected.epoch == 7 && selected.predecessorBranch == first.branch && selected.branch == selected.id
            && selected.id == next.chunk && selected.id > abandoned.id, "selection restores branch without recycling chunks");
        check(selected.normalMotion[0].id == next.span && next.span == abandoned.normalMotion[abandoned.normalMotion.size - 1].id + 1
            && selected.markers[0].id == next.marker && next.marker > abandoned.markers[0].id,
            "selection preserves execution span and marker allocation");
        check(selected.branchState.position.length() == 0, "selected physical origin");
    }

    PreparedGeometrySlice lineSlice(unsigned i) {
        const double x = 8.0 * i;
        const position_t from{x - 8.0, 0, 0, 0, 0, 0};
        PreparedCommandRecord line;
        line.id = i;
        line.command = MoveLine{from, {x, 0, 0, 0, 0, 0}, 60};
        line.metadata.pathMode = ExecutablePathMode::Continuous;
        line.metadata.pathTolerance = 0.01;
        auto geometry = prepareContinuousGeometry(std::array{line}, 0.01, from);
        check(geometry.has_value(), "prepare line");
        geometry->pieces.front().id = i;

        return {.epoch = 1, .sequence = i, .chain = 1, .commands = {line}, .pieces = geometry->pieces, .nominalDuration = 8};
    }

    void awaitPlanning(const PreparedTrajectoryExecutionDriver &driver) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (driver.planning()) {
            check(std::chrono::steady_clock::now() < deadline, "driver planning timeout");
            std::this_thread::yield();
        }
    }

    struct DriverFixture {
        bool asynchronous = false;
        explicit DriverFixture(TrajectoryLimits limits = {}) : driver(sim, demand, forward, feedback, cancelled, limits, 2) { }

        SimulationExecutor sim{0.001, MachineConfiguration{}};
        ExecutorDemandController demand{sim};
        PreparedGeometryForwardChannel forward;
        GeometryFeedbackChannel feedback;
        std::atomic<bool> cancelled{false};
        PreparedTrajectoryExecutionDriver driver;
        PresentationTracker tracker;
        std::vector<PreparedCommandId> markers;
        std::vector<ChunkId> entered;
        std::vector<position_t> stations;
        std::vector<position_t> selectedStations;
        PreparedCommandId completed = 0;
        GeometrySequence sequence = 0;

        void send(auto message) {
            message.epoch = 1;
            message.sequence = ++sequence;
            check(forward.tryPush(std::make_unique<PreparedStreamMessage>(std::move(message))), "fixture forward channel");
        }

        void start(unsigned lines = 8, bool close = true) {
            check(driver.begin(), "window driver start");
            PreparedCommandRecord spindle;
            spindle.id = 1;
            send(PreparedStandaloneCommand{.command = spindle, .displayGeometry = {}});
            for (unsigned i = 1; i <= lines; ++i) {
                auto slice = lineSlice(i);
                auto &piece = slice.pieces.front();
                piece.primaryCommand = piece.sourceCommands.front() = piece.activationStations.front().command = i + 1;
                piece.completesThrough = i + 1;
                slice.commands.front().id = i + 1;
                slice.commands.front().presentation.modalGCodes = {std::to_string(i + 1)};
                send(PreparedBlockLifecycleMessage{.lifecycle = {{i, "motion", "test", static_cast<int>(i)},
                    BlockLifecyclePhase::Completed}, .throughCommand = i + 1});
                send(std::move(slice));
            }
            if (!close) {
                return;
            }
            send(PreparedBlockLifecycleMessage{.lifecycle = {{9, "outer", "test", 9}, BlockLifecyclePhase::Completed},
                .throughCommand = 9});
            send(PreparedContinuousEnd{.chain = 1});
            send(PreparedSynchronizationFence{.fence = 1});
        }

        void service(bool pump = true, bool expectFailure = false) {
            if (!asynchronous) {
                awaitPlanning(driver);
            }
            driver.serviceBackend([](const ExecutionEvent &) {}, [&](const SelectedExecutionEffect &effect) {
                tracker.observeSelected(effect);
                if (!driver.planningDiagnostics().windows.chain) {
                    if (effect.completed) {
                        completed = effect.completed;
                    }
                    if (effect.entered) {
                        check(effect.entered->events.size == 1, "standalone output entered");
                    }
                    return;
                }
                if (effect.entered) {
                    check(entered.empty() || entered.back() < effect.entered->id, "monotonic selected chunks");
                    entered.push_back(effect.entered->id);
                    if (!stations.empty()) {
                        for (const auto &marker : effect.entered->markers) {
                            const auto &span = effect.entered->normalMotion[marker.span];
                            selectedStations.push_back(evaluateExecutionPolynomial(span, marker.parameter).state.position);
                        }
                    }
                }
                if (effect.activated) {
                    if (!stations.empty()) {
                        const auto error = (stations.at(markers.size()) - selectedStations.at(markers.size())).length();
                        if (!(error <= 1e-6)) {
                            throw std::runtime_error(std::format("activation {} station error {}", effect.activated, error));
                        }
                    }
                    markers.push_back(effect.activated);
                    check(effect.activated == markers.size() + 1 && tracker.snapshot().activePresentation.modalGCodes.front()
                        == std::to_string(effect.activated), "ordered selected logical activation");
                }
                if (effect.completed) {
                    completed = effect.completed;
                }
            });
            if (pump) {
                for (unsigned i = 0; i < 64; ++i) {
                    if (!driver.pumpOne([](const MachineCommand &, const ExecutionItem &) {},
                            [&](const InterpreterBlockLifecycle &record, PreparedCommandId through) {
                                tracker.observeOrderedLifecycle(record, through);
                            })) {
                        break;
                    }
                }
            }
            if (driver.error() && !(expectFailure && driver.failedPosition())) {
                throw std::runtime_error(*driver.error());
            }
        }

        void untilMoving(unsigned lines = 8, bool close = true) {
            start(lines, close);
            for (unsigned i = 0; i < 1000 && entered.empty(); ++i) {
                service();
                sim.advanceTick();
            }
            check(!entered.empty() && markers.size() == 1 && completed == 1, "entered first window");
        }
    };

    struct WorkerGate {
        std::binary_semaphore reached{0};
        std::binary_semaphore release{0};
        std::atomic<bool> escaped{false};

        WindowWorkerOptions block(WindowFailureScope target, bool after) {
            return {[this, target, after](WindowFailureScope scope, bool completed, const std::atomic<bool> &) {
                if (scope == target && completed == after) {
                    reached.release();
                    if (!release.try_acquire_for(std::chrono::seconds(5))) {
                        escaped = true;
                    }
                }
            }};
        }
    };

    void workerControl(WindowFailureScope target, bool hold, bool duringTiming = false, bool exact = false) {
        WorkerGate gate;
        DriverFixture f;
        auto options = gate.block(target, hold);
        if (duringTiming) {
            options.checkpoint = {};
            options.timingCheckpoint = [&, checks = 0]() mutable {
                if (++checks == 3) {
                    gate.reached.release();
                    if (!gate.release.try_acquire_for(std::chrono::seconds(5))) {
                        gate.escaped = true;
                    }
                }
            };
        }
        if (!exact && options.checkpoint) {
            options.checkpoint = [block = std::move(options.checkpoint), initial = true](auto scope, bool completed, const auto &cancel) mutable {
                if (initial) {
                    initial = !completed;
                    return;
                }
                block(scope, completed, cancel);
            };
        }
        f.asynchronous = true;
        f.driver.configureWindowWorker(std::move(options));
        f.start();
        SessionCommandQueue commands;
        ProgramExecutionController controller(f.demand, f.driver, commands);
        controller.begin(1);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
        while (!gate.reached.try_acquire_for(std::chrono::microseconds(50))) {
            check(std::chrono::steady_clock::now() < deadline, "missing worker checkpoint");
            f.service();
            f.sim.advanceTick();
            if (target == WindowFailureScope::Restart && !f.entered.empty() && !f.driver.supplyHeld()) {
                // Withhold all delivery through the moving decision and rest.
                for (unsigned i = 0; i < 60000 && f.sim.currentSnapshot().state == BackendState::Running; ++i) {
                    f.sim.advanceTick();
                }
            }
        }
        if (target == WindowFailureScope::Moving) {
            for (unsigned i = 0; i < 250; ++i) {
                f.sim.advanceTick();
            }
            check(f.sim.currentSnapshot().commanded.velocity.length() > 0, "moving control requires motion");
        }
        check(f.driver.supplyHeld() == (target == WindowFailureScope::Restart), "worker entry route");
        const auto control = [&](auto command, ExecutorDemandMode mode) {
            const auto prior = f.demand.lastGeneration();
            check(commands.tryPush(command), "enqueue while worker blocked");
            controller.service(f.sim.currentSnapshot(), false);
            check(f.demand.lastGeneration() > prior && f.demand.mode() == mode, "publish before worker release");
            f.sim.advanceTick();
            const auto snapshot = f.sim.currentSnapshot();
            check(snapshot.demandAccepted && snapshot.demandedMode == mode
                && snapshot.acknowledgedDemandGeneration == f.demand.lastGeneration() && !gate.escaped,
                "executor consumes demand before worker release");
        };
        if (hold) {
            control(FeedHold{}, ExecutorDemandMode::FeedHold);
            for (unsigned i = 0; i < 5000 && !controller.paused(); ++i) {
                f.service(false);
                f.sim.advanceTick();
                controller.service(f.sim.currentSnapshot(), false);
            }
            check(controller.paused() && f.sim.currentSnapshot().state == BackendState::Held, "pause during solve");
            control(Resume{}, ExecutorDemandMode::Run);
        }
        control(Stop{}, ExecutorDemandMode::Stop);
        f.service(false);
        gate.release.release();
        for (unsigned i = 0; i < 10000 && !f.driver.epochDrained(); ++i) {
            f.sim.advanceTick();
            f.service(false);
        }
        check(!gate.escaped && f.driver.epochDrained() && f.driver.epochFence()->result == EpochResult::Stopped
            && !f.driver.windowOutstanding() && !f.driver.planningDiagnostics().windows.liveTickets,
            "worker Stop drains after cancellation");
    }

    struct SimulationSession {
        MachineConfiguration configuration;
        InProcessSimulationRuntime runtime;
        MachineSession session;

        explicit SimulationSession()
            : runtime(configuration), session(configuration.unit, InterpretationMode::Simulation, runtime, {}) {
            check(session.powerOn(), "power Simulation session");
        }

        void advance(ExecutionSnapshot &snapshot, double seconds) {
            runtime.advanceImmediate(seconds);
            runtime.endpoint().tryTakeSnapshot(snapshot);
        }

        auto service(const ExecutionSnapshot &snapshot, bool allowed = true) {
            return session.serviceProgramOperation(snapshot, false, 64, [=] { return allowed; },
                [](auto update) { update(); }, [](const auto &, const auto &, const auto &, auto) {});
        }
    };

    bool stationary(const MotionState &state) {
        return state.velocity.length() == 0 && state.acceleration.length() == 0;
    }

    bool stationaryAtOrigin(const MotionState &state) {
        return state.position.length() == 0 && stationary(state);
    }

    void modalCompletionOrder() {
        SimulationSession simulation;
        auto &session = simulation.session;
        ExecutionSnapshot snapshot{};
        for (bool mdi : {false, true}) {
            const auto epoch = session.beginExecutionEpoch(StartProgram{
                .programs = {{"G20 G90\nG1 F60 X0.01\nG91\nG1 X0.01\nM30\n", mdi ? "mdi.ngc" : "modal.ngc"}},
                .preserveState = mdi,
                .activity = mdi ? MachineActivity::Mdi : MachineActivity::Program,
            }, snapshot.commanded.position);
            check(epoch.has_value(), "start modal epoch");
            bool completed = false;
            for (unsigned step = 0; step < 10000 && !completed; ++step) {
                simulation.advance(snapshot, 0.001);
                const auto result = simulation.service(snapshot);
                check(!result.update.error, "modal execution");
                completed = result.update.state == ProgramOperationState::Completed;
            }
            const auto &blocks = session.presentationTracker().snapshot().completedBlocks;
            const unsigned offset = mdi ? 5 : 0;
            check(completed && blocks.size() == offset + 5 && stationary(snapshot.commanded) && std::abs(snapshot.commanded.position.x - 0.02) < 1e-8,
                "modal completion and preserved history");
            for (unsigned i = 0; i < 5; ++i) {
                const auto &block = blocks[offset + i];
                check(block.id == i + 1 && block.line == static_cast<int>(i + 1), "motion must not overtake modal closures");
            }
            (void)session.finishExecutionEpoch(ExecutionEpochOutcome::Completed);
        }
        check(session.powerOff(), "power off modal session");
    }

    void sessionFenceOrder() {
        SimulationSession simulation;
        auto &session = simulation.session;

        position_t origin{};
        for (unsigned i = 0; i < 8; ++i) {
            const bool stopping = i >= 2;
            const bool snapshotFirst = i % 2 == 0;
            session.presentationTracker().reset();
            const auto program = i < 4 ? "M2\n" : i < 6 ? "G20 G90 G1 X1 F60\nX2\nM2\n" : "G20 G90 G38.3 X1 F60\nM2\n";
            const auto epoch = session.beginExecutionEpoch(StartProgram{.programs = {{program, "fence.ngc"}}}, origin);
            check(epoch.has_value(), "fresh program registration");
            ExecutionSnapshot before{};
            if (!stopping || i >= 4) {
                for (unsigned step = 0; step < 10000; ++step) {
                    simulation.advance(before, 0.001);
                    const auto result = simulation.service(before, true);
                    check(result.update.state == ProgramOperationState::Running, "no completion before terminal demand");
                    if (stopping ? before.state == BackendState::Running : session.driver().state() == PreparedDriverState::Completed) {
                        break;
                    }
                }
            }
            if (stopping) {
                check(session.coordinator().commands().tryPush(Stop{}), "queue fence Stop");
                check(simulation.service(before, false).update.state == ProgramOperationState::Holding, "Stop awaits stationary observation");
            }
            ExecutionSnapshot terminal{};
            for (unsigned step = 0; step < 10000; ++step) {
                simulation.advance(terminal, 0.001);
                if (terminal.state == BackendState::Held && terminal.epoch == *epoch
                        && terminal.demandedMode == (stopping ? ExecutorDemandMode::Stop : ExecutorDemandMode::Idle)) {
                    break;
                }
            }
            check(terminal.epoch == *epoch && terminal.state == BackendState::Held, "stationary terminal snapshot");
            origin = terminal.commanded.position;
            auto first = simulation.service(snapshotFirst ? terminal : before, !snapshotFirst);
            if (!snapshotFirst && session.driver().windowOutstanding()) {
                simulation.advance(terminal, 0.001);
                first = simulation.service(before);
            }
            check(first.update.state != ProgramOperationState::Completed && first.update.state != ProgramOperationState::StopComplete
                && !first.update.error && session.executionEpochActive() && session.programExecution().active()
                && session.driver().epochDrained() != snapshotFirst, "one observation cannot finalize the session");
            auto final = simulation.service(snapshotFirst ? before : terminal, true);
            if (session.driver().windowOutstanding()) {
                simulation.advance(terminal, 0.001);
                final = simulation.service(terminal);
            }
            check(final.update.state == (stopping ? ProgramOperationState::StopComplete : ProgramOperationState::Completed)
                && session.driver().epochDrained() && session.driver().epochFence()->epoch == *epoch
                && session.driver().epochFence()->generation == terminal.acknowledgedDemandGeneration,
                "join exact acknowledgement and fence in either order");
            if (i >= 6) {
                const auto &events = snapshotFirst ? final.effects.backendEvents : first.effects.backendEvents;
                check(std::ranges::any_of(events, [](const ExecutionEvent &event) {
                    const auto *move = std::get_if<TriggeredMoveCompleted>(&event);
                    return move && move->status == TriggeredMoveStatus::Aborted;
                }), "aborted probe drained without command completion");
            }
            if (i >= 4) {
                check(session.driver().epochFence()->partial.chunk && session.presentationTracker().snapshot().completedBlocks.empty(),
                    "partial and queued commands stay incomplete");
            }
            (void)session.finishExecutionEpoch(stopping ? ExecutionEpochOutcome::Stopped : ExecutionEpochOutcome::Completed);
        }
        check(session.powerOff(), "power off fenced session");
    }

    void overrideSealedIdle(bool emergency) {
        SimulationSession simulation;
        auto &session = simulation.session;
        check(session.beginExecutionEpoch(StartProgram{.programs = {{"M2\n", "idle.ngc"}}}, {}).has_value(),
            "start final Idle race");
        ExecutionSnapshot before{};
        for (unsigned step = 0; step < 10000 && session.driver().state() != PreparedDriverState::Completed; ++step) {
            simulation.advance(before, 0.001);
            simulation.service(before);
        }
        ExecutionSnapshot idle{};
        simulation.advance(idle, 0.001);
        check(idle.demandedMode == ExecutorDemandMode::Idle && simulation.service(before).update.state == ProgramOperationState::Holding
            && session.driver().epochDrained(), "fence first waits for final Idle");
        if (emergency) {
            simulation.runtime.requestEmergencyStop(EmergencyStopSource::Gui);
        } else {
            check(session.coordinator().commands().tryPush(Stop{}), "Stop during Idle drain");
            check(simulation.service(idle).update.state == ProgramOperationState::Holding, "old Idle cannot acknowledge Stop");
        }
        ExecutionSnapshot latest{};
        simulation.advance(latest, 0.001);
        const auto final = simulation.service(latest);
        check(final.update.state == (emergency ? ProgramOperationState::Error : ProgramOperationState::StopComplete)
            && session.driver().epochFence()->result == EpochResult::Completed, "protection overrides pending completion");
        ExecutionEpochFence extra;
        check(!simulation.runtime.endpoint().planningWindows()->pollFence(extra), "protective override cannot duplicate the fence");
        (void)session.finishExecutionEpoch(emergency ? ExecutionEpochOutcome::Failed : ExecutionEpochOutcome::Stopped);
    }

    void sessionWindows() {
        SimulationSession simulation;
        auto &session = simulation.session;
        const auto epoch = session.beginExecutionEpoch(StartProgram{.programs = {{
            "G20 G90 G64 P0.001\nG0 X0.1\nM3 S500\nG1 X0.2 F6\nX0.3\nM0\nM5\nG38.3 X0.5 F6\nG1 X0.6\nM2\n",
            "windows.ngc"}}}, {});
        check(epoch.has_value(), "start program session");
        ExecutionSnapshot snapshot{};
        bool paused = false;
        bool probe = false;
        bool window = false;
        for (unsigned i = 0; i < 10000; ++i) {
            simulation.advance(snapshot, 0.01);
            window |= simulation.runtime.endpoint().planningWindows()->ownership() == WindowOwnership::Windows;
            const auto result = session.serviceProgramOperation(snapshot, false, 64, [] { return true; },
                [](auto update) { update(); }, [&](const auto &, const ExecutionItem &item, const auto &, auto) {
                    if (const auto *move = std::get_if<TriggeredMove>(&item)) {
                        check(paused && !probe && !session.driver().windowOutstanding(), "probe after service handoff");
                        probe = simulation.runtime.configureSyntheticInput(move->moveId, {0.4, 0, 0, 0, 0, 0});
                    }
                });
            if (result.update.error) {
                throw std::runtime_error(*result.update.error);
            }
            if (result.update.state == ProgramOperationState::Paused) {
                check(window && !paused && session.presentationTracker().snapshot().spindleRunning
                    && std::abs(snapshot.commanded.position.x - 0.3) < 1e-8, "M0 follows selected rest");
                paused = true;
                check(session.coordinator().commands().tryPush(Resume{}), "resume window M0");
            }
            if (result.update.state == ProgramOperationState::Completed) {
                check(probe && !session.presentationTracker().snapshot().spindleRunning
                    && snapshot.demandedMode == ExecutorDemandMode::Idle && std::abs(snapshot.commanded.position.x - 0.6) < 1e-8,
                    "probe reconciliation and final Idle");
                (void)session.finishExecutionEpoch(ExecutionEpochOutcome::Completed);
                check(session.powerOff(), "program session power off");
                return;
            }
        }
        throw std::runtime_error(session.driver().activity());
    }

    struct CamHistory {
        std::vector<std::uint64_t> activations;
        std::vector<std::uint64_t> completions;

        bool operator==(const CamHistory &) const = default;
    };

    CamHistory camRecovery(bool starve) {
        CamHistory history;
        unsigned n87830 = 0;
        MachineConfiguration configuration;
        auto &limits = configuration.trajectory;
        limits.rapidSpeed = 3.33 * 60;
        limits.pathJerk = 500;
        limits.lookaheadDuration = 5;
        constexpr auto inf = std::numeric_limits<double>::infinity();
        limits.axisVelocity = {3.33333333333, 3.33333333333, 3.33333333333, inf, inf, inf};
        limits.axisAcceleration = {10, 10, 10, inf, inf, inf};
        limits.axisJerk = {500, 500, 500, inf, inf, inf};
        limits.axisPosition.minimum = {-14, 0, -8.5, -inf, -inf, -inf};
        limits.axisPosition.maximum = {13.75, 33.25, 0.001, inf, inf, inf};
        GeometryStreamPolicy policy;
        policy.splineVelocityLimits = {
            .pathAcceleration = limits.pathAcceleration, .pathJerk = limits.pathJerk,
            .axisVelocity = limits.axisVelocity, .axisAcceleration = limits.axisAcceleration, .axisJerk = limits.axisJerk,
        };
        InProcessSimulationRuntime runtime(configuration);
        MachineSession session(configuration.unit, InterpretationMode::Simulation, runtime, limits, policy);
        ToolTable tools;
        tools.set(7, {7, 0, 0, 2, 0, 0, 0, 0.25, {}});
        check(session.setToolTable(tools) && session.powerOn(), "power CAM session");
        session.driver().setContinuousPlanningEffort({.boundaryAccelerationMode = ContinuousBoundaryAccelerationMode::Spatial});

        // Keep the tool-change logic independent of operator autoload files.
        constexpr auto toolChange = R"NGC(
sub _tool_change[#tool_number] {
    print["probing tool ", #tool_number]
    G90
    G49
    G20
    G53 G0 Z#5163
    alert["Install tool ", #tool_number]
    M0
    G10 L2 P9 X-13.940 Y2.895 Z-6.560
    G59.3
    G0 X0 Y0
    G0 Z4
    G38.3 F50 Z0
    if #5070 == 0 { return 0 }
    G91 G0 Z0.25
    G90 G38.3 F10 Z0
    if #5070 == 0 { return 0 }
    print["tool probe Z: ", #5063]
    G10 L11 P#tool_number Z0
    G53 G0 Z#5163
    return 1
}
)NGC";
        auto source = readFile(std::filesystem::path(NGC_TEST_DIR) / "1002_3d.ngc");
        check(source.has_value(), "read CAM input");
        const auto first = source->find("N55 ");
        const auto last = source->find("N77140 ");
        check(first < last && last != std::string::npos, "CAM section bounds");
        source->erase(first, last - first);
        source->insert(source->find("N88265 "), "G49\n");
        source->insert(source->find('\n', source->find("N15 G20")) + 1, "G10 L2 P1 Z-5\n");

        StartProgram start{.programs = {
            {"let #hello = 12345\nprint[\"hello.ngc\"]\n", "hello.ngc"},
            {"let #world = 12345\n", "world.ngc"},
            {toolChange, "tool_change.ngc"},
            {std::move(*source), "1002_3d.ngc"},
        }};
        check(session.beginExecutionEpoch(std::move(start), {}).has_value(), "start CAM epoch");

        ExecutionSnapshot snapshot{};
        unsigned pauses = 0;
        unsigned probes = 0;
        bool withheld = false;
        bool observed = false;
        bool continued = false;
        const auto &stats = session.driver().planningDiagnostics().windows;
        for (unsigned pass = 0; pass < 200000; ++pass) {
            // Leave the fifteenth normal route resident without a successor.
            // No scheduler delay or race with a worker is needed to reach S.
            const bool delay = starve && !withheld && stats.chain && stats.commits == 15 + stats.terminalRests;
            // Give every moving exit except the chosen one a committed
            // successor. Terminal routes need clock progress to retire.
            const bool refill = !delay && stats.remainingAlternative > 0 && !session.driver().supplyHeld()
                && stats.activations == stats.commits;
            withheld |= delay;
            if (!refill) {
                runtime.advanceImmediate(delay ? 10.0 : 0.005);
            } else {
                std::this_thread::sleep_for(std::chrono::microseconds(100));
            }
            runtime.endpoint().tryTakeSnapshot(snapshot);
            const auto result = session.serviceProgramOperation(snapshot, false, delay ? 0 : 64, [] { return true; },
                [&](auto update) {
                    update();
                    if (stats.markers > history.activations.size()) {
                        const auto &active = session.presentationTracker().snapshot().activePresentation.activeBlocks;
                        history.activations.push_back(active.empty() ? 0 : active.back().id);
                        if (!active.empty() && active.back().text.contains("N87830")) {
                            check(++n87830 == 1, "duplicate N87830 activation");
                        }
                    }
                }, [&](const auto &, const ExecutionItem &item, const auto &captured, auto) {
                    if (const auto *move = std::get_if<TriggeredMove>(&item)) {
                        ++probes;
                        check(pauses == 1 && runtime.configureSyntheticInput(move->moveId,
                            move->target + captured.tool.offset - captured.activeToolOffset), "CAM tool probe");
                    }
                });
            if (result.update.error) {
                throw std::runtime_error(*result.update.error);
            }
            const auto &view = session.presentationTracker().snapshot();
            if (result.update.state == ProgramOperationState::Paused) {
                ++pauses;
                check(probes == 0 && session.coordinator().commands().tryPush(Resume{}), "resume CAM M0");
            }
            if (stats.successors == 15 && !stats.supplyRests) {
                continued = true;
            }
            if (delay) {
                const auto &active = view.activePresentation.activeBlocks;
                check(stats.successors == 14 && stats.supplyRests == 1 && !active.empty()
                    && active.back().text.contains("N84270") && stationary(snapshot.commanded), "N84270 activated on junction blend before S");
                check(std::ranges::none_of(view.completedBlocks, [](const auto &block) {
                    return block.text.contains("N84270");
                }), "retained section still owns N84270 completion");
                observed = true;
            }
            if (result.update.state == ProgramOperationState::Completed) {
                check(pauses == 1 && probes == 2 && !view.spindleRunning, "CAM ordered tool change and spindle stop");
                {
                    check(stats.supplyRests == unsigned(starve) && observed == starve && continued != starve && stats.markers == 2234
                        && stats.restartActivations == stats.supplyRests && stats.enteredChunks == stats.completedChunks
                        && !stats.liveTickets && stats.fence == EpochResult::Completed, "CAM route and settlement");
                }
                check(std::ranges::count_if(view.completedBlocks, [](const auto &block) {
                    return block.text.contains("N84270");
                }) == 1 && view.completedBlocks.size() == 2253, "CAM selected completions");
                check(snapshot.demandedMode == ExecutorDemandMode::Idle && stationary(snapshot.commanded)
                    && (snapshot.commanded.position - position_t{2.3116, 9.1742, 0, 0, 0, 0}).length() < 1e-8, "CAM final stationary pose");
                (void)session.finishExecutionEpoch(ExecutionEpochOutcome::Completed);
                check(session.powerOff(), "power off CAM session");

                check(n87830 == 1 && history.activations.size() == stats.markers, "CAM selected activation history");
                for (const auto &block : view.completedBlocks) {
                    history.completions.push_back(block.id);
                }

                return history;
            }
        }
        throw std::runtime_error(std::format("CAM recovery did not finish, starve {} commits {} active {} queued {} {}", starve, stats.commits, snapshot.activeChunk, snapshot.queuedExecutionItems, session.driver().activity()));
    }

    void sessionRecovery(bool stopDuringSolve) {
        WorkerGate gate;
        SimulationSession simulation;
        auto &session = simulation.session;
        std::string program = "G20 G91 G64 P0.0001\nM3 S500\nG1 F60\n";
        for (unsigned i = 0; i < 820; ++i) {
            program += "X0.01\n";
        }
        program += "M0\nM5\nM2\n";
        check(session.beginExecutionEpoch(StartProgram{.programs = {{program, "recovery.ngc"}}}, {}).has_value(),
            "start recovery session");
        bool queued = false;
        bool paused = false;
        bool supplied = false;
        double rest = 0;
        if (stopDuringSolve) {
            session.driver().configureWindowWorker(gate.block(WindowFailureScope::Restart, false));
        }
        ExecutionSnapshot snapshot{};
        for (unsigned i = 0; i < 20000; ++i) {
            if (stopDuringSolve && !queued && gate.reached.try_acquire()) {
                queued = session.coordinator().commands().tryPush(Stop{});
                gate.release.release();
                check(queued && !gate.escaped, "Stop queued during restart");
            }
            // Withhold NRT service for the entire resident route.
            simulation.advance(snapshot, session.driver().windowOutstanding() ? 12.0 : 0.01);
            const auto result = simulation.service(snapshot);
            if (result.update.error) {
                throw std::runtime_error(*result.update.error);
            }
            if (session.driver().supplyHeld() && !supplied) {
                supplied = true;
                rest = snapshot.commanded.position.x;
                check(rest > 0 && rest < 8.2 && session.presentationTracker().snapshot().spindleRunning,
                    "intermediate supply wait retains spindle");
            }
            if (result.update.state == ProgramOperationState::Paused) {
                check(!stopDuringSolve && supplied && !paused && std::abs(snapshot.commanded.position.x - 8.2) < 1e-8,
                    "M0 visible only after recovered route");
                paused = true;
                check(session.coordinator().commands().tryPush(Resume{}), "resume recovered M0");
            }
            if (result.update.state == ProgramOperationState::StopComplete) {
                check(queued && supplied && snapshot.commanded.position.x == rest && !session.driver().windowOutstanding(),
                    "Stop queued during recovery solve prevents departure");
                (void)session.finishExecutionEpoch(ExecutionEpochOutcome::Stopped);
                check(session.powerOff(), "power off stopped session");

                return;
            }
            if (result.update.state == ProgramOperationState::Completed) {
                check(paused && snapshot.demandedMode == ExecutorDemandMode::Idle
                    && !session.presentationTracker().snapshot().spindleRunning, "recovered session reaches final Idle");
                (void)session.finishExecutionEpoch(ExecutionEpochOutcome::Completed);
                check(session.powerOff(), "power off recovered session");

                return;
            }
        }
        throw std::runtime_error(session.driver().activity());
    }

    void sessionFailure(bool stop) {
        SimulationSession simulation;
        auto &session = simulation.session;
        std::string program = "G20 G91 G64 P0.0001\nM3 S500\nG1 F60\n";
        for (unsigned i = 0; i < 820; ++i) {
            program += "X0.01\n";
        }
        program += "G1 X1 F0\nM2\n";
        check(session.beginExecutionEpoch(StartProgram{.programs = {{program, "failure.ngc"}}}, {}).has_value(),
            "start protected session");
        ExecutionSnapshot snapshot{};
        unsigned errors = 0;
        for (unsigned i = 0; i < 60000; ++i) {
            simulation.advance(snapshot, 0.001);
            const auto result = simulation.service(snapshot);
            for (const auto &message : result.effects.statusMessages) {
                if (message.kind == InterpreterStatusKind::Error) {
                    ++errors;
                    check(session.driver().protectedFailure() == message.text && session.driver().windowOutstanding()
                        && snapshot.state == BackendState::Running, "prompt failure during trusted motion");
                    if (stop) {
                        check(session.coordinator().commands().tryPush(Stop{}), "override protected execution");
                    }
                }
            }
            if (result.update.state == (stop ? ProgramOperationState::StopComplete : ProgramOperationState::Error)) {
                check(errors == 1 && result.update.stoppedPosition && !session.driver().windowOutstanding()
                    && snapshot.state == BackendState::Held && stationary(snapshot.commanded) && result.update.stoppedPosition->x == snapshot.commanded.position.x
                    && snapshot.demandedMode == (stop ? ExecutorDemandMode::Stop : ExecutorDemandMode::Run), "session failure at rest");
                (void)session.finishExecutionEpoch(stop ? ExecutionEpochOutcome::Stopped : ExecutionEpochOutcome::Failed);
                check(session.interpreter().machine().checkpoint().position.x == snapshot.commanded.position.x
                    && session.interpreter().statusMessages().size() == 1, "reconcile failed position and report once");
                check(session.beginExecutionEpoch(StartProgram{.programs = {{"M2", "next.ngc"}}}, snapshot.commanded.position).has_value(),
                    "new epoch after protected failure");
                (void)session.finishExecutionEpoch(ExecutionEpochOutcome::Abandoned);
                check(session.powerOff(), "power off after failure");
                return;
            }
            if (result.update.state == ProgramOperationState::Completed || result.update.error) {
                throw std::runtime_error(result.update.error.value_or("invalid program completed"));
            }
        }
        throw std::runtime_error(session.driver().activity());
    }

    void driverHoldBeforeAdmission() {
        DriverFixture f;
        f.start();
        for (unsigned i = 0; i < 100; ++i) {
            f.sim.advanceTick();
            f.service(false);
            for (unsigned j = 0; j < 32 && !(f.driver.windowOutstanding() && f.driver.hasPendingPublication()); ++j) {
                if (!f.driver.pumpOne([](const MachineCommand &, const ExecutionItem &) {})) {
                    break;
                }
            }
            if (!f.driver.windowOutstanding() || !f.driver.planningDiagnostics().windows.chain) {
                if (f.driver.hasPendingPublication()) {
                    f.service();
                }
                continue;
            }
            if (f.driver.hasPendingPublication()) {
                while (f.driver.hasPendingPublication()) {
                    check(f.driver.pumpOne([](const MachineCommand &, const ExecutionItem &) {}), "commit before Hold");
                }
                break;
            }
        }
        check(f.driver.windowOutstanding() && f.demand.request(1, ExecutorDemandMode::FeedHold), "hold before admission");
        f.sim.advanceTick();
        f.service();
        check(f.entered.empty() && f.demand.request(1, ExecutorDemandMode::Run), "explicit Resume before entry");
        for (unsigned i = 0; i < 20 && f.entered.empty(); ++i) {
            f.sim.advanceTick();
            f.service();
        }
        check(!f.entered.empty() && f.entered.front() > 2, "fresh identifiers after initial rejection");
        check(f.demand.request(1, ExecutorDemandMode::Stop), "stop moving window");
        f.sim.serviceImmediate();
        check(!f.demand.request(1, ExecutorDemandMode::Run), "Run cannot replace consumed Stop while closing");
        for (unsigned i = 0; i < 2000 && f.driver.windowOutstanding(); ++i) {
            f.sim.advanceTick();
            f.service(false);
        }
        check(!f.driver.windowOutstanding() && f.completed == 1 && f.tracker.snapshot().completedBlocks.empty(),
            "abandoned moving command earns no completion");
    }

    void driverProofFailure(bool afterSelection) {
        TrajectoryLimits limits;
        limits.axisPosition.maximum.x = 12.1;
        DriverFixture f(limits);
        f.untilMoving();
        if (afterSelection) {
            // Let the speculative result become obsolete before classification.
            for (unsigned i = 0; i < 60000 && f.sim.currentSnapshot().state == BackendState::Running; ++i) {
                f.sim.advanceTick();
            }
        }
        const auto initial = f.sim.currentSnapshot().commanded.position;
        for (unsigned i = 0; i < 60000 && f.driver.windowOutstanding(); ++i) {
            f.service(true, true);
            f.sim.advanceTick();
        }
        const auto snapshot = f.sim.currentSnapshot();
        const auto &stats = f.driver.planningDiagnostics().windows;
        check(stats.latchedFailures == 1 && stats.failedRests == 1 && !stats.liveTickets && !stats.restartActivations,
            "protected failure diagnostics survive chain cleanup");
        check(f.driver.protectedFailure() && f.driver.error() == f.driver.protectedFailure() && f.driver.failedPosition()
            && snapshot.state == BackendState::Held && snapshot.demandedMode == ExecutorDemandMode::Run
            && snapshot.commanded.position.x <= 12.1 && f.feedback.size() == 0 && !f.driver.supplyHeld(),
            "infeasible continuation fails on the protected route");
        check(afterSelection ? snapshot.commanded.position.x == initial.x : snapshot.commanded.position.x > initial.x,
            "failed recovery stays at S, moving failure reaches S");
    }

    void driverCancelled(bool fault) {
        DriverFixture f;
        f.untilMoving();
        if (fault) {
            f.sim.latchEmergencyStop();
        } else {
            f.send(PreparedFailure{.error = "cancelled preparation"});
            f.cancelled.store(true);
        }
        f.sim.advanceTick();
        f.driver.serviceBackend();
        if (fault) {
            check(f.driver.error().has_value(), "backend fault immediately visible");
        } else {
            f.sim.advanceTick();
            f.service(false);
            check(f.driver.protectedFailure() == "cancelled preparation" && !f.driver.error()
                && f.demand.mode() == ExecutorDemandMode::Run, "preserve stream failure without controlled Stop");
            check(f.demand.request(1, ExecutorDemandMode::FeedHold), "hold protected route");
            for (unsigned i = 0; i < 10000 && f.sim.currentSnapshot().state != BackendState::Held; ++i) {
                f.sim.advanceTick();
            }
            f.service(false);
            const auto held = f.sim.currentSnapshot().commanded.position.x;
            for (unsigned i = 0; i < 20; ++i) {
                f.sim.advanceTick();
            }
            check(f.driver.windowOutstanding() && f.sim.currentSnapshot().commanded.position.x == held
                && !f.driver.failedPosition(), "held cursor is not failed rest");
            check(f.demand.request(1, ExecutorDemandMode::Run), "resume protected route");
        }
        for (unsigned i = 0; i < 60000 && f.driver.windowOutstanding(); ++i) {
            f.sim.advanceTick();
            if (fault) {
                f.driver.serviceBackend();
            } else {
                f.service(false, true);
            }
        }
        check(!f.driver.windowOutstanding() && f.driver.state() == PreparedDriverState::Error
            && f.sim.planningWindows()->ownership() == WindowOwnership::Service, "failure drains and releases ownership");
        if (!fault) {
            const auto snapshot = f.sim.currentSnapshot();
            check(f.driver.error() == "cancelled preparation" && f.driver.failedPosition()
                && snapshot.commanded.position.x == f.driver.failedPosition()->x && snapshot.commanded.velocity.length() == 0
                && snapshot.demandedMode == ExecutorDemandMode::Run && f.completed > 1 && f.completed < 9
                && f.tracker.snapshot().completedBlocks.size() == f.completed - 1 && f.feedback.size() == 0,
                "only selected protected effects complete, no synchronization release");
        }
    }

    void mixedRecovery() {
        std::vector<PreparedCommandRecord> records;
        position_t from{};
        const auto add = [&](position_t to, bool circle = false) {
            auto &record = records.emplace_back();
            record.id = records.size() + 1;
            record.presentation.modalGCodes = {std::to_string(record.id)};
            record.metadata.pathMode = ExecutablePathMode::Continuous;
            record.metadata.pathTolerance = 0.01;
            if (circle) {
                record.command = MoveArc{from, to, {from.x, 1, 0}, {0, 0, 1}, 30};
            } else {
                record.command = MoveLine{from, to, record.id % 2 ? 45.0 : 60.0};
            }
            from = to;
        };
        add({1, 0, 0, 0, 0, 0});
        add({2, 0, 0, 0, 0, 0});
        add(from, true);
        add({3, 0, 0, 0, 0, 0});
        for (unsigned i = 1; i <= 50; ++i) {
            add({3 + 0.02 * i, 0.00001 * i * i, 0, 0, 0, 0});
        }
        add({5, 0.075, 0, 0, 0, 0});
        add({6, 0.125, 0, 0, 0, 0});
        auto geometry = prepareContinuousGeometry(records, 0.01, {});
        check(geometry.has_value(), "mixed recovery geometry");
        for (auto kind : {PreparedPieceKind::JunctionBlend, PreparedPieceKind::RetainedArcSection, PreparedPieceKind::ClusterSpline}) {
            check(std::ranges::find(geometry->pieces, kind, &PreparedPathPiece::kind) != geometry->pieces.end(), "mixed path piece");
        }
        const auto run = [&](bool starve) {
            TrajectoryLimits limits;
            limits.lookaheadDuration = 0.05;
            DriverFixture f(limits);
            // Compute the first owning station on the original unsplit geometry.
            // Later pieces can reference the same command without activating it.
            for (const auto &piece : geometry->pieces) {
                CurveEvaluationWorkspace workspace;
                for (const auto &station : piece.activationStations) {
                    if (station.command == f.stations.size() + 2) {
                        f.stations.push_back(positionAtDistance(*piece.curve, station.curveDistance, workspace));
                    }
                }
            }
            check(f.stations.size() == records.size(), "mixed source activation stations");
            check(f.driver.begin(), "mixed epoch");
            f.send(PreparedGeometrySlice{.chain = 1, .commands = records, .pieces = geometry->pieces});
            f.send(PreparedContinuousEnd{.chain = 1});
            f.send(PreparedProgramEnd{});
            const auto &stats = f.driver.planningDiagnostics().windows;
            for (unsigned i = 0; i < 100000 && f.driver.state() != PreparedDriverState::Completed; ++i) {
                f.sim.advanceTick();
                const auto snapshot = f.sim.currentSnapshot();
                check(!snapshot.faultCode, "mixed route backend fault");
                if (!starve || snapshot.state != BackendState::Running) {
                    f.service();
                }
            }
            const auto endpoint = f.sim.currentSnapshot().commanded;
            check(f.driver.state() == PreparedDriverState::Completed && (from - endpoint.position).length() <= 1e-8
                && stationary(endpoint) && stats.markers == records.size()
                && f.completed == records.back().id && !stats.liveTickets && (starve ? stats.restartActivations > 0 : !stats.supplyRests),
                "mixed path reaches selected endpoint");
            return f.markers;
        };
        check(run(false) == run(true), "starvation preserves mixed feed and repeated-position activation order");
    }

    void continuousPlaneChanges() {
        InterpreterSession session(Machine::Unit::Inch, InterpretationMode::Simulation);
        session.setPrograms({{
            "G20 G90 G91.1 G64 P0.01\n"
            "G17 G1 X1 F30\n"
            "G18\n"
            "G2 X2 Z1 K1\n"
            "G19 G2 Y1 Z2 J1\n"
            "G17 G3 X3 Y2 Z2.1 I1\n"
            "G1 X3.02\n"
            "G18 G1 X3.04\n"
            "X4\n"
            "G19 G64 P0.005 X5\n"
            "G17 G91 X1\n", "planes.ngc"}});
        session.compile([](const auto &callback) { callback(); });
        check(session.compiled(), "compile mixed-plane program");
        session.begin();

        DriverFixture f;
        PreparedGeometryForwardChannel prepared;
        GeometryStreamProducer producer(session, prepared, f.feedback, f.cancelled);
        if (!producer.run(1)) {
            throw std::runtime_error(producer.diagnostics().lastFailure);
        }
        check(producer.diagnostics().continuousEndsPublished == 3, "only scale and distance mode split the mixed-plane path");
        check(f.driver.begin(), "begin mixed-plane execution");

        PreparedForwardMessage message;
        bool cluster = false;
        while (prepared.tryPop(message)) {
            if (const auto *slice = std::get_if<PreparedGeometrySlice>(message.get())) {
                for (const auto &record : slice->commands) {
                    check(record.metadata.pathTolerance == (record.id < 8 ? 0.01 : 0.005), "preserve G64 scale");
                    if (record.id >= 2 && record.id <= 4) {
                        const auto &arc = std::get<MoveArc>(record.command);
                        if (record.id == 2) {
                            check(arc.axis().y == -1 && arc.center().z == 1 && arc.to().x == 2, "G18 clockwise XZ arc");
                        } else if (record.id == 3) {
                            check(arc.axis().x == -1 && arc.center().y == 1 && arc.to().z == 2, "G19 clockwise YZ arc");
                        } else {
                            check(arc.axis().z == 1 && arc.center().x == 3 && arc.to().z == 2.1, "G17 counterclockwise helix");
                        }
                    }
                }
                cluster |= std::ranges::any_of(slice->pieces, [](const auto &piece) {
                    return piece.kind == PreparedPieceKind::ClusterSpline;
                });
            }
            check(f.forward.tryPush(std::move(message)), "forward mixed-plane stream");
        }

        constexpr std::array planes{"G17", "G18", "G19", "G17", "G17", "G18", "G18", "G19", "G17"};
        std::vector<double> speeds;
        for (unsigned tick = 0; tick < 100000 && f.driver.state() != PreparedDriverState::Completed; ++tick) {
            f.sim.advanceTick();
            awaitPlanning(f.driver);
            f.driver.serviceBackend([](const ExecutionEvent &) {}, [&](const SelectedExecutionEffect &effect) {
                f.tracker.observeSelected(effect);
                if (effect.entered) {
                    for (const auto &marker : effect.entered->markers) {
                        const auto &span = effect.entered->normalMotion[marker.span];
                        speeds.push_back(evaluateExecutionPolynomial(span, marker.parameter).state.velocity.length());
                    }
                }
                if (effect.activated) {
                    const auto &modes = f.tracker.snapshot().activePresentation.modalGCodes;
                    check(effect.activated == f.markers.size() + 1 && std::ranges::find(modes, planes.at(f.markers.size())) != modes.end(),
                        "display plane at ordered activation");
                    f.markers.push_back(effect.activated);
                }
            });
            f.driver.pumpOne([](const MachineCommand &, const ExecutionItem &) {},
                [&](const InterpreterBlockLifecycle &record, PreparedCommandId through) {
                    f.tracker.observeOrderedLifecycle(record, through);
                });
            if (f.driver.error()) {
                throw std::runtime_error(*f.driver.error());
            }
        }

        const auto endpoint = f.sim.currentSnapshot().commanded;
        const auto &stats = f.driver.planningDiagnostics().windows;
        check(f.driver.state() == PreparedDriverState::Completed && stationary(endpoint)
            && (endpoint.position - position_t{6, 2, 2.1, 0, 0, 0}).length() < 1e-8, "stationary mixed-plane completion");
        check(f.markers.size() == planes.size() && speeds.size() == planes.size(), "one marker per mixed-plane motion");
        check(speeds[1] > 0 && speeds[2] > 0, "tangent line-to-arc and arc-to-arc plane changes stay moving");
        check(cluster && speeds[5] > 0, "mixed-plane short-entity cluster stays moving");
        check(speeds[7] == 0 && speeds[8] == 0 && stats.terminalRests == 3 && !stats.supplyRests && !stats.liveTickets,
            "G64 scale and distance mode still require rest");
    }

    void driverTerminal() {
        DriverFixture f;
        f.untilMoving();
        const auto &moving = f.driver.planningDiagnostics().windows;
        check(moving.sampledChunk == f.entered.back() && moving.remainingNormal > 0 && moving.remainingAlternative > 0,
            "normal horizon and resident alternative are distinct");
        PreparedFeedbackMessage result;
        for (unsigned i = 0; i < 80000 && !f.feedback.tryPop(result); ++i) {
            f.sim.advanceTick();
            f.service();
        }
        check(result && std::holds_alternative<ReleaseSynchronization>(*result) && !f.driver.windowOutstanding()
            && f.sim.planningWindows()->ownership() == WindowOwnership::Service, "terminal stationary handoff releases fence");
        check(f.markers.size() == 8 && f.completed == 9 && f.entered.size() >= 3
            && std::abs(f.sim.currentSnapshot().commanded.position.x - 64) < 1e-8, "uninterrupted execution");
        const auto &stats = f.driver.planningDiagnostics().windows;
        check(stats.epoch == 1 && stats.successors + 2 == stats.activations && stats.activations == stats.admissions
            && stats.admissions == stats.commits && stats.commits == stats.verifiedCandidates && !stats.supplyRests
            && stats.terminalRests == 2 && stats.enteredChunks == f.entered.size() + 1 && stats.completedChunks == stats.enteredChunks
            && stats.markers == f.markers.size() + 1 && stats.normalSeconds > 0 && !stats.alternativeSpans && stats.peakBytes
            && stats.peakTickets == 2 && !stats.liveTickets && !stats.selected && !stats.candidate, "uninterrupted diagnostics");
        const auto &blocks = f.tracker.snapshot().completedBlocks;
        check(blocks.size() == 9 && blocks[7].id == 8 && blocks[8].id == 9, "nested closure order");
        f.send(PreparedProgramPause{.pause = 2});
        f.service();
        check(f.driver.state() == PreparedDriverState::ProgramPaused && f.driver.resumeProgram()
            && f.feedback.tryPop(result) && std::holds_alternative<ResumeProgram>(*result), "M0 after selected route");
        PreparedCommandRecord spindle;
        spindle.id = 10;
        f.send(PreparedStandaloneCommand{.command = spindle, .displayGeometry = {}});
        f.send(PreparedProgramEnd{});
        for (unsigned i = 0; i < 100 && f.driver.state() != PreparedDriverState::Completed; ++i) {
            f.service();
            f.sim.advanceTick();
        }
        check(f.driver.state() == PreparedDriverState::Completed && f.completed == 10, "exact stop after continuous terminal");
    }

    void driverExhaustion(bool more, bool hold = false, bool end = false) {
        TrajectoryLimits limits;
        limits.lookaheadDuration = 100;
        DriverFixture f(limits);
        f.untilMoving(4, false);
        for (unsigned i = 0; i < 50000 && f.sim.currentSnapshot().state == BackendState::Running; ++i) {
            f.sim.advanceTick();
        }
        for (unsigned i = 0; i < 8; ++i) {
            f.service();
            f.sim.advanceTick();
        }
        check(f.driver.supplyHeld() && f.completed == 5 && !f.driver.hasPendingPublication(), "open exhausted chain waits");
        const auto entered = f.entered.size();
        SessionCommandQueue commands;
        ProgramExecutionController controller(f.demand, f.driver, commands);
        controller.begin(1);
        if (hold) {
            check(commands.tryPush(FeedHold{}), "hold at exhausted S");
            controller.service(f.sim.currentSnapshot(), false);
            f.sim.advanceTick();
            controller.service(f.sim.currentSnapshot(), false);
            f.service();
            check(controller.paused() && !controller.programPaused(), "operator hold before end inspection");
        }
        if (more) {
            auto slice = lineSlice(5);
            auto &piece = slice.pieces.front();
            piece.primaryCommand = piece.sourceCommands.front() = piece.activationStations.front().command = 6;
            piece.completesThrough = 6;
            slice.commands.front().id = 6;
            slice.commands.front().presentation.modalGCodes = {"6"};
            f.send(std::move(slice));
        }
        f.send(PreparedContinuousEnd{.chain = 1});
        if (end) {
            f.send(PreparedProgramEnd{});
        } else {
            f.send(PreparedProgramPause{.pause = 1});
        }
        if (hold && more) {
            for (unsigned i = 0; i < 5; ++i) {
                f.service();
                f.sim.advanceTick();
            }
            check(f.driver.supplyHeld() && f.entered.size() == entered && commands.tryPush(Resume{}),
                "held input inspection cannot skip or activate the next slice");
            controller.service(f.sim.currentSnapshot(), false);
        }
        const auto expected = end ? PreparedDriverState::Completed : PreparedDriverState::ProgramPaused;
        for (unsigned i = 0; i < 15000 && f.driver.state() != expected; ++i) {
            f.service();
            f.sim.advanceTick();
        }
        const auto &stats = f.driver.planningDiagnostics().windows;
        check(stats.exhaustedClosures == !more && stats.restartActivations == more && !stats.liveTickets,
            "empty supply closure must not restart");
        check(f.driver.state() == expected && !f.driver.windowOutstanding()
            && (more ? f.entered.size() > entered : f.entered.size() == entered)
            && std::abs(f.sim.currentSnapshot().commanded.position.x - (more ? 40 : 32)) < 1e-8,
            "confirmed end releases M0 only after any later geometry executes");
        controller.observeDriverState();
        if (end) {
            check(f.demand.mode() == ExecutorDemandMode::Idle, "exhausted end requests Idle without Run");
            f.sim.advanceTick();
            f.service();
            controller.service(f.sim.currentSnapshot(), false);
            controller.observeDriverState();
            check(controller.state() == ProgramExecutionState::Completed && stats.fence == EpochResult::Completed,
                "held program end seals and drains without movement");
        } else if (hold) {
            PreparedFeedbackMessage reply;
            check(controller.programPaused() && !f.feedback.tryPop(reply) && commands.tryPush(Resume{}),
                "a prior Resume cannot acknowledge a later M0");
            controller.service(f.sim.currentSnapshot(), false);
            check(!controller.paused() && f.demand.mode() == ExecutorDemandMode::Run && f.feedback.tryPop(reply)
                && std::holds_alternative<ResumeProgram>(*reply) && !f.feedback.tryPop(reply),
                "one fresh Resume clears established pauses exactly once");
        }
    }

    void driverRestartFailure(bool submitted) {
        DriverFixture f;
        f.untilMoving();
        for (unsigned i = 0; i < 60000 && f.sim.currentSnapshot().state == BackendState::Running; ++i) {
            f.sim.advanceTick();
        }
        for (unsigned i = 0; i < 16 && !f.driver.hasPendingPublication(); ++i) {
            f.service();
        }
        check(f.driver.supplyHeld() && f.driver.hasPendingPublication(), "private restart before stream failure");
        const auto rest = f.sim.currentSnapshot().commanded.position;
        const auto entered = f.entered;
        const auto markers = f.markers;
        const auto completed = f.completed;
        if (submitted) {
            f.service();
            f.sim.serviceImmediate();
            check(!f.driver.hasPendingPublication(), "restart submitted before failure");
        }

        f.send(PreparedFailure{.error = "stream failure at S"});
        f.cancelled.store(true);
        for (unsigned i = 0; i < 16 && f.driver.windowOutstanding(); ++i) {
            f.service(true, true);
            f.sim.advanceTick();
        }
        check(!f.driver.windowOutstanding() && f.driver.error() == "stream failure at S" && f.driver.failedPosition()
            && (f.sim.currentSnapshot().commanded.position - rest).length() == 0 && f.entered == entered
            && f.markers == markers && f.completed == completed && !f.feedback.size(), "no restart or credit on failed supply boundary");
    }

    void driverRestartHold(bool submitted) {
        DriverFixture f;
        f.untilMoving();
        for (unsigned i = 0; i < 60000 && f.sim.currentSnapshot().state == BackendState::Running; ++i) {
            f.sim.advanceTick();
        }
        for (unsigned i = 0; i < 16 && !f.driver.hasPendingPublication(); ++i) {
            f.service();
        }
        check(f.driver.supplyHeld() && f.driver.hasPendingPublication(), "recovery staged at supply rest");
        const auto entered = f.entered.size();
        if (submitted) {
            f.service();
            check(!f.driver.hasPendingPublication(), "restart committed after yield");
            f.sim.serviceImmediate();
        }
        check(f.demand.request(1, ExecutorDemandMode::FeedHold), "hold restart");
        for (unsigned i = 0; i < 8; ++i) {
            f.sim.advanceTick();
            f.service();
        }
        check(f.driver.supplyHeld() && !f.driver.hasPendingPublication() && f.entered.size() == entered
            && f.feedback.size() == 0, "Hold retains S without activation");
        const auto &stats = f.driver.planningDiagnostics().windows;
        check(stats.operatorHold && !stats.restartActivations && !stats.restartPending && stats.restartCommits == submitted
            && (submitted ? stats.revocations : stats.cancellations), "revoked or cancelled restart earns no activation");
        check(f.demand.request(1, ExecutorDemandMode::Run), "explicit resume at supply rest");
        f.service();
        check(!f.driver.hasPendingPublication(), "no publication before renewed acknowledgement");
        PreparedFeedbackMessage result;
        for (unsigned i = 0; i < 80000 && !f.feedback.tryPop(result); ++i) {
            f.sim.advanceTick();
            f.service();
        }
        check(result && std::holds_alternative<ReleaseSynchronization>(*result) && f.completed == 9
            && f.markers.size() == 8 && !f.driver.windowOutstanding(), "fresh recovery after hold");
    }

    void driverStarvation(bool partial) {
        DriverFixture f;
        f.untilMoving();
        if (partial) {
            awaitPlanning(f.driver);
            f.driver.serviceBackend();
            for (unsigned i = 0; i < 10 && !f.driver.hasPendingPublication(); ++i) {
                f.driver.pumpOne([](const MachineCommand &, const ExecutionItem &) {});
            }
            check(f.driver.hasPendingPublication(), "successor reserved");
            f.driver.pumpOne([](const MachineCommand &, const ExecutionItem &) {});
        }
        for (unsigned i = 0; i < 60000 && f.sim.currentSnapshot().state != BackendState::Held; ++i) {
            f.sim.advanceTick();
        }
        f.service();
        const auto rest = f.sim.currentSnapshot().commanded.position;
        check(f.driver.supplyHeld() && f.driver.windowOutstanding() && !f.driver.hasPendingPublication()
            && f.driver.state() == PreparedDriverState::Running && f.feedback.size() == 0, "supply rest retains obligation");
        check(f.completed < 9 && f.tracker.snapshot().completedBlocks.size() == f.completed - 1
            && f.markers.size() < 8, "no speculative or incomplete block credit");
        check(f.demand.request(1, ExecutorDemandMode::Run), "repeat Run");
        for (unsigned i = 0; i < 10; ++i) {
            f.sim.advanceTick();
            f.service(false);
        }
        check(f.driver.supplyHeld() && f.sim.currentSnapshot().commanded.position.x == rest.x
            && f.feedback.size() == 0, "Run cannot release supply hold");
        if (partial) {
            check(f.demand.request(1, ExecutorDemandMode::Stop), "stop supply hold");
            for (unsigned i = 0; i < 10 && f.driver.windowOutstanding(); ++i) {
                f.sim.advanceTick();
                f.service(false);
            }
            check(!f.driver.windowOutstanding() && f.feedback.size() == 0 && f.driver.begin(2), "clean next epoch after Stop");
            const auto &fresh = f.driver.planningDiagnostics().windows;
            check(fresh.epoch == 2 && !fresh.solves && !fresh.markers && !fresh.fence && !fresh.peakBytes,
                "new epoch clears prior window diagnostics");

            return;
        }

        unsigned waits = 1;
        PreparedFeedbackMessage result;
        for (unsigned i = 0; i < 200 && !f.feedback.tryPop(result); ++i) {
            f.service();
            f.sim.advanceTick();
            if (f.sim.currentSnapshot().state == BackendState::Running) {
                for (unsigned tick = 0; tick < 80000 && f.sim.currentSnapshot().state == BackendState::Running; ++tick) {
                    f.sim.advanceTick();
                }
                f.service(false);
                waits += f.driver.supplyHeld();
            }
        }
        const auto &stats = f.driver.planningDiagnostics().windows;
        check(stats.enteredNormal.compilation.calls + 1 == stats.activations && stats.enteredAlternative.compilation.calls == waits
            && f.driver.planningDiagnostics().continuousModeInputs == 8 && f.driver.planningDiagnostics().timeLaw.correctionPassLocality.empty(),
            "selected compilation diagnostics exclude abandoned candidates and repeated input loads");
        check(stats.supplyRests == waits && stats.alternatives == waits && stats.restartActivations + stats.exhaustedClosures == waits
            && stats.restartCommits == stats.restartActivations && stats.recoverySolves >= stats.restartActivations
            && stats.alternativeSeconds > 0 && stats.normalSeconds > 0 && stats.markers == f.markers.size() + 1
            && stats.completedChunks == f.entered.size() + 1 && !stats.liveTickets, "starvation diagnostics");
        check(waits >= 2 && result && std::holds_alternative<ReleaseSynchronization>(*result)
            && !f.driver.windowOutstanding() && f.markers.size() == 8 && f.completed == 9
            && f.tracker.snapshot().completedBlocks.size() == 9 && std::abs(f.sim.currentSnapshot().commanded.position.x - 64) < 1e-8,
            "repeated starvation preserves all selected activations and closures");
    }

    using Coordinator = WindowPlanningCoordinator;

    void awaitResult(Coordinator &owner) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!owner.ready()) {
            check(std::chrono::steady_clock::now() < deadline, "planning worker timeout");
            std::this_thread::yield();
        }
    }

    auto collectResult(Coordinator &owner) {
        awaitResult(owner);

        return owner.finish();
    }
    using Outcome = Coordinator::Outcome;

    Coordinator::Plan initial(Coordinator &owner) {
        for (unsigned i = 1; i <= 4; ++i) {
            check(owner.append(lineSlice(i)).value(), "retain input");
        }
        check(owner.solve() == Outcome::Pending && !owner.candidate() && collectResult(owner).value() == Outcome::Candidate,
            "private initial solve");
        check(owner.solve() == Outcome::Waiting, "no descendant before activation");

        return owner.candidate();
    }

    Pool::Disposition activated(const Coordinator::Plan &plan) {
        const auto &w = *plan->window;

        return {{1, 0, 1}, {w.epoch, w.id, w.predecessor ? Entry::Moving : Entry::Initial, w.predecessor.value_or(0), 0},
            Status::Activated, {}};
    }

    WindowEvent fork(const Coordinator::Plan &plan, WindowId successor = 0) {
        const auto branch = std::get<PlanChunk>(plan->items.back()).branch;

        return {1, plan->window->id, WindowDecision{branch, successor ? WindowChoice::Successor : WindowChoice::Alternative, successor}};
    }

    void workerException() {
        TrajectoryPlanner planner{{}, 2};
        Coordinator owner(planner, {}, {[](WindowFailureScope, bool, const std::atomic<bool> &) {
            throw std::runtime_error("injected worker failure");
        }});
        for (unsigned i = 1; i <= 4; ++i) {
            check(owner.append(lineSlice(i)).value(), "worker exception input");
        }
        check(owner.solve() == Outcome::Pending, "submit exception fixture");
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (!owner.ready()) {
            check(std::chrono::steady_clock::now() < deadline, "worker exception timeout");
            std::this_thread::sleep_for(std::chrono::microseconds(50));
        }
        const auto result = collectResult(owner);
        check(!result && result.error().target.scope == WindowFailureScope::Epoch && !owner.candidate(),
            "worker exception surfaces through epoch protection");
    }

    void workerSelection(bool fail, bool before) {
        WorkerGate gate;
        TrajectoryLimits limits;
        if (fail) {
            limits.axisPosition.maximum.x = 12.1;
        }
        TrajectoryPlanner planner{limits, 2};
        Coordinator owner(planner, {}, gate.block(WindowFailureScope::Moving, !before));
        const auto finish = [&] {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            while (!owner.ready()) {
                check(std::chrono::steady_clock::now() < deadline, "worker completion timeout");
                std::this_thread::sleep_for(std::chrono::microseconds(50));
            }

            return collectResult(owner);
        };
        for (unsigned i = 1; i <= 4; ++i) {
            check(owner.append(lineSlice(i)).value(), "worker initial geometry");
        }
        check(owner.solve() == Outcome::Pending && finish() == Outcome::Candidate, "worker initial candidate");
        const auto a = owner.candidate();
        check(owner.bindUpload(activated(a).handle) && owner.observe(activated(a)), "worker activation");
        check(owner.append(lineSlice(5)).value() && owner.append(lineSlice(6)).value()
            && owner.end({1, 7, 1}).has_value() && owner.solve() == Outcome::Pending, "worker successor");
        check(gate.reached.try_acquire_for(std::chrono::seconds(3)) && owner.observe(fork(a))
            && owner.finish() == Outcome::Pending && owner.solve() == Outcome::Waiting, "pin obsolete input");
        gate.release.release();
        check(finish() == Outcome::Obsolete && !owner.candidate() && !gate.escaped, "discard obsolete work");
        const auto &stats = planner.diagnostics().windows;
        check(stats.obsoleteCandidates == (!before && !fail) && stats.obsoleteFailures == (!before && fail),
            "account late candidate or proof failure");
        check(owner.solve() == Outcome::Pending, "fresh recovery work");
        const auto recovered = finish();
        if (fail) {
            check(!recovered && recovered.error().target.scope == WindowFailureScope::Restart, "current recovery proof fails");
        } else {
            check(recovered == Outcome::Candidate && owner.recovery()->window->id == (before ? 2 : 3)
                && !owner.bindUpload({1, 1, 2}, 1), "spend obsolete IDs and require verified rest");
        }
    }

    void readyWorkerAtDecision(bool alternative) {
        WorkerGate gate;
        TrajectoryPlanner planner{{}, 2};
        Coordinator owner(planner, {}, gate.block(WindowFailureScope::Moving, true));
        const auto wait = [&] {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (!owner.ready()) {
                check(std::chrono::steady_clock::now() < deadline, "worker did not quiesce");
                std::this_thread::yield();
            }
            check(owner.ready() && !owner.candidate() && owner.solve() == Outcome::Waiting,
                "repeated readiness checks never classify or publish");
        };
        for (unsigned i = 1; i <= 4; ++i) {
            check(owner.append(lineSlice(i)).value(), "initial worker input");
        }
        check(owner.solve() == Outcome::Pending, "post initial worker input");
        wait();
        check(collectResult(owner) == Outcome::Candidate, "collect first window");
        const auto first = owner.candidate();
        check(owner.bindUpload(activated(first).handle) && owner.observe(activated(first)), "first activation");
        for (unsigned i = 5; i <= 8; ++i) {
            check(owner.append(lineSlice(i)).value(), "successor input");
        }
        check(owner.end({1, 9, 1}).has_value() && owner.solve() == Outcome::Pending, "post successor");
        check(gate.reached.try_acquire_for(std::chrono::seconds(3)) && owner.finish() == Outcome::Pending,
            "private result stays pinned until release");
        gate.release.release();
        wait();
        if (alternative) {
            check(owner.observe(fork(first)) && collectResult(owner) == Outcome::Obsolete && !owner.candidate(),
                "ordered Alternative supersedes a ready result");
        } else {
            check(collectResult(owner) == Outcome::Candidate, "collect successor before B");
            const auto next = owner.candidate();
            auto activation = activated(next);
            activation.handle = {1, 1, 2};
            check(owner.bindUpload(activation.handle) && owner.observe(fork(first, next->window->id))
                && owner.observe(activation) && owner.observe(fork(next)), "selected successor owns its alternative");
        }
        check(!gate.escaped && owner.solve() == Outcome::Pending, "post from selected stopped cursor");
        wait();
        check(collectResult(owner) == Outcome::Candidate && owner.recovery()->window->id == 3
            && !owner.bindUpload({1, 0, 3}, 1), "ready recovery cannot consume unverified rest");
        owner.close();
        check(owner.solve() == Outcome::Closed && !owner.recovery(), "teardown releases private recovery");
    }

    void cursorSelection(bool activationFirst) {
        TrajectoryPlanner planner{{}, 2};
        Coordinator owner(planner, {});
        const auto a = initial(owner);
        check(owner.bindUpload(activated(a).handle) && owner.observe(activated(a)), "initial activation");
        for (unsigned i = 5; i <= 8; ++i) {
            check(owner.append(lineSlice(i)).value(), "later input");
        }
        check(owner.end({1, 9, 1}).has_value(), "end after later input");
        check(owner.solve() == Outcome::Pending && collectResult(owner).value() == Outcome::Candidate, "successor");
        const auto n = owner.candidate();
        check(n->window->predecessor == a->window->id && n->window->alternative, "moving predecessor");
        check(owner.bindUpload(activated(n).handle) && !owner.candidate(), "bind successor once");
        auto stale = activated(n);
        ++stale.handle.generation;
        check(!owner.observe(stale), "wrong upload generation");
        if (activationFirst) {
            check(owner.observe(activated(n)) && owner.solve() == Outcome::Waiting, "activation awaiting decision");
        }
        check(owner.observe(fork(a, n->window->id)), "successor selected");
        check(owner.observe(fork(n)), "second fork in one tick");
        if (!activationFirst) {
            check(owner.solve() == Outcome::Waiting && owner.observe(activated(n)), "decision awaiting activation");
        }
        check(owner.selectedAlternative() && !owner.observe(fork(n)), "irreversible selection");
        check(owner.solve() == Outcome::Pending && collectResult(owner).value() == Outcome::Candidate, "private solve from second stop");
        const auto recovery = owner.recovery();
        check(recovery && !owner.candidate() && recovery->window->chainEnded && !recovery->window->predecessor
            && std::get<PlanChunk>(recovery->items.front()).predecessorBranch == n->window->alternative->chunks.back().branch,
            "stationary recovery branch");
        owner.close();
        check(!owner.recovery() && owner.solve() == Outcome::Closed, "close revokes planning");
    }

    void cursorStarvation(bool pending) {
        TrajectoryPlanner planner{{}, 2};
        Coordinator owner(planner, {});
        const auto a = initial(owner);
        SimulationExecutor sim(0.001, MachineConfiguration{});
        auto &writer = *sim.planningWindows();
        check(sim.publishDemand({1, 1, ExecutorDemandMode::Run}) == DemandPublishResult::Published
            && writer.requestWindows(1), "cursor ownership");
        sim.serviceImmediate();
        const auto h = writer.reserve(a, activated(a).id).value();
        check(owner.bindUpload(h), "bind initial handle");
        const auto &stop = *a->window->alternative;
        for (unsigned i = 0; i < a->items.size() + stop.chunks.size(); ++i) {
            check(writer.stage(h, i) == Status::Ok, "cursor upload");
        }
        check(writer.commit(h, planner) == Status::Ok, "cursor commit");
        sim.advanceTick();
        Pool::Disposition reply;
        Coordinator::Plan associations;
        check(writer.poll(reply, associations) && reply.status == Status::Ok && !owner.observe(reply), "admission insufficient");
        check(writer.poll(reply, associations) && owner.observe(reply), "activated");
        check(owner.append(lineSlice(5)).value() && owner.append(lineSlice(6)).value()
            && owner.end({1, 7, 1}).has_value(), "later slices and end retained");
        check(owner.solve() == Outcome::Pending, "speculate from B");
        awaitResult(owner);
        std::optional<Pool::Handle> late;
        if (!pending) {
            check(collectResult(owner).value() == Outcome::Candidate && owner.candidate()->window->id == 2,
                "unpublished successor");
            late = writer.reserve(owner.candidate(), activated(owner.candidate()).id).value();
            check(owner.bindUpload(*late) && writer.stage(*late, 0) == Status::Ok, "private successor upload");
        }
        for (unsigned i = 0; i < 60000 && !owner.selectedAlternative(); ++i) {
            sim.advanceTick();
            WindowEvent event;
            while (writer.tryTakeWindowEvent(event)) {
                owner.observe(event);
            }
        }
        check(owner.selectedAlternative() && !owner.candidate(), "executor selected alternative");
        if (pending) {
            check(collectResult(owner).value() == Outcome::Obsolete, "discard late solve");
        } else {
            check(owner.solve() == Outcome::Waiting && writer.cancel(*late) == Status::Ok && owner.cancelled(*late),
                "obsolete writer must quiesce before recovery");
        }
        check(planner.diagnostics().windows.obsoleteCandidates == 1, "discarded speculation counted once");
        check(owner.solve() == Outcome::Pending && collectResult(owner).value() == Outcome::Candidate, "solve from predicted rest");
        const auto recovery = owner.recovery();
        check(recovery && !owner.candidate() && recovery->window->id == 3 && recovery->window->throughSlice == 6
            && recovery->window->chainEnded && (recovery->window->entry.position - stop.rest.position).length() < 1e-8
            && recovery->window->entry.velocity.length() <= 1e-10 && recovery->window->entry.acceleration.length() <= 1e-10,
            "fresh ID and exact stationary cursor with later input");
        check(std::get<PlanChunk>(recovery->items.front()).predecessorBranch == stop.chunks.back().branch,
            "selected physical predecessor");
        for (unsigned i = 0; i < 60000 && !writer.returned(h); ++i) {
            sim.advanceTick();
        }
        check(writer.returned(h) && sim.currentSnapshot().state == BackendState::Held, "private solve cannot restart");
        const auto branch = stop.chunks.back().branch;
        const auto id = a->window->id;
        auto invalid = sim.currentSnapshot().commanded;
        invalid.velocity.x = 1e-8;
        check(!owner.acknowledgeRest(id, branch, invalid), "moving tolerance cannot authorize restart");
        invalid = sim.currentSnapshot().commanded;
        invalid.position.x += 1e-5;
        check(!owner.acknowledgeRest(id, branch, invalid) && !owner.acknowledgeRest(id, branch + 1, stop.rest)
            && !owner.acknowledgeRest(id + 1, branch, stop.rest) && !owner.bindUpload(h, 1), "mismatched rest denied");
    }

    void unenteredCandidate() {
        TrajectoryPlanner planner{{}, 2};
        Coordinator owner(planner, {});
        const auto a = initial(owner);
        const auto &stop = *a->window->alternative;
        owner.close();
        check(planner.enqueue(TrajectoryPlannerInput{SpindleStop{}}), "exact stop after discarded private plan");
        const auto plan = planner.planOne().value();
        const auto &chunk = std::get<PlanChunk>(plan->items.front());
        check(chunk.predecessorBranch == 0 && chunk.branchState.position.length() == 0
            && chunk.id > stop.chunks.back().id && chunk.normalMotion[0].id > stop.chunks.back().normalMotion[stop.chunks.back().normalMotion.size - 1].id,
            "abandoned initial candidate cannot advance the planner pose or recycle physical IDs");
    }

    void exhaustedCursor(bool more) {
        TrajectoryLimits limits;
        limits.lookaheadDuration = 100;
        TrajectoryPlanner planner(limits, 2);
        Coordinator owner(planner, {.messages = 4});
        const auto a = initial(owner);
        check(a->window->alternative->remainder.pieces.empty(), "stop consumes open input");
        check(owner.bindUpload(activated(a).handle) && owner.observe(activated(a)) && owner.observe(fork(a)),
            "empty alternative selected");
        check(owner.solve() == Outcome::Waiting, "empty open chain waits");
        check(!owner.end({1, 5, 2}), "wrong chain end rejected");
        if (more) {
            check(owner.append(lineSlice(5)).value(), "later slice at exhausted cursor");
        }
        check(owner.end({1, 6, 1}).has_value() && !owner.end({1, 7, 1}), "end owned once");
        if (more) {
            check(owner.solve() == Outcome::Pending && collectResult(owner).value() == Outcome::Candidate
                && owner.recovery()->window->normalExit.position.x == 40, "later slice extends selected route");
        } else {
            check(owner.solve() == Outcome::Exhausted && !owner.recovery(), "no empty restart");
        }
    }

    void failureOwnership(bool obsolete, bool invalidInput) {
        TrajectoryPlanner planner{{}, 2};
        Coordinator owner(planner, {.commands = 18});
        const auto a = initial(owner);
        check(owner.bindUpload(activated(a).handle) && owner.observe(activated(a)), "failure fixture activation");
        for (unsigned i = 5; i <= 8; ++i) {
            auto slice = lineSlice(i);
            if (invalidInput && i == 5) {
                slice.pieces.front().curve.reset();
            }
            check(owner.append(std::move(slice)).value(), "failure fixture append");
        }
        check(owner.solve() == Outcome::Pending, "pending failure");
        awaitResult(owner);
        if (obsolete) {
            check(owner.observe(fork(a)), "alternative while result pending");
        }
        const auto result = collectResult(owner);
        if (invalidInput) {
            check(!result && result.error().target.scope == WindowFailureScope::Epoch && result.error().message.contains("no curve"), "invalid input survives moving entry closure");
        } else if (obsolete) {
            check(result && *result == Outcome::Obsolete && planner.diagnostics().windows.obsoleteCandidates == 1,
                "discard obsolete result before capacity checks");
        } else {
            check(!result && result.error().target.scope == WindowFailureScope::Moving
                && result.error().target.predecessor == a->window->id && result.error().message.contains("command capacity"), "current capacity failure");
        }
        check(!owner.candidate(), "failed candidate stays private");
        if (!obsolete && !invalidInput) {
            check(owner.observe(fork(a)) && owner.solve() == Outcome::Pending, "late selection permits recovery after moving failure");
            const auto recovered = collectResult(owner);
            check(recovered || recovered.error().target.scope == WindowFailureScope::Restart,
                "recovery uses S after a stale moving failure");
        }
    }

    void boundedSearch(bool wholeChain, bool impossible) {
        TrajectoryLimits limits;
        if (wholeChain) {
            limits.lookaheadDuration = std::numeric_limits<double>::infinity();
        }
        TrajectoryPlanner planner{limits, 16};
        planner.reset(1);
        Coordinator owner(planner, {.markers = impossible ? 0u : 5u});
        for (unsigned i = 1; i <= 8; ++i) {
            check(owner.append(lineSlice(i)).value(), "ended chain below rolling threshold");
        }
        check(owner.end({.epoch = 1, .sequence = 9, .chain = 1}).has_value(), "bounded chain end");
        for (unsigned i = 0; i < 7; ++i) {
            check(owner.solve() == Outcome::Pending, "capacity retry solves privately");
            const auto result = collectResult(owner);
            const auto &stats = planner.diagnostics().windows;
            if (!result) {
                check((wholeChain || impossible) && result.error().target.scope == WindowFailureScope::Initial
                    && result.error().message.contains("required=") && result.error().message.contains("allowed=")
                    && (wholeChain ? stats.capacityRetries == 0 : result.error().message.contains("search exhausted")),
                    "intrinsic capacity failure and bounded search are distinct");
                return;
            }
            if (*result == Outcome::Candidate) {
                const auto &plan = owner.candidate();
                check(!wholeChain && !impossible && plan->window->alternative && plan->window->id > 1
                    && std::get<PlanChunk>(plan->items.front()).id > 1 && !plan->window->predecessor
                    && !plan->window->entry.position.length() && stats.capacityRetries > 0
                    && plan->activations.size() + plan->window->alternative->activations.size() <= 5,
                    "smaller verified moving candidate has fresh physical identifiers at the original entry");
                return;
            }
        }
        throw std::runtime_error("capacity retries exceeded bound");
    }

    PreparedContinuousGeometry gentleGeometry(unsigned count) {
        std::vector<PreparedCommandRecord> commands;
        position_t from{};
        for (unsigned i = 1; i <= count; ++i) {
            const double t = i / 10000.0;
            const auto rounded = [](double value) { return std::round(value * 1e12) / 1e12; };
            const position_t to{rounded(std::sin(t)), rounded(1 - std::cos(t)), 0, 0, 0, 0};
            auto &record = commands.emplace_back();
            record.id = i;
            record.command = MoveLine{from, to, 180};
            record.metadata = {ExecutablePathMode::Continuous, 0.00001};
            from = to;
        }
        auto geometry = prepareContinuousGeometry(commands, 0.00001, {});
        check(geometry && geometry->pieces.size() == 2 * count - 1, "gentle curve preparation");

        return std::move(*geometry);
    }

    void gentleWorker() {
        const auto geometry = gentleGeometry(2100);
        const auto solve = [&](bool cancel) -> Coordinator::Plan {
            WorkerGate gate;
            unsigned checks = 0;
            WindowWorkerOptions options;
            if (cancel) {
                options.timingCheckpoint = [&] {
                    if (++checks == 256) {
                        gate.reached.release();
                        if (!gate.release.try_acquire_for(std::chrono::seconds(5))) {
                            gate.escaped = true;
                        }
                    }
                };
            }

            TrajectoryLimits limits;
            limits.pathJerk = 500;
            limits.lookaheadDuration = 5;
            TrajectoryPlanner planner(limits);
            planner.setContinuousPlanningEffort({.boundaryAccelerationMode = ContinuousBoundaryAccelerationMode::Spatial});
            Coordinator owner(planner, {}, std::move(options));
            check(owner.append({.epoch = 1, .sequence = 1, .chain = 1, .commands = geometry.commands,
                .pieces = geometry.pieces}).value() && owner.end({1, 2, 1}).has_value(), "retain worker gentle chain");
            check(owner.solve() == Outcome::Pending, "submit dense solve");
            if (cancel) {
                check(gate.reached.try_acquire_for(std::chrono::seconds(4)), "reach dense timing checkpoint");
                owner.cancelSolve();
                check(!owner.ready() && owner.finish() == Outcome::Pending && !owner.candidate(), "pin cancelling dense job");
                gate.release.release();
            }

            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (!owner.ready()) {
                check(std::chrono::steady_clock::now() < deadline, "dense worker timeout");
                std::this_thread::sleep_for(std::chrono::microseconds(50));
            }
            if (cancel) {
                owner.close();
                check(!gate.escaped && checks == 256 && !owner.candidate() && !planner.diagnostics().windows.liveTickets,
                    "cancel at first check without publishing or advancing to the next batch");
                return {};
            }
            check(collectResult(owner) == Outcome::Candidate && owner.candidate(), "dense worker verified result");

            return owner.candidate();
        };

        solve(true);
        const auto reference = solve(false);
        const auto result = solve(false);
        check(!result->window->alternative && result->items.size() == reference->items.size()
            && result->completesThrough == reference->completesThrough && result->activations.size() == 2100
            && result->activations.size() == reference->activations.size(), "identical dense route coverage");
        for (std::size_t i = 0; i < result->activations.size(); ++i) {
            const auto &a = result->activations[i];
            const auto &b = reference->activations[i];
            check(a.input == b.input && a.marker == b.marker && a.chunk == b.chunk && a.span == b.span
                && a.parameter == b.parameter, "identical dense activation");
        }
        const auto compare = [](const auto &left, const auto &right) {
            check(left.size == right.size, "identical execution span count");
            for (std::size_t i = 0; i < left.size; ++i) {
                const auto &a = left[i];
                const auto &b = right[i];
                check(a.id == b.id && a.degree == b.degree && a.duration == b.duration && (a.origin - b.origin).length() == 0,
                    "identical polynomial identity and timing");
                for (std::size_t j = 0; j < a.coefficients.size(); ++j) {
                    check((a.coefficients[j] - b.coefficients[j]).length() == 0, "identical polynomial coefficients");
                }
            }
        };
        for (std::size_t i = 0; i < result->items.size(); ++i) {
            const auto &a = std::get<PlanChunk>(result->items[i]);
            const auto &b = std::get<PlanChunk>(reference->items[i]);
            compare(a.normalMotion, b.normalMotion);
        }
    }

    void gentleCapacity(bool over) {
        TrajectoryLimits limits;
        limits.pathJerk = 500;
        limits.lookaheadDuration = 5;
        TrajectoryPlanner planner(limits);
        planner.setContinuousPlanningEffort({.boundaryAccelerationMode = ContinuousBoundaryAccelerationMode::Spatial});
        Coordinator owner(planner, {});
        const unsigned count = over ? 2561 : 2560;
        auto geometry = gentleGeometry(count);
        check(owner.append({.epoch = 1, .sequence = 1, .chain = 1, .commands = std::move(geometry.commands),
            .pieces = std::move(geometry.pieces)}).value() && owner.end({1, 2, 1}).has_value(), "retain gentle chain");
        for (unsigned attempt = 0; attempt <= 5; ++attempt) {
            check(owner.solve() == Outcome::Pending, "bounded gentle search");
            const auto result = collectResult(owner);
            const auto &stats = planner.diagnostics().windows;
            if (!over) {
                const auto plan = owner.candidate();
                check(result == Outcome::Candidate && plan && !plan->window->alternative && plan->items.size() == Pool::CHUNKS
                    && plan->activations.size() == count && !stats.capacityRejections, "exact terminal chunk budget");
                return;
            }
            if (attempt < 5) {
                check(result == Outcome::Waiting && !owner.candidate(), "yield between earlier-cut searches");
            } else {
                check(!result && result.error().message.contains("required=41 allowed=40")
                    && result.error().message.contains("proof failure") && stats.capacityRetries == 5
                    && stats.capacityRejections == 1 && !owner.candidate(), "terminal excess and failed rolling proofs");
            }
        }
    }

    void denseHistory(const bool inputReady) {
        TrajectoryLimits limits;
        limits.pathJerk = 500;
        limits.lookaheadDuration = 5;
        TrajectoryPlanner planner(limits);
        planner.setContinuousPlanningEffort({.boundaryAccelerationMode = ContinuousBoundaryAccelerationMode::Spatial});
        Coordinator owner(planner, {});
        TrajectoryPlanner previous(limits);
        previous.setContinuousPlanningEffort({.boundaryAccelerationMode = ContinuousBoundaryAccelerationMode::Spatial});
        Coordinator old(previous, {.messages = 64});

        auto geometry = gentleGeometry(2100);
        const auto &commands = geometry.commands;

        // Cut after the first retained line and each following group of
        // 32 junction blends and retained lines. Repeat the shared anchor.
        GeometrySequence sequence = 0;
        for (unsigned first = 0; first < commands.size() - 1; first += 32) {
            const auto last = std::min<std::size_t>(commands.size() - 1, first + 32);
            PreparedGeometrySlice slice{.epoch = 1, .sequence = ++sequence, .chain = 1,
                .commands = {commands.begin() + first, commands.begin() + last + 1},
                .pieces = {geometry.pieces.begin() + (first ? 2 * first + 1 : 0), geometry.pieces.begin() + 2 * last + 1}};
            if (first) {
                slice.commands.front().presentationActivation = false;
            }
            if (sequence <= 65) {
                if (sequence == 65) {
                    check(old.solve() == Outcome::Pending && collectResult(old).value() == Outcome::Waiting,
                        "old history cannot advance before the next slice");
                }
                auto copy = slice;
                const auto result = old.append(std::move(copy));
                if (sequence == 65) {
                    check(!result && result.error().contains("message capacity exceeded: required=65 allowed=64")
                        && !copy.pieces.empty(), "old message limit preserves inspected geometry");
                } else {
                    check(result && *result, "old message budget inclusive");
                }
            }
            check(owner.append(std::move(slice)).value(), "retain dense slice");
            const auto outcome = owner.solve(inputReady);
            check(outcome == Outcome::Waiting || (outcome == Outcome::Pending && collectResult(owner).value() == Outcome::Waiting),
                "gentle open chain must wait for a verified cut");
            if (!inputReady && sequence == 7) {
                check(outcome == Outcome::Waiting && owner.solve() == Outcome::Waiting
                    && owner.solve() == Outcome::Pending && collectResult(owner).value() == Outcome::Waiting,
                    "a partial retry batch must be searched even if the producer goes idle");
            }
        }
        check(owner.end({1, sequence + 1, 1}).has_value() && owner.solve() == Outcome::Pending
            && collectResult(owner).value() == Outcome::Candidate, "gentle terminal solve");
        const auto plan = owner.candidate();
        const auto &stats = planner.diagnostics().windows;
        check(plan && plan->items.size() == 33 && !plan->window->alternative && plan->activations.size() == commands.size()
            && (plan->window->normalExit.position - std::get<MoveLine>(commands.back().command).to()).length() < 1e-8 && stats.peakMessages == 66
            && stats.unsuccessfulSearches > 0 && stats.unsuccessfulSearches <= 16
            && stats.peakTimingPieces == 8397 && stats.peakCommands == 4265 && !stats.capacityRetries,
            "terminal result covers the full dense chain once");
    }

    void historyOwnership() {
        TrajectoryPlanner planner{{}, 2};
        Coordinator owner(planner, {});
        const auto a = initial(owner);
        const auto &stats = planner.diagnostics().windows;
        const auto initialRecords = stats.peakCommands;
        check(initialRecords > 8 && owner.bindUpload(activated(a).handle) && owner.observe(activated(a)), "activate retained history");
        for (unsigned i = 5; i <= 8; ++i) {
            check(owner.append(lineSlice(i)).value(), "retain later records");
        }
        check(stats.peakCommands == initialRecords, "promotion releases four original slices");
        check(owner.solve() == Outcome::Pending && collectResult(owner).value() == Outcome::Candidate, "overlapping candidate");
        check(stats.peakCommands == 28 && !stats.capacityRejections, "post-solve command pressure before pool reservation");
        auto later = lineSlice(9);
        check(!owner.append(std::move(later)).value() && !later.commands.empty(), "candidate backpressure preserves inspection");
        std::weak_ptr<const PlannedExecution> abandoned = owner.candidate();
        const auto handle = activated(owner.candidate()).handle;
        check(owner.bindUpload(handle) && owner.observe(fork(a)) && abandoned.expired(), "alternative drops moving candidate");
        check(!owner.append(std::move(later)).value() && !later.commands.empty() && owner.solve() == Outcome::Waiting,
            "obsolete upload blocks read-ahead until disposition");
        check(owner.cancelled(handle) && owner.append(std::move(later)).value(), "settlement releases inspected slice");

        TrajectoryPlanner limited{{}, 2};
        Coordinator bounded(limited, {.entryCommands = 4});
        for (unsigned i = 1; i <= 4; ++i) {
            check(bounded.append(lineSlice(i)).value(), "exact entry command budget");
        }
        check(bounded.solve() == Outcome::Pending, "candidate budget checked after solve");
        const auto failed = collectResult(bounded);
        check(!failed && failed.error().target.scope == WindowFailureScope::Initial
            && failed.error().message.contains("candidate command capacity") && !bounded.candidate(),
            "candidate must fit as future active history");
    }

    // Keep the same line and timing piece while varying activation density.
    PreparedGeometrySlice stationLine(unsigned i, PreparedCommandId &id, unsigned count, bool coincident = false) {
        auto slice = lineSlice(i);
        auto &piece = slice.pieces.front();
        piece.primaryCommand = id + 1;
        piece.sourceCommands.clear();
        piece.activationStations.clear();
        slice.commands.clear();
        const auto position = [i, count](unsigned j) {
            return position_t{8.0 * (i - 1) + 8.0 * j / count, 0, 0, 0, 0, 0};
        };
        for (unsigned j = 0; j < count; ++j) {
            auto &command = slice.commands.emplace_back();
            command.id = ++id;
            command.command = MoveLine{position(j), position(j + 1), 60};
            command.metadata = {ExecutablePathMode::Continuous, 0.01};
            piece.sourceCommands.push_back(id);
            piece.activationStations.push_back({id, coincident ? 0.0 : 8.0 * j / count});
        }
        piece.completesThrough = id;

        return slice;
    }

    void markerPressure(bool whole, bool over) {
        TrajectoryLimits limits;
        if (whole) {
            limits.lookaheadDuration = std::numeric_limits<double>::infinity();
        }
        TrajectoryPlanner planner(limits);
        // Also exceed the traversal budget on the whole-chain rejection.
        // The diagnostic must still agree with the reservation count.
        Coordinator owner(planner, {.referencePeriod = whole && over ? 100.0 : 0.001});
        PreparedCommandId id = 0;
        for (unsigned i = 1; i <= 64; ++i) {
            check(owner.append(stationLine(i, id, 64 + (i == 64 && over))).value(), "retain marker-rich line");
        }
        check(owner.solve() == Outcome::Waiting && owner.end({1, 65, 1}).has_value(), "below two targets");
        const auto &stats = planner.diagnostics().windows;
        check(owner.solve() == Outcome::Pending, "terminal marker solve");
        const auto result = collectResult(owner);
        if (!over) {
            const auto plan = owner.candidate();
            check(result == Outcome::Candidate && plan && !plan->window->alternative && plan->activations.size() == Pool::MARKERS
                && plan->items.size() >= 16 && !stats.capacityRejections, "marker-driven packet splits fit exactly");
            return;
        }
        check(!owner.candidate() && stats.capacityRejections == 1, "oversized result stays private");
        if (whole) {
            check(!result && result.error().message.contains("marker capacity exceeded: required=4097 allowed=4096")
                && !stats.capacityRetries && !planner.diagnostics().rollingBoundaryCandidates, "whole chain rejects without rolling");
            return;
        }

        check(result == Outcome::Waiting && owner.solve() == Outcome::Pending && collectResult(owner) == Outcome::Candidate,
            "earlier proved moving cut after terminal excess");
        const auto plan = owner.candidate();
        const auto &window = *plan->window;
        const auto &chunk = std::get<PlanChunk>(plan->items.front());
        check(window.id == 2 && window.entry.position.length() == 0 && window.normalExit.velocity.length() > 0
            && window.normalExit.position.x >= 8 && window.normalExit.position.x < 512 && window.alternative
            && chunk.id > 16 && chunk.normalMotion[0].id > 16 && chunk.markers[0].id > id
            && stats.capacityRetries == 1, "progress at original entry with fresh physical identifiers");
        const auto &stop = *window.alternative;
        check(plan->activations.size() + stop.activations.size() + std::ranges::count(stop.remainder.commands, true,
            &PreparedCommandRecord::presentationActivation) == id, "both ranges and exact S remainder preserve activation ownership");
        check(owner.bindUpload(activated(plan).handle) && owner.observe(activated(plan)) && owner.observe(fork(plan))
            && owner.solve() == Outcome::Pending && collectResult(owner) == Outcome::Candidate, "solve from selected S");
        const auto restart = owner.recovery();
        check(restart && !restart->window->alternative && (restart->window->entry.position - stop.rest.position).length() < 1e-8
            && std::abs(restart->window->normalExit.position.x - 512) < 1e-8
            && restart->activations.size() + plan->activations.size() + stop.activations.size() == id, "exact recovery through end");
    }

    void movingExcess(bool obsolete) {
        TrajectoryPlanner planner{{}, 2};
        Coordinator owner(planner, {.markers = 3});
        PreparedCommandId id = 0;
        for (unsigned i = 1; i <= 4; ++i) {
            check(owner.append(stationLine(i, id, i == 3 ? 64 : 1)).value(), "append dense successor");
        }
        check(owner.solve() == Outcome::Pending && collectResult(owner) == Outcome::Candidate, "first moving plan fits");
        const auto a = owner.candidate();
        check(owner.bindUpload(activated(a).handle) && owner.observe(activated(a)) && owner.end({1, 5, 1}).has_value()
            && owner.solve() == Outcome::Pending, "private moving solve");
        const auto &stats = planner.diagnostics().windows;
        awaitResult(owner);
        check(!owner.candidate(), "moving excess withheld");
        if (obsolete) {
            check(owner.observe(fork(a)) && collectResult(owner) == Outcome::Obsolete && stats.obsoleteCandidates == 1,
                "alternative selection discards obsolete excess");
        } else {
            const auto result = collectResult(owner);
            check(!result && result.error().target.scope == WindowFailureScope::Moving
                && result.error().target.predecessor == a->window->id && result.error().message.contains("allowed=3")
                && owner.observe(fork(a)), "current moving excess names predecessor until late selection");
        }
        check(owner.solve() == Outcome::Pending, "recovery from S has its own budget");
        const auto result = collectResult(owner);
        check(!result && result.error().target.scope == WindowFailureScope::Restart && stats.capacityRejections == (obsolete ? 1u : 2u)
            && !owner.recovery(), "fresh recovery excess inhibits restart");
    }

    void protectedMarkerFailure() {
        DriverFixture f;
        f.start(2, false);
        PreparedCommandId id = 3;
        f.send(stationLine(3, id, 257, true));
        f.send(stationLine(4, id, 1));
        f.send(PreparedContinuousEnd{.chain = 1});
        for (unsigned i = 0; i < 60000 && !f.driver.error(); ++i) {
            f.service(true, true);
            f.sim.advanceTick();
        }
        const auto &stats = f.driver.planningDiagnostics().windows;
        const auto snapshot = f.sim.currentSnapshot();
        check(f.driver.failedPosition() && f.driver.error() && f.driver.error()->contains("required=257 allowed=256")
            && stats.latchedFailures == 1 && stats.failedRests == 1 && stats.alternatives == 1 && !stats.restartActivations
            && !stats.liveTickets && !stats.capacityRetries && snapshot.state == BackendState::Held
            && snapshot.commanded.position.x > 8 && snapshot.commanded.position.x < 16
            && snapshot.commanded.velocity.length() == 0 && f.markers.size() == 2,
            "unsplittable successor fails at protected rest with only selected markers");
    }

    void unsplittableMarkers() {
        TrajectoryPlanner planner;
        Coordinator owner(planner, {});
        PreparedCommandId id = 0;
        check(owner.append(stationLine(1, id, 257, true)).value() && owner.end({1, 2, 1}).has_value()
            && owner.solve() == Outcome::Pending, "coincident activation solve");
        const auto result = collectResult(owner);
        const auto &stats = planner.diagnostics().windows;
        check(!result && result.error().message.contains("within emitted span")
            && result.error().message.contains("required=257 allowed=256") && !stats.capacityRetries
            && !stats.capacityRejections && !owner.candidate(), "indivisible execution span fails during compilation");
    }

    void overlappingCommandHistory(bool originalBudget) {
        TrajectoryPlanner planner{{}, 2};
        Coordinator::Limits limits;
        if (originalBudget) {
            limits.commands = 16384;
        }
        Coordinator owner(planner, limits);
        const auto a = initial(owner);
        check(owner.bindUpload(activated(a).handle) && owner.observe(activated(a)), "activate before dense read-ahead");

        // Synthetic collinear sources with one station per source. Both
        // cuts and their stops precede all four later pieces. Each later
        // record therefore occurs in the slice, next B and next S.
        PreparedCommandId id = 4;
        constexpr unsigned count = 1368;
        for (unsigned i = 5; i <= 8; ++i) {
            check(owner.append(stationLine(i, id, count)).value(), "dense later records fit entry budget");
        }

        const auto &stats = planner.diagnostics().windows;
        check(stats.peakCommands == 5481 && owner.solve() == Outcome::Pending, "nine active records plus four later groups");
        const auto result = collectResult(owner);
        if (originalBudget) {
            check(!result && result.error().target.scope == WindowFailureScope::Moving
                && result.error().message.contains("command capacity exceeded: required=16432 allowed=16384")
                && !owner.candidate() && stats.peakCommands == 5481, "reproduce old post-solve history failure");
        } else {
            check(result && *result == Outcome::Candidate && owner.candidate() && stats.peakCommands == 16432,
                "candidate and entry each fit their own history budget");
        }
        check(!stats.capacityRejections && !stats.capacityRetries, "history pressure is independent of executable sizing");
    }

    void exhaustedHistory() {
        TrajectoryLimits limits;
        limits.lookaheadDuration = std::numeric_limits<double>::infinity();
        DriverFixture f(limits);
        check(f.driver.begin(), "begin open whole-chain history");
        for (unsigned i = 1; i <= 129; ++i) {
            f.send(lineSlice(i));
            if (i == 129) {
                f.send(PreparedContinuousEnd{.chain = 1});
            }
            f.service(true, true);
            f.sim.advanceTick();
        }
        for (unsigned i = 0; i < 100 && !f.driver.error(); ++i) {
            f.service(true, true);
            f.sim.advanceTick();
        }

        const auto &stats = f.driver.planningDiagnostics().windows;
        check(f.driver.error() && f.driver.error()->contains("message capacity exceeded: required=129 allowed=128")
            && f.driver.failedPosition() && stats.peakMessages == 128 && stats.latchedFailures == 1 && stats.failedRests == 1
            && !stats.solves && !stats.commits && !stats.markers && !stats.liveTickets && f.forward.size() == 1,
            "fail at rest without bypassing oversized history to reach the end");
    }

    void historyBytes() {
        const auto measure = [](bool share, bool text) {
            TrajectoryPlanner planner;
            Coordinator owner(planner, {});
            auto slice = lineSlice(1);
            auto &piece = slice.pieces.front();
            auto curve = share ? piece.curve : std::make_shared<const PreparedCurve>(*piece.curve);
            piece.replacedSourceIntervals.push_back({1, curve, 0, piece.length()});
            if (text) {
                slice.commands.front().presentation.activeBlocks.push_back({1, std::string(4096, 'x'), "test", 1});
            }
            check(owner.append(std::move(slice)).value(), "charge prepared storage");

            return planner.diagnostics().windows.peakBytes;
        };
        const auto shared = measure(true, false);
        check(measure(false, false) == shared + sizeof(PreparedCurve), "only identical curve storage is shared");
        check(measure(true, true) >= shared + 4097 + sizeof(BlockExecution), "deep presentation charge");
    }

    void historyLimits() {
        for (const auto limits : {Coordinator::Limits{.timingPieces = 0}, Coordinator::Limits{.commands = 0},
                Coordinator::Limits{.entryCommands = 0},
                Coordinator::Limits{.bytes = 1}, Coordinator::Limits{.messages = 0}}) {
            TrajectoryPlanner planner;
            Coordinator owner(planner, limits);
            auto slice = lineSlice(1);
            const auto result = owner.append(std::move(slice));
            check(!result && result.error().contains("required=") && result.error().contains("allowed=")
                && !slice.pieces.empty(), "explicit history capacity and preserved inspection");
        }
    }

    struct Fixture {
        TrajectoryPlanner planner{{}, 2};
        Plan first;
        Plan second;
        std::vector<Plan> remaining;

        Fixture() {
            planner.reset(1);
            for (unsigned i = 1; i <= 4; ++i) {
                check(planner.enqueuePrepared(lineSlice(i)), "enqueue line");
            }
            first = std::move(planner.planWindow(false).value());
            check(first && first->window->alternative, "moving window");
            check(planner.endPreparedChain(1), "end chain");
            second = std::move(planner.planWindow().value());
            check(second && second->window->predecessor == first->window->id, "moving successor");
            while ((remaining.empty() ? second : remaining.back())->window->alternative) {
                remaining.push_back(std::move(planner.planWindow().value()));
                check(remaining.back() != nullptr, "terminal plan");
            }
        }
    };

    Pool::Identity identity(const Plan &plan) {
        const auto &w = *plan->window;

        return {w.epoch, w.id, w.predecessor ? Entry::Moving : Entry::Initial, w.predecessor.value_or(0), 0};
    }

    Pool::Boundary boundary(const Plan &plan) {
        const auto id = identity(plan);

        return {{1, id.epoch, ExecutorDemandMode::Run}, id.entry, id.predecessor,
            std::get<PlanChunk>(plan->items.front()).predecessorBranch, plan->window->entry};
    }

    unsigned size(const Plan &plan) {
        return static_cast<unsigned>(plan->items.size()
            + (plan->window->alternative ? plan->window->alternative->chunks.size() : 0));
    }

    template<typename Writer>
    Pool::Handle submit(Writer &pool, const Plan &plan, const TrajectoryPlanner &planner,
            const Status expected = Status::Ok, const std::optional<Pool::Identity> request = {}) {
        const auto h = pool.reserve(plan, request.value_or(identity(plan))).value();
        for (unsigned i = size(plan); i > 0; --i) {
            check(pool.stage(h, i - 1) == Status::Ok, "indexed upload");
        }
        const auto status = pool.commit(h, planner);
        if (status != expected) {
            throw std::runtime_error(std::format("window {} ({} chunks) commit {} expected {}", plan->window->id,
                size(plan), static_cast<int>(status), static_cast<int>(expected)));
        }

        return h;
    }

    template<typename Writer>
    void reply(Writer &pool, const Pool::Handle h, const Status status, const Plan &plan) {
        Pool::Disposition result;
        std::shared_ptr<const PlannedExecution> associations;
        check(pool.poll(result, associations) && result.handle == h && result.status == status
            && result.id.window == plan->window->id && associations == plan, "ordered disposition");
    }

    void ownership(const Fixture &f) {
        Pool pool(42, 0.001);
        const auto &a = f.first;
        const auto &n = f.second;
        const auto initial = boundary(a);
        const auto moving = boundary(n);
        const auto old = pool.reserve(a, identity(a)).value();
        check(pool.stage(old, 0) == Status::Ok && pool.stage(old, 0) == Status::Duplicate, "duplicate stage");
        check(pool.stage(old, size(a)) == Status::Invalid && pool.commit(old, f.planner) == Status::Incomplete,
            "missing alternative");
        check(!pool.admit(initial) && !pool.ready() && !pool.chunk(old, 0) && !pool.returned(old), "partial visibility");
        check(pool.reserve(n, identity(n)).error().status == Status::Busy, "single writer");
        check(pool.cancel(old) == Status::Ok && pool.returned(old), "local cancellation");
        const auto h = submit(pool, a, f.planner);
        check(h.slot == old.slot && h.generation > old.generation, "generation reuse");
        check(pool.stage(old, 1) == Status::Stale && pool.commit(old, f.planner) == Status::Stale
            && pool.cancel(h) == Status::Stale && pool.commit(h, f.planner) == Status::Stale, "late writer");
        check(pool.admit(initial) == Status::Ok && pool.ready() == h && !pool.chunk(h, 0), "ready is private");
        check(pool.reserve(n, identity(n)).error().status == Status::Busy, "speculation before activation");
        check(pool.activate(h, initial) == Status::Ok && !pool.ready() && pool.active(h) && !pool.active(h)->terminal(), "active");
        check(pool.chunk(h, size(a) - 1)->id == a->window->alternative->chunks.back().id
            && !pool.chunk(h, size(a)) && !pool.chunk(old, 0), "alternative residency");
        const auto next = submit(pool, n, f.planner);
        check(next.slot != h.slot && pool.admit(moving) == Status::Ok, "successor residency");
        check(pool.activate(next, moving) == Status::Busy, "one active reader");
        check(pool.retire(h, {1, 2, 0.5}) && !pool.retire(h, {}) && !pool.chunk(h, 0), "single return");
        check(pool.activate(next, moving) == Status::Ok && pool.active(next)->id.window == n->window->id, "successor promotion");
        pool.closeWriter();
        pool.drainAfterWriterClosed({});
        check(pool.returned(h) && pool.returned(next) && !pool.returned(old), "returns with blocked drain");
        reply(pool, h, Status::Ok, a);
        reply(pool, h, Status::Activated, a);
        reply(pool, next, Status::Ok, n);
        Pool::Disposition result;
        std::shared_ptr<const PlannedExecution> associations;
        check(pool.poll(result, associations) && associations == a && result.status == Status::Retired
            && result.cursor.parameter == 0.5, "retirement cursor");
        reply(pool, next, Status::Activated, n);
        reply(pool, next, Status::Retired, n);
        check(!pool.poll(result, associations) && pool.reserve(a, identity(a)).error().status == Status::Closed,
            "sealed pool");
    }

    void rejection(const Fixture &f) {
        const auto &a = f.first;
        for (const auto reason : {Status::Stale, Status::Discontinuity, Status::ProtocolFault}) {
            Pool pool(1, 0.001);
            const auto h = submit(pool, a, f.planner);
            auto b = boundary(a);
            if (reason == Status::Stale) {
                ++b.demand.epoch;
            } else if (reason == Status::Discontinuity) {
                b.state.position.x += 1e-6;
            } else if (reason == Status::ProtocolFault) {
                ++b.branch;
            }
            check(pool.admit(b) == reason && pool.returned(h) && !pool.revoke(h), "rejection return");
            reply(pool, h, reason, a);
            check(pool.reserve(a, identity(a)).error().status == Status::Stale, "submission replay");
        }
        for (unsigned phase = 0; phase < 3; ++phase) {
            Pool pool(7, 0.001);
            const auto h = pool.reserve(a, identity(a)).value();
            for (unsigned i = 0; i < size(a); ++i) {
                check(pool.stage(h, i) == Status::Ok, "stage for shutdown");
            }
            if (phase > 0) {
                check(pool.commit(h, f.planner) == Status::Ok, "commit for shutdown");
            }
            if (phase == 2) {
                check(pool.admit(boundary(a)) == Status::Ok, "ready for shutdown");
            }
            pool.closeWriter();
            pool.drainAfterWriterClosed({});
            pool.drainAfterWriterClosed({});
            check(pool.returned(h) && !pool.revoke(h), "shutdown return");
            if (phase == 2) {
                reply(pool, h, Status::Ok, a);
            }
            if (phase > 0) {
                reply(pool, h, Status::Revoked, a);
            }
        }
    }

    // Constant polynomials isolate resource accounting from geometry search.
    Plan packets(const Fixture &f, const unsigned count, const unsigned markers, bool emptyFirst = false) {
        auto plan = std::make_shared<PlannedExecution>(*f.first);
        plan->window->alternative.reset();
        plan->window->normalExit = {};
        plan->window->entry = {};
        plan->window->chainEnded = true;
        plan->items.clear();
        // Resource fixtures have no logical completion obligations.
        plan->completesThrough.assign(count, 0);
        plan->inputs.assign(markers, f.first->inputs.front());
        plan->activations.clear();
        plan->items.reserve(count);
        for (unsigned i = 0; i < count; ++i) {
            auto &chunk = std::get<PlanChunk>(plan->items.emplace_back());
            chunk.epoch = 1;
            chunk.id = chunk.branch = i + 1;
            chunk.predecessorBranch = i;
            chunk.exit = i + 1 == count ? ChunkExit::Terminal : ChunkExit::ContinuationRequired;
            AxisPolynomialSpan interval{.id = i + 1, .degree = ExecutionPolynomialDegree::Quintic,
                .duration = 1, .inverseDuration = 1, .inverseDurationSquared = 1, .inverseDurationCubed = 1};
            chunk.normalMotion.push(interval);
            const auto through = [&](unsigned chunks) {
                return emptyFirst ? markers * (chunks ? chunks - 1 : 0) / (count - 1) : markers * chunks / count;
            };
            for (unsigned j = through(i); j < through(i + 1); ++j) {
                check(chunk.markers.push({j + 1, 0, 0}), "marker fixture");
                plan->activations.push_back({j, i + 1, i, j + 1, 0});
            }
        }

        return plan;
    }

    using Core = ProductionExecutorCore;

    void demand(Core &core, const DemandGeneration generation, const ExecutorDemandMode mode, const EpochId epoch = 1) {
        check(core.publishDemand({generation, epoch, mode}) == DemandPublishResult::Published, "publish lifecycle");
    }

    ProductionExecutorConfiguration motionConfiguration() {
        ProductionExecutorConfiguration config;
        config.controlledStopLimits.velocity.x = 2;
        config.controlledStopLimits.acceleration.x = 20;
        config.controlledStopLimits.jerk.x = 200;
        config.feedHold.tangentialAcceleration = 20;
        config.feedHold.tangentialJerk = 200;

        return config;
    }

    std::unique_ptr<Core> executor(const double period = 0.001) {
        auto core = std::make_unique<Core>(period, motionConfiguration(), 123);
        demand(*core, 1, ExecutorDemandMode::Run);

        return core;
    }

    WindowSnapshot observe(Core &core) {
        WindowSnapshot snapshot;
        check(core.tryTakeWindowSnapshot(snapshot), "window snapshot");

        return snapshot;
    }

    std::vector<WindowEvent> effects(Core &core) {
        std::vector<WindowEvent> result;
        WindowEvent event;
        while (core.tryTakeWindowEvent(event)) {
            result.push_back(event);
        }

        return result;
    }

    // Constant geometry isolates packet boundaries and exact event timing.
    // Each packet owns one marker at zero and one at one.
    Plan timed(const Fixture &f, const unsigned normal, const unsigned alternative, const double duration,
            const unsigned offset = 0) {
        const auto count = normal + alternative;
        auto plan = packets(f, count, 2 * count);
        auto &window = *plan->window;
        if (offset) {
            window.id = 2;
            window.predecessor = 1;
        }
        if (alternative) {
            window.alternative.emplace();
        }
        for (unsigned i = 0; i < count; ++i) {
            auto &chunk = std::get<PlanChunk>(plan->items[i]);
            chunk.id = chunk.branch = offset + i + 1;
            chunk.predecessorBranch = i ? chunk.id - 1 : (offset ? offset - 1 : 0);
            auto &span = chunk.normalMotion[0];
            span.id += offset * 2;
            span.duration = duration;
            span.inverseDuration = 1 / duration;
            span.inverseDurationSquared = span.inverseDuration * span.inverseDuration;
            span.inverseDurationCubed = span.inverseDurationSquared * span.inverseDuration;
            for (unsigned j = 0; j < 2; ++j) {
                auto &marker = chunk.markers[j];
                marker.id += offset * 2;
                marker.parameter = j;
                auto &activation = plan->activations[2 * i + j];
                activation.span = span.id;
                activation.marker = marker.id;
                activation.parameter = j;
                if (i >= normal) {
                    auto &stop = *window.alternative;
                    activation.chunk -= normal;
                    activation.input -= normal * 2;
                    stop.activations.push_back(activation);
                    stop.geometry.commands.emplace_back();
                }
            }
            if (i >= normal) {
                window.alternative->chunks.push_back(chunk);
            }
        }
        if (alternative) {
            plan->window->alternative->completesThrough.resize(count - normal);
        }
        plan->completesThrough.resize(normal);
        plan->items.resize(normal);
        plan->inputs.erase(plan->inputs.begin() + 2 * normal, plan->inputs.end());
        plan->activations.resize(2 * normal);

        return plan;
    }

    void setDuration(AxisPolynomialSpan &span, double duration) {
        span.duration = duration;
        span.inverseDuration = 1 / duration;
        span.inverseDurationSquared = span.inverseDuration * span.inverseDuration;
        span.inverseDurationCubed = span.inverseDurationSquared * span.inverseDuration;
    }

    // Replace the first normal packet. Keep the other packets and their
    // associations, including the independent alternative, intact.
    void constantMotion(const Plan &plan, const std::vector<double> &durations, unsigned markers, double parameter) {
        auto &chunk = std::get<PlanChunk>(plan->items.front());
        auto polynomial = chunk.normalMotion[0];
        chunk.normalMotion.size = 0;
        const auto base = plan->window->id * 1000;
        for (const double duration : durations) {
            polynomial.id = base + chunk.normalMotion.size;
            setDuration(polynomial, duration);
            check(chunk.normalMotion.push(polynomial), "constant motion size");
        }

        const auto index = chunk.normalMotion.size - 1;
        chunk.markers.size = 0;
        const auto input = plan->inputs.front();
        plan->inputs.erase(plan->inputs.begin(), plan->inputs.begin() + 2);
        plan->inputs.insert(plan->inputs.begin(), markers, input);
        plan->activations.erase(plan->activations.begin(), plan->activations.begin() + 2);
        for (auto &activation : plan->activations) {
            activation.input = activation.input - 2 + markers;
        }
        plan->activations.insert(plan->activations.begin(), markers, TimedCommandActivation{});
        for (unsigned i = 0; i < markers; ++i) {
            check(chunk.markers.push({base + i, index, parameter}), "coincident markers");
            plan->activations[i] = {i, polynomial.id, 0, base + i, parameter};
        }
    }

    void roundedSeam(const Fixture &f, bool over) {
        constexpr double tick = 0.001;
        constexpr double tiny = 0x1p-64;
        check(tick - tiny == tick && tick + 16 * tiny > tick, "lost residual decrements");
        auto first = timed(f, 1, 1, tick);
        constantMotion(first, {tick, tiny}, 1, 1);
        auto next = timed(f, 1, 0, tick, 2);
        std::vector<double> durations(16, tiny);
        durations.insert(durations.end(), {tick, tick});
        constantMotion(next, durations, over ? 256 : 255, 0);

        auto core = executor(tick);
        auto &pool = *core->windowPool();
        const auto a = submit(pool, first, f.planner);
        core->servoTick();
        reply(pool, a, Status::Ok, first);
        reply(pool, a, Status::Activated, first);
        const auto n = submit(pool, next, f.planner);
        core->servoTick();
        const auto events = effects(*core);
        const auto count = std::ranges::count_if(events, [](const auto &e) {
            return std::holds_alternative<ExecutionMarkerReached>(e.effect);
        });
        check(count <= 256, "rounded moving seam emitted 257 markers");
        reply(pool, n, over ? Status::WorkCapacity : Status::Ok, next);
        reply(pool, a, Status::Retired, first);
        check(pool.returned(a) && pool.returned(n) == over && !core->currentSnapshot().faultCode, "rounded seam returns");
        if (over) {
            check(count == 3 && observe(*core).phase == WindowPhase::SupplyHeld, "trusted alternative after excess");
        } else {
            reply(pool, n, Status::Activated, next);
            check(count == 256 && core->currentSnapshot().activeSpan == 2017, "zero residual still owns next entry");
        }
    }

    void epochFences(const Fixture &f) {
        auto core = std::make_unique<Core>(0.001, ProductionExecutorConfiguration{}, 123, Core::WindowMode::Session);
        auto &writer = *core->planningWindows();
        ExecutionEpochFence fence;
        demand(*core, 1, ExecutorDemandMode::Idle);
        core->serviceImmediate();
        check(writer.registerEpoch(1, 1) == 123 && !writer.registerEpoch(2, 1), "single registered program");
        core->serviceImmediate();
        check(!writer.pollFence(fence), "power Idle cannot seal the first program");
        demand(*core, 2, ExecutorDemandMode::Run);
        core->serviceImmediate();
        const auto plan = timed(f, 3, 0, 0.002);
        check(writer.requestWindows(1), "enter registered motion");
        core->serviceImmediate();
        const auto handle = submit(writer, plan, f.planner);
        for (unsigned tick = 0; tick < 3; ++tick) {
            core->servoTick();
        }
        demand(*core, 3, ExecutorDemandMode::Stop);
        for (unsigned tick = 0; tick < 5; ++tick) {
            core->servoTick();
        }
        check(!writer.registerEpoch(2, 3) && writer.pollFence(fence) && fence.session == 123 && fence.epoch == 1
            && fence.result == EpochResult::Stopped && fence.generation == 3 && fence.partial.chunk == 2
            && fence.partial.parameter == 0.5 && !writer.pollFence(fence), "single Stop fence with the last executed cursor");
        WindowEvent event;
        unsigned markers = 0;
        unsigned retired = 0;
        while (writer.tryTakeWindowEvent(event)) {
            markers += std::holds_alternative<ExecutionMarkerReached>(event.effect);
            if (const auto *completion = std::get_if<ChunkRetired>(&event.effect)) {
                check(completion->chunk == 1, "partial or queued work cannot retire as completed");
                ++retired;
            }
        }
        reply(writer, handle, Status::Ok, plan);
        reply(writer, handle, Status::Activated, plan);
        reply(writer, handle, Status::Retired, plan);
        check(writer.releaseWindows(1), "drain partial motion");
        core->serviceImmediate();
        check(markers == 3 && retired == 1, "post-fence drain preserves earned prefix effects");
        check(!writer.requestWindows(1) && !writer.registerEpoch(1, 3)
            && core->tryPublish(plan->items.front()) == PublishResult::Invalid, "reject sealed publication");
        demand(*core, 4, ExecutorDemandMode::Run);
        core->servoTick();
        check(!core->currentSnapshot().demandAccepted && !writer.pollFence(fence), "no restart after seal");
        check(writer.registerEpoch(2, 4) == 123, "register fresh epoch");
        demand(*core, 5, ExecutorDemandMode::Run, 2);
        demand(*core, 6, ExecutorDemandMode::Idle, 2);
        core->serviceImmediate();
        check(writer.pollFence(fence) && fence.epoch == 2 && fence.result == EpochResult::Completed
            && fence.generation == 6 && !fence.partial.chunk, "Idle supersedes Run in an empty program");
    }

    void sessionExecution(const Fixture &f) {
        using Owner = WindowOwnership;
        const MachineConfiguration config;
        InProcessSimulationRuntime standard(config);
        check(standard.endpoint().planningWindows(), "Simulation requires atomic publication");
        InProcessSimulationRuntime runtime(config);
        check(runtime.endpoint().planningWindows(), "optional Simulation publication interface");

        SimulationExecutor sim(0.001, config);
        auto &writer = *sim.planningWindows();
        const auto item = timed(f, 1, 0, 0.002);
        auto serviceItem = test::serviceProbe(1, 1, 0);
        check(sim.tryPublish(item->items.front()) == PublishResult::Invalid, "raw plan publication must fail");

        check(!writer.requestWindows(0) && !writer.reserve(item, identity(item)), "no implicit ownership");
        check(sim.publishDemand({1, 1, ExecutorDemandMode::Run}) == DemandPublishResult::Published, "window Run");
        sim.serviceImmediate();
        check(writer.requestWindows(2), "request stale epoch");
        sim.serviceImmediate();
        check(writer.ownership() == Owner::Service, "reject stale epoch");
        check(sim.tryPublish(serviceItem) == PublishResult::Published, "service item before window");
        check(writer.requestWindows(1) && writer.ownership() == Owner::Entering, "request while queued");
        check(sim.tryPublish(serviceItem) == PublishResult::Invalid && !writer.requestWindows(1), "pending handoff excludes publication");
        sim.advanceTick();
        check(writer.ownership() == Owner::Service && !sim.currentSnapshot().activeChunk, "zero-distance service move finished before handoff");
        sim.advanceTick();
        sim.advanceTick();
        check(sim.currentSnapshot().state == BackendState::Held, "service stationary boundary");
        check(writer.requestWindows(1), "request before event drain");
        sim.serviceImmediate();
        check(writer.ownership() == Owner::Service, "service effects precede window");
        ExecutionEvent serviceEvent;
        bool completed = false;
        while (sim.tryTakeEvent(serviceEvent)) {
            if (const auto *move = std::get_if<TriggeredMoveCompleted>(&serviceEvent)) {
                check(!completed && move->move == serviceItem.moveId && move->status == TriggeredMoveStatus::ReachedTarget, "service completion");
                completed = true;
            }
        }
        check(completed, "service work wins");
        check(writer.requestWindows(1), "request windows");
        sim.serviceImmediate();
        check(writer.ownership() == Owner::Windows, "window ownership acknowledged");
        check(sim.trySubmit(SetJointPositionRequest{}) == SubmitResult::Full, "service control excluded");

        const auto plan = timed(f, 1, 0, 0.002, 2);
        plan->window->predecessor.reset();
        const auto upload = writer.reserve(plan, identity(plan)).value();
        check(!writer.releaseWindows(1) && writer.cancel(upload) == Status::Ok, "private upload blocks release");
        const auto handle = submit(writer, plan, f.planner);
        check(!writer.releaseWindows(1), "commit blocks release");
        sim.advanceTick();
        check(sim.tryPublish(serviceItem) == PublishResult::Invalid, "service excluded during window");
        sim.advanceTick();
        WindowSnapshot snapshot;
        check(writer.tryTakeWindowSnapshot(snapshot) && snapshot.phase == WindowPhase::Terminal
            && snapshot.execution.lastBranch == 3, "window terminal rest");
        check(writer.returned(handle) && !writer.releaseWindows(1), "return alone insufficient");
        reply(writer, handle, Status::Ok, plan);
        reply(writer, handle, Status::Activated, plan);
        reply(writer, handle, Status::Retired, plan);
        check(!writer.releaseWindows(1), "undrained route effects");
        WindowEvent event;
        unsigned markers = 0;
        while (writer.tryTakeWindowEvent(event)) {
            markers += std::holds_alternative<ExecutionMarkerReached>(event.effect);
        }
        check(markers == 2 && !writer.releaseWindows(2) && writer.releaseWindows(1), "selected effects precede release");
        check(writer.ownership() == Owner::Leaving && !writer.reserve(f.first, identity(f.first)), "release pending");
        sim.serviceImmediate();
        check(writer.ownership() == Owner::Service, "service ownership acknowledged");
        serviceItem.id = serviceItem.branch = 4;
        serviceItem.predecessorBranch = 3;
        check(sim.tryPublish(serviceItem) == PublishResult::Published, "service after window");
        sim.runUntilIdle();
        check(sim.currentSnapshot().lastBranch == 4 && sim.currentSnapshot().state == BackendState::Held, "service completes");
        sim.discardPendingEvents();
        check(sim.trySubmit(SetJointPositionRequest{.id = 7, .joints = 1}) == SubmitResult::Submitted, "service control restored");
        sim.serviceImmediate();
        ExecutionEvent result;
        check(sim.tryTakeEvent(result) && std::get<RequestCompleted>(result).succeeded, "service control executed");
    }

    void sealedUpload(const Fixture &f) {
        for (bool committed : {false, true}) {
            auto core = std::make_unique<Core>(0.001, ProductionExecutorConfiguration{}, 123, Core::WindowMode::Session);
            auto &writer = *core->planningWindows();
            check(writer.registerEpoch(1, 0) && writer.requestWindows(1), "register upload epoch");
            demand(*core, 1, ExecutorDemandMode::Run);
            core->serviceImmediate();
            const auto plan = timed(f, 1, 0, 0.002);
            const auto handle = writer.reserve(plan, identity(plan)).value();
            check(writer.stage(handle, 0) == Status::Ok, "stage initial window");
            if (committed) {
                check(writer.commit(handle, f.planner) == Status::Ok, "commit before Stop");
            }
            demand(*core, 2, ExecutorDemandMode::Stop);
            core->servoTick();
            ExecutionEpochFence fence;
            check(writer.pollFence(fence) && fence.result == EpochResult::Stopped && !writer.requestFailure({1, WindowFailureScope::Epoch})
                && !writer.reserve(plan, identity(plan)) && !writer.releaseWindows(1), "sealed ownership still drains");
            if (committed) {
                reply(writer, handle, Status::Stale, plan);
            } else {
                check(writer.commit(handle, f.planner) == Status::Stale && writer.cancel(handle) == Status::Ok,
                    "seal denies private commit but permits cancellation");
            }
            WindowEvent event;
            check(writer.returned(handle) && !writer.tryTakeWindowEvent(event) && writer.releaseWindows(1), "unentered upload has no effects");
            core->serviceImmediate();
            check(writer.ownership() == WindowOwnership::Service && !writer.pollFence(fence), "handoff does not repeat the fence");
        }
    }

    void sessionShutdown(const Fixture &f) {
        std::weak_ptr<const PlannedExecution> resident;
        std::weak_ptr<const PlannedExecution> uploading;
        {
            SimulationExecutor sim(0.001, MachineConfiguration{});
            auto &writer = *sim.planningWindows();
            check(sim.publishDemand({1, 1, ExecutorDemandMode::Run}) == DemandPublishResult::Published
                && writer.requestWindows(1), "shutdown entry");
            sim.serviceImmediate();
            auto active = timed(f, 1, 1, 0.01);
            resident = active;
            submit(writer, active, f.planner);
            sim.advanceTick();
            auto successor = timed(f, 1, 0, 0.01, 2);
            uploading = successor;
            const auto upload = writer.reserve(successor, identity(successor)).value();
            check(writer.stage(upload, 0) == Status::Ok, "shutdown during upload");
            active.reset();
            successor.reset();
            check(!resident.expired() && !uploading.expired(), "live tickets retain associations");
        }
        check(resident.expired() && uploading.expired(), "quiescent shutdown releases both tickets");
    }

    void protectedOverride(const Fixture &f) {
        for (unsigned action = 0; action < 4; ++action) {
            auto core = std::make_unique<Core>(0.001, ProductionExecutorConfiguration{}, 123, Core::WindowMode::Session);
            auto &writer = *core->planningWindows();
            demand(*core, 1, ExecutorDemandMode::Run);
            check(writer.registerEpoch(1, 0) && writer.requestWindows(1), "protective fixture ownership");
            core->serviceImmediate();
            const auto handle = submit(writer, timed(f, 3, 1, 0.001), f.planner);
            core->servoTick();
            const auto request = writer.requestFailure({1, WindowFailureScope::Epoch});
            core->servoTick();
            check(request && !core->outputState().safeOutputsRequired, "retain output while finishing route");
            switch (action) {
                case 0: break;
                case 1: core->latchEmergencyStop(); break;
                case 2: core->reportHostFault(1234); break;
                case 3: demand(*core, 2, ExecutorDemandMode::Disabled); break;
            }
            for (unsigned i = 0; i < 8; ++i) {
                core->servoTick();
            }
            ExecutionEpochFence fence;
            const auto outcome = !action ? EpochResult::PlanningFailed : action == 3 ? EpochResult::Disabled : EpochResult::Faulted;
            check(writer.pollFence(fence) && fence.result == outcome && fence.failureRequest == (action ? 0 : request)
                && !writer.pollFence(fence), "one protected fence independent of blocked reply and route drains");
            WindowFailureReply result;
            check(writer.returned(handle) && core->outputState().safeOutputsRequired && writer.pollFailure(result)
                && result.status == WindowFailureStatus::Latched && writer.pollFailure(result)
                && result.status == (action ? WindowFailureStatus::Interrupted : WindowFailureStatus::AtRest)
                && !writer.pollFailure(result), "overrides close the transaction and establish safe outputs");
        }
    }

    void protectedRoutes(const Fixture &f) {
        using Scope = WindowFailureScope;
        using Result = WindowFailureStatus;
        for (unsigned delay : {0U, 2U, 3U, 4U, 5U}) {
            SimulationExecutor sim(0.001, MachineConfiguration{});
            auto &writer = *sim.planningWindows();
            check(sim.publishDemand({1, 1, ExecutorDemandMode::Run}) == DemandPublishResult::Published
                && writer.requestWindows(1), "failure ownership");
            sim.serviceImmediate();
            const bool terminal = delay == 5;
            const auto plan = timed(f, 3, terminal ? 0 : 1, 0.001);
            const auto handle = submit(writer, plan, f.planner);
            std::optional<Pool::Handle> successor;
            for (unsigned i = 0; i < (terminal ? 1 : delay); ++i) {
                sim.advanceTick();
                if (!i && delay == 2) {
                    successor = submit(writer, timed(f, 1, 1, 0.001, 4), f.planner);
                }
            }
            WindowFailureReply result;
            if (delay == 3 || delay == 4) {
                const auto stale = writer.requestFailure({1, Scope::Moving, 1});
                sim.serviceImmediate();
                check(stale && writer.pollFailure(result) && result.request == stale && result.status == Result::Stale,
                    "moving failure stale after selection");
            }
            const auto scope = terminal ? Scope::Epoch : !delay ? Scope::Initial : delay == 2 ? Scope::Moving : Scope::Restart;
            const auto request = writer.requestFailure({1, scope, delay && !terminal ? 1U : 0U});
            check(request && !writer.requestFailure({1, Scope::Epoch}), "one failure ticket");
            for (unsigned i = 0; i < 8; ++i) {
                sim.advanceTick();
            }
            WindowSnapshot snapshot;
            check(writer.tryTakeWindowSnapshot(snapshot) && snapshot.phase == WindowPhase::FailedRest
                && snapshot.execution.state == BackendState::Held && writer.returned(handle)
                && (!successor || writer.returned(*successor)), "failed rest without publisher");
            check(writer.pollFailure(result) && result.status == Result::Latched && result.request == request
                && writer.pollFailure(result) && result.status == Result::AtRest && result.request == request
                && result.branch == (terminal ? 3 : delay ? 4 : 0) && !writer.pollFailure(result), "matched failed endpoint");
            WindowEvent event;
            unsigned count = 0;
            while (writer.tryTakeWindowEvent(event)) {
                check(event.window == 1, "no revoked successor effects");
                ++count;
            }
            check(count == (terminal ? 16 : delay ? 21 : 0), "complete protected route effects");
            Pool::Disposition reply;
            std::shared_ptr<const PlannedExecution> associations;
            while (writer.poll(reply, associations)) {
                check(reply.id.window != 2 || reply.status != Status::Activated, "ready successor inhibited");
            }
            check(writer.releaseWindows(1), "failed rest release");
            sim.serviceImmediate();
            check(writer.ownership() == WindowOwnership::Service && !writer.requestWindows(1)
                && sim.tryPublish(plan->items.front()) == PublishResult::Invalid, "failed epoch cannot resume after handoff");
        }
    }

    void acceleratedSupply(const Fixture &f, bool cancel) {
        MachineConfiguration configuration;
        configuration.simulation.servoPeriod = 0.001;
        configuration.simulation.schedulerPeriod = 0.002;
        InProcessSimulationRuntime runtime(configuration);
        runtime.start();
        auto &endpoint = runtime.endpoint();
        auto &writer = *endpoint.planningWindows();
        check(writer.registerEpoch(1, 0) && endpoint.publishDemand({1, 1, ExecutorDemandMode::Run}) == DemandPublishResult::Published
            && writer.requestWindows(1), "accelerated entry");
        runtime.serviceImmediate();
        const auto plan = timed(f, 2, 1, 0.002);
        const auto h = submit(writer, plan, f.planner);
        runtime.setTickMultiplier(100);
        check(runtime.beginTimedExecution(), "start accelerated scheduler");
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        const auto waitForRefill = [&](unsigned ticks) {
            while (std::chrono::steady_clock::now() < deadline) {
                if (runtime.snapshot().servoTicks == ticks && !runtime.executorBatchActive()) {
                    return;
                }
                std::this_thread::yield();
            }
            throw std::runtime_error("missing accelerated chunk refill");
        };
        waitForRefill(2);
        reply(writer, h, Status::Ok, plan);
        reply(writer, h, Status::Activated, plan);
        check(!writer.returned(h), "first refill has active resident work");
        if (!cancel) {
            runtime.releaseRefillOpportunity();
            waitForRefill(4);
            check(!writer.returned(h), "alternative retains slot");
            runtime.releaseRefillOpportunity();
            waitForRefill(6);
            WindowSnapshot rest;
            check(writer.returned(h) && writer.tryTakeWindowSnapshot(rest) && rest.phase == WindowPhase::SupplyHeld,
                "mid-batch rest and return without route drain");
        }
        check(endpoint.publishDemand({2, 1, ExecutorDemandMode::Stop}) == DemandPublishResult::Published,
            "accelerated Stop at refill");
        ExecutionEpochFence fence;
        while (!writer.pollFence(fence)) {
            check(std::chrono::steady_clock::now() < deadline, "accelerated Stop awaits tick");
            runtime.releaseRefillOpportunity();
            std::this_thread::yield();
        }
        runtime.endTimedExecution();
        check(fence.result == EpochResult::Stopped && writer.returned(h), "accelerated closure returns live ticket");
        reply(writer, h, Status::Retired, plan);
        WindowEvent event;
        unsigned rests = 0;
        while (writer.tryTakeWindowEvent(event)) {
            rests += std::holds_alternative<WindowRest>(event.effect);
        }
        check(rests == !cancel && writer.releaseWindows(1), "accelerated selected effects drain");
        runtime.serviceImmediate();
        check(writer.ownership() == WindowOwnership::Service, "accelerated ownership return");
        static_cast<void>(runtime.stop());
    }

    void acceleratedBatchBoundary(const Fixture &f, bool late) {
        MachineConfiguration configuration;
        configuration.simulation.servoPeriod = 0.001;
        configuration.simulation.schedulerPeriod = 0.002;
        InProcessSimulationRuntime runtime(configuration);
        runtime.start();
        auto &endpoint = runtime.endpoint();
        auto &writer = *endpoint.planningWindows();
        check(writer.registerEpoch(1, 0) && endpoint.publishDemand({1, 1, ExecutorDemandMode::Run}) == DemandPublishResult::Published
            && writer.requestWindows(1), "batch boundary entry");
        runtime.serviceImmediate();
        const auto plan = timed(f, 2, 1, 0.002);
        const auto successor = timed(f, 1, 1, 0.002, 3);
        const auto first = submit(writer, plan, f.planner);
        runtime.setTickMultiplier(2);
        check(runtime.beginTimedExecution(), "four ticks per batch");
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        const auto wait = [&](unsigned ticks) {
            while (runtime.snapshot().servoTicks != ticks || runtime.executorBatchActive()) {
                check(std::chrono::steady_clock::now() < deadline, "missing batch boundary");
                std::this_thread::yield();
            }
        };
        wait(2);
        reply(writer, first, Status::Ok, plan);
        reply(writer, first, Status::Activated, plan);
        Pool::Handle next;
        if (!late) {
            next = submit(writer, successor, f.planner);
        }
        // Hold the next batch at entry. Tick four must still select a route.
        runtime.setNrtRefillActive(true);
        runtime.releaseRefillOpportunity();
        wait(4);
        WindowSnapshot selected;
        check(writer.tryTakeWindowSnapshot(selected) && selected.window == (late ? 1 : 2)
            && selected.phase == (late ? WindowPhase::Alternative : WindowPhase::Normal), "last tick selects exactly once");
        if (late) {
            next = submit(writer, successor, f.planner);
        }
        // No refill release at tick four. Only the batch guard prevents entry.
        runtime.setNrtRefillActive(false);
        wait(6);
        if (!late) {
            runtime.releaseRefillOpportunity();
        }
        while (!writer.returned(first) || !writer.returned(next)) {
            check(std::chrono::steady_clock::now() < deadline, "batch boundary returns");
            std::this_thread::yield();
        }
        check(endpoint.publishDemand({2, 1, ExecutorDemandMode::Stop}) == DemandPublishResult::Published, "boundary Stop");
        ExecutionEpochFence fence;
        while (!writer.pollFence(fence)) {
            check(std::chrono::steady_clock::now() < deadline, "batch boundary drain");
            runtime.releaseRefillOpportunity();
            std::this_thread::yield();
        }
        runtime.endTimedExecution();
        WindowEvent event;
        unsigned events = 0;
        while (writer.tryTakeWindowEvent(event)) {
            if (events == 8) {
                check(std::get<WindowDecision>(event.effect).choice == (late ? WindowChoice::Alternative : WindowChoice::Successor),
                    "ordered choice at B");
            }
            ++events;
        }
        check(events == (late ? 16 : 21) && fence.result == EpochResult::Stopped, "only selected effects reach rest");
        Pool::Disposition disposition;
        std::shared_ptr<const PlannedExecution> associations;
        unsigned replies = 0;
        while (writer.poll(disposition, associations)) {
            ++replies;
        }
        check(replies == (late ? 2 : 4) && writer.releaseWindows(1), "all tickets settled");
        runtime.serviceImmediate();
        check(writer.ownership() == WindowOwnership::Service, "batch boundary ownership return");
        static_cast<void>(runtime.stop());
    }

    void sessionSupplyHold(const Fixture &f) {
        SimulationExecutor sim(0.001, MachineConfiguration{});
        auto &writer = *sim.planningWindows();
        check(sim.publishDemand({1, 1, ExecutorDemandMode::Run}) == DemandPublishResult::Published
            && writer.registerEpoch(1, 0) && writer.requestWindows(1), "initial request");
        sim.serviceImmediate();
        const auto plan = timed(f, 1, 1, 0.001);
        const auto h = submit(writer, plan, f.planner);
        sim.advanceTick();
        sim.advanceTick();
        reply(writer, h, Status::Ok, plan);
        reply(writer, h, Status::Activated, plan);
        reply(writer, h, Status::Retired, plan);
        WindowEvent event;
        while (writer.tryTakeWindowEvent(event)) { }
        ExecutionEpochFence fence;
        check(!writer.pollFence(fence), "supply rest never seals");
        check(writer.releaseWindows(1), "request release at supply rest");
        sim.serviceImmediate();
        WindowSnapshot snapshot;
        check(writer.ownership() == WindowOwnership::Windows && writer.tryTakeWindowSnapshot(snapshot)
            && snapshot.phase == WindowPhase::SupplyHeld, "supply rest retains ownership");
        check(writer.releaseWindows(1, 2), "request closure of wrong supply boundary");
        sim.serviceImmediate();
        check(writer.ownership() == WindowOwnership::Windows, "wrong boundary cannot release supply hold");
        check(sim.publishDemand({2, 2, ExecutorDemandMode::Run}) == DemandPublishResult::Published, "new epoch during supply hold");
        sim.advanceTick();
        check(writer.tryTakeWindowSnapshot(snapshot) && snapshot.phase == WindowPhase::SupplyHeld
            && !snapshot.execution.demandAccepted && snapshot.execution.epoch == 1, "epoch cannot bypass supply hold");
        check(sim.publishDemand({3, 1, ExecutorDemandMode::Stop}) == DemandPublishResult::Published, "Stop supply hold");
        sim.advanceTick();
        check(writer.pollFence(fence) && fence.result == EpochResult::Stopped && fence.generation == 3, "Stop seals supply wait");
        check(writer.releaseWindows(1), "release after Stop");
        sim.serviceImmediate();
        check(writer.ownership() == WindowOwnership::Service, "Stop closes supply hold");
    }

    void individualCoverage() {
        TrajectoryPlanner planner;
        planner.reset(7);
        const position_t from{1, 0, 0, 0, 0, 0};
        const auto plan = [&](MachineCommand command, PreparedCommandId id) {
            TrajectoryPlannerInput input{std::move(command)};
            input.commandId = id;
            check(planner.enqueue(std::move(input)), "enqueue individual item");
            auto result = planner.planWindow().value();
            check(result && result->items.size() == 1 && result->window.has_value() == std::holds_alternative<PlanChunk>(result->items.front()) && result->hasItemCoverage()
                && result->completesThrough.front() == id, "individual command coverage");

            return result;
        };
        auto line = plan(MoveLine{{}, from, 60}, 41);
        check(std::holds_alternative<PlanChunk>(line->items.front()), "exact stop packet");
        line->completesThrough.clear();
        check(!line->hasItemCoverage(), "reject missing completion");
        auto probe = plan(ProbeMove{1, from, {2, 0, 0, 0, 0, 0}, 60, true, true}, 42);
        check(std::holds_alternative<TriggeredMove>(probe->items.front()), "triggered probe packet");
        probe->completesThrough.push_back(0);
        check(!probe->hasItemCoverage(), "reject extra completion even when zero");
    }

    void denseMotion() {
        TrajectoryLimits limits;
        limits.pathJerk = 500;
        limits.lookaheadDuration = 5;
        TrajectoryPlanner planner(limits, 1100);
        planner.setContinuousPlanningEffort({.boundaryAccelerationMode = ContinuousBoundaryAccelerationMode::Spatial});
        planner.reset(1);
        std::vector<PreparedCommandRecord> commands;
        position_t from{};
        for (unsigned i = 1; i <= 1700; ++i) {
            const position_t to{0.0001 * i, 0, 0, 0, 0, 0};
            auto &line = commands.emplace_back();
            line.id = i;
            line.command = MoveLine{from, to, 180};
            line.metadata.pathMode = ExecutablePathMode::Continuous;
            line.metadata.pathTolerance = 0.00001;
            from = to;
        }
        auto geometry = prepareContinuousGeometry(commands, 0.00001, {});
        check(geometry && planner.enqueuePrepared({.epoch = 1, .sequence = 1, .chain = 1,
            .commands = commands, .pieces = std::move(geometry->pieces)}) && planner.endPreparedChain(1), "dense geometry");
        Plan plan = std::move(planner.planWindow().value());
        check(plan && plan->window->alternative.has_value(), "dense moving plan");
        const auto &stop = *plan->window->alternative;
        check(size(plan) > Core::PLAN_CAPACITY && stop.chunks.size() > 1, "dense multi-chunk routes");
        auto core = executor(0.0001);
        auto &pool = *core->windowPool();
        const auto h = submit(pool, plan, planner);
        core->serviceImmediate();
        double x = 0;
        for (unsigned i = 0; i < 10000; ++i) {
            core->servoTick();
            const auto s = core->currentSnapshot();
            check(!s.faultCode && s.commanded.position.x >= x - 1e-10 && s.commanded.position.x <= x + 0.000301,
                "dense route progress");
            x = s.commanded.position.x;
            if (s.state == BackendState::Held) {
                break;
            }
        }
        const auto s = observe(*core);
        check(pool.returned(h) && s.phase == WindowPhase::SupplyHeld
            && (s.execution.commanded.position - stop.rest.position).length() < 1e-8
            && stationary(s.execution.commanded),
            "dense route supply rest");
        const auto events = effects(*core);
        check(events.size() == 3 * size(plan) + plan->activations.size() + stop.activations.size() + 1,
            "dense route complete ledger");
        std::size_t next = 0;
        for (const auto &event : events) {
            if (const auto *marker = std::get_if<ExecutionMarkerReached>(&event.effect)) {
                const auto &activation = next < plan->activations.size() ? plan->activations[next]
                    : stop.activations.at(next - plan->activations.size());
                check(marker->marker == activation.marker && marker->span == activation.span
                    && marker->parameter == activation.parameter, "dense route marker order");
                ++next;
            }
        }
        check(next == plan->activations.size() + stop.activations.size(), "dense route marker count");

        check(plan->hasItemCoverage() && stop.completesThrough.size() == stop.chunks.size(), "separate route coverage");
        const auto replay = [&](const Plan &candidate, unsigned expectedPackets) {
            WindowExecutionDiagnostics stats;
            WindowExecutionAccounting accounting(stats);
            accounting.stage(candidate, h, identity(candidate));
            PreparedCommandId through = 0;
            for (const auto &event : events) {
                const bool accepted = accounting.observe(event, [&](const SelectedExecutionEffect &effect) {
                    if (effect.completed) {
                        check(std::holds_alternative<ChunkRetired>(event.effect) && effect.completed > through,
                            "only selected retirement advances completion");
                        through = effect.completed;
                    }
                });
                if (!accepted) {
                    check(std::holds_alternative<ChunkRetired>(event.effect) && expectedPackets < size(plan),
                        "malformed coverage rejected at retirement");
                    break;
                }
            }
            check(stats.completedChunks == expectedPackets, "credit only covered packets");

            return through;
        };
        const auto last = [](const auto &coverage) { return std::ranges::max(coverage); };
        check(replay(plan, size(plan)) == std::max(last(plan->completesThrough), last(stop.completesThrough)),
            "selected alternative completes through its own final covered command");
        auto malformed = std::make_shared<PlannedExecution>(*plan);
        std::ranges::fill(malformed->window->alternative->completesThrough, 0);
        check(replay(malformed, size(plan)) == last(plan->completesThrough), "zero coverage retires without advancing completion");
        malformed->window->alternative->completesThrough.pop_back();
        check(replay(malformed, plan->items.size()) == last(plan->completesThrough), "short alternative earns no credit");
        malformed->completesThrough.push_back(0);
        check(!replay(malformed, 0), "oversized normal coverage earns no credit");
    }

    void resident(const Fixture &f) {
        constexpr double tick = 1e-5;
        auto core = executor(tick);
        auto &pool = *core->windowPool();
        const auto plan = timed(f, 9, 4, tick);
        const auto h = submit(pool, plan, f.planner);
        core->serviceImmediate();
        check(effects(*core).empty() && !pool.returned(h), "admission has no effects");
        for (unsigned i = 0; i < 13; ++i) {
            core->servoTick();
        }
        const auto s = observe(*core);
        check(pool.returned(h) && s.phase == WindowPhase::SupplyHeld && s.window == 1
            && s.execution.state == BackendState::Held && !s.execution.faultCode, "resident stop without publisher");
        const auto events = effects(*core);
        check(events.size() == 66, "all resident effects");
        for (unsigned i = 0; i < 13; ++i) {
            const auto base = i * 5;
            check(std::get<ChunkAccepted>(events[base].effect).chunk == i + 1
                && std::get<ExecutionMarkerReached>(events[base + 1].effect).marker == i * 2 + 1
                && std::get<ExecutionMarkerReached>(events[base + 2].effect).parameter == 1
                && std::get<WindowDecision>(events[base + 3].effect).choice == (i == 8 ? WindowChoice::Alternative
                    : i == 12 ? WindowChoice::Complete : WindowChoice::Internal)
                && std::get<ChunkRetired>(events[base + 4].effect).chunk == i + 1, "endpoint order");
        }
        check(std::get<WindowRest>(events.back().effect).supply, "supply rest event");
    }

    void decisionTick(const Fixture &f) {
        constexpr double tick = 1e-5;
        for (unsigned delay : {1U, 2U, 3U}) {
            auto core = executor(tick);
            auto &pool = *core->windowPool();
            const auto a = submit(pool, timed(f, 3, 1, tick), f.planner);
            for (unsigned i = 0; i < delay; ++i) {
                core->servoTick();
            }
            const auto n = submit(pool, timed(f, 1, 1, tick, 4), f.planner);
            for (unsigned i = delay; i < 5; ++i) {
                core->servoTick();
            }
            const auto s = observe(*core);
            const auto events = effects(*core);
            const bool late = delay == 3;
            check(pool.returned(a) && pool.returned(n) && s.phase == WindowPhase::SupplyHeld
                && s.window == (late ? 1 : 2) && events.size() == (late ? 21 : 26), "decision tick ownership");
            check(std::get<WindowDecision>(events[13].effect).choice == (late ? WindowChoice::Alternative : WindowChoice::Successor)
                && std::get<ChunkAccepted>(events[15].effect).chunk == (late ? 4 : 5), "one irreversible decision");
        }

        auto core = executor(4 * tick);
        auto &pool = *core->windowPool();
        const auto a = submit(pool, timed(f, 5, 1, tick), f.planner);
        core->servoTick();
        const auto n = submit(pool, timed(f, 1, 1, tick, 6), f.planner);
        core->servoTick();
        const auto events = effects(*core);
        check(pool.returned(a) && pool.returned(n) && observe(*core).phase == WindowPhase::SupplyHeld
            && events.size() == 36 && std::get<WindowDecision>(events[23].effect).successor == 2
            && std::get<WindowDecision>(events[28].effect).choice == WindowChoice::Alternative, "two exits in one tick");
    }

    void realMotion(const Fixture &f) {
        for (const bool continuation : {false, true}) {
            auto core = executor();
            auto &pool = *core->windowPool();
            const auto a = submit(pool, f.first, f.planner);
            core->servoTick();
            if (continuation) {
                submit(pool, f.second, f.planner);
            }
            std::size_t next = 0;
            double previous = 0;
            for (unsigned i = 0; i < 50000 && core->currentSnapshot().state != BackendState::Held; ++i) {
                core->servoTick();
                const auto s = core->currentSnapshot();
                check(!s.faultCode && s.commanded.position.x >= previous - 1e-10
                    && s.commanded.position.x <= previous + 0.0021, "continuous commanded motion");
                previous = s.commanded.position.x;
                Pool::Disposition result;
                std::shared_ptr<const PlannedExecution> associations;
                while (pool.poll(result, associations)) {
                    if (result.status == Status::Activated && result.id.window > 1 && next < f.remaining.size()) {
                        submit(pool, f.remaining[next++], f.planner);
                    }
                }
            }
            const auto s = observe(*core);
            const auto &end = continuation ? (f.remaining.empty() ? f.second : f.remaining.back())->window->normalExit : f.first->window->alternative->rest;
            check((continuation || pool.returned(a)) && s.phase == (continuation ? WindowPhase::Terminal : WindowPhase::SupplyHeld)
                && (s.execution.commanded.position - end.position).length() < 1e-8
                && stationary(s.execution.commanded),
                "real rolling endpoint");
            const auto events = effects(*core);
            const auto rest = std::get<WindowRest>(events.back().effect);
            check(rest.supply != continuation && (rest.commanded.position - s.execution.commanded.position).length() == 0,
                "matching stationary observation");
            demand(*core, 2, ExecutorDemandMode::Run);
            core->servoTick();
            check(effects(*core).empty() && observe(*core).phase == s.phase, "no automatic departure");
        }
    }

    void controls(const Fixture &f) {
        for (unsigned action = 0; action < 5; ++action) {
            auto core = executor();
            auto &pool = *core->windowPool();
            const auto a = submit(pool, f.first, f.planner);
            core->servoTick();
            if (action == 0) {
                // Begin braking just before B. Complete Feed Hold inside the
                // alternative and resume with the same marker cursor.
                const double duration = pool.active(a)->normal.duration;
                for (double elapsed = 0.001; elapsed + 0.02 < duration; elapsed += 0.001) {
                    core->servoTick();
                }
                demand(*core, 2, ExecutorDemandMode::FeedHold);
                for (unsigned i = 0; i < 500; ++i) {
                    core->servoTick();
                }
                const auto held = observe(*core);
                check(held.phase == WindowPhase::Alternative && held.execution.state == BackendState::Held
                    && !pool.returned(a) && held.execution.commanded.velocity.length() == 0, "hold across B");
                demand(*core, 3, ExecutorDemandMode::Run);
                for (unsigned i = 0; i < 12000 && !pool.returned(a); ++i) {
                    core->servoTick();
                }
                check(observe(*core).phase == WindowPhase::SupplyHeld && pool.returned(a), "resume alternative");
                std::unordered_set<ExecutionMarkerId> markers;
                for (const auto &event : effects(*core)) {
                    if (const auto *marker = std::get_if<ExecutionMarkerReached>(&event.effect)) {
                        check(markers.insert(marker->marker).second, "replayed marker");
                    }
                }
                check(markers.size() == f.first->activations.size() + f.first->window->alternative->activations.size(),
                    "all selected markers");

                continue;
            }

            const auto n = submit(pool, f.second, f.planner);
            for (unsigned i = 0; i < 500; ++i) {
                core->servoTick();
            }
            if (action == 1 || action == 2) {
                demand(*core, 2, action == 1 ? ExecutorDemandMode::Stop : ExecutorDemandMode::Disabled);
                for (unsigned i = 0; i < 500; ++i) {
                    core->servoTick();
                }
                const auto s = observe(*core);
                check(s.execution.state == (action == 1 ? BackendState::Held : BackendState::Disabled)
                    && s.execution.commanded.velocity.length() == 0, "controlled cancellation");
            } else if (action == 3) {
                core->latchEmergencyStop();
            } else {
                core->reportHostFault(123);
            }
            check(pool.returned(a) && pool.returned(n) && core->outputState().safeOutputsRequired, "cancel both slots");
            for (const auto &event : effects(*core)) {
                check(!std::holds_alternative<ChunkRetired>(event.effect) && !std::holds_alternative<WindowRest>(event.effect),
                    "abandonment is not completion");
            }
        }
    }

    Plan movingFork(const Fixture &f) {
        // Split the unit rest-to-rest quintic at half time. The seam is
        // exactly representable with X = 0.5, V = 1.875 and A = 0.
        auto plan = timed(f, 1, 1, 0.5);
        auto &first = std::get<PlanChunk>(plan->items.front());
        auto &left = first.normalMotion[0];
        left.coefficients[2].x = 1.25;
        left.coefficients[3].x = -0.9375;
        left.coefficients[4].x = 0.1875;
        plan->window->normalExit = first.branchState = executionSpanEnd(left);
        auto &alternative = *plan->window->alternative;
        auto &last = alternative.chunks.front();
        auto &right = last.normalMotion[0];
        right.origin.x = 0.5;
        right.coefficients[0].x = 0.9375;
        right.coefficients[2].x = -0.625;
        right.coefficients[4].x = 0.1875;
        alternative.rest = last.branchState = executionSpanEnd(right);

        return plan;
    }

    void checkFault(Core &core, std::uint32_t code) {
        const auto s = core.currentSnapshot();
        check(s.state == BackendState::Faulted && s.faultCode == code && !s.activeChunk && !s.queuedExecutionItems
            && core.outputState().safeOutputsRequired && !core.outputState().executorEnabled, "fault must disable outputs and drain motion");
        ExecutionEvent event;
        check(core.tryTakeEvent(event) && std::get<BackendFault>(event).code == code && !core.tryTakeEvent(event),
            "expected one fault and no hold acknowledgement");
    }

    void movingAdmissionFault(const Fixture &f, ExecutorDemandMode overrideMode) {
        auto core = std::make_unique<Core>(0.001, motionConfiguration(), 123, Core::WindowMode::Session);
        auto &writer = *core->planningWindows();
        demand(*core, 1, ExecutorDemandMode::Run);
        check(writer.registerEpoch(1, 0) && writer.requestWindows(1), "register moving fault");
        core->serviceImmediate();
        const auto first = movingFork(f);
        const auto active = submit(writer, first, f.planner);
        for (unsigned i = 0; i < 250; ++i) {
            core->servoTick();
        }
        demand(*core, 2, ExecutorDemandMode::FeedHold);
        for (unsigned i = 0; i < 20; ++i) {
            core->servoTick();
        }
        const auto before = core->currentSnapshot();
        check(before.executionRate < 1 && before.commanded.velocity.x > 0, "fault while retimed");
        const auto wrong = timed(f, 1, 0, 1, 2);
        const auto rejected = submit(writer, wrong, f.planner);
        core->servoTick();
        check(core->currentSnapshot().state == BackendState::Holding && core->outputState().safeOutputsRequired
            && core->outputState().executorEnabled, "brake with safe spindle output");

        demand(*core, 3, overrideMode);
        auto previous = before.commanded;
        for (unsigned i = 0; i < 500; ++i) {
            const auto s = core->currentSnapshot();
            check(s.commanded.position.x >= previous.position.x && std::abs(s.commanded.acceleration.x) <= 20.000001
                && std::abs(s.commanded.acceleration.x - previous.acceleration.x) <= 0.200001
                && std::abs(s.commanded.velocity.x - previous.velocity.x) <= 0.020001, "discontinuous fault braking");
            if (s.state == BackendState::Faulted) {
                break;
            }
            check(s.state == BackendState::Holding && s.spanProgress == before.spanProgress
                && s.acknowledgedDemandGeneration == 2 && s.committedNormalMotionSeconds == 0, "fault stop lost ownership");
            previous = s.commanded;
            core->servoTick();
        }
        checkFault(*core, PLAN_CONTINUATION_DISCONTINUITY_FAULT);
        const auto end = core->currentSnapshot().commanded;
        check(end.position.x > before.commanded.position.x && end.position.x < 0.5
            && end.velocity.length() == 0 && end.acceleration.length() == 0, "fault stop did not brake to rest");

        ExecutionEpochFence fence;
        check(writer.pollFence(fence) && fence.result == EpochResult::Faulted && fence.partial.chunk == before.activeChunk
            && fence.partial.polynomial == before.activeSpan && fence.partial.parameter == before.spanProgress
            && !writer.pollFence(fence), "fault fence lost partial cursor");
        const auto events = effects(*core);
        check(events.size() == 2 && std::holds_alternative<ChunkAccepted>(events.front().effect)
            && std::get<ExecutionMarkerReached>(events.back().effect).marker == 1, "fault credited abandoned motion");
        reply(writer, active, Status::Ok, first);
        reply(writer, active, Status::Activated, first);
        reply(writer, rejected, Status::Discontinuity, wrong);
        reply(writer, active, Status::Retired, first);
        check(writer.releaseWindows(1), "fault ticket drain");
        core->servoTick();
        check(writer.ownership() == WindowOwnership::Service && core->currentSnapshot().state == BackendState::Faulted
            && core->currentSnapshot().commanded.position.x == end.position.x, "late demand cleared a fault");
    }

    void independentFaults(const Fixture &f) {
        auto core = executor(0.01);
        auto &pool = *core->windowPool();
        const auto a = submit(pool, timed(f, 1, 1, 0.02), f.planner);
        core->servoTick();
        auto wrong = timed(f, 1, 1, 0.02, 2);
        std::get<PlanChunk>(wrong->items.front()).predecessorBranch = 0;
        const auto n = submit(pool, wrong, f.planner);
        core->servoTick();
        checkFault(*core, PLAN_CONTINUATION_DISCONTINUITY_FAULT);
        check(pool.returned(n) && pool.returned(a) && effects(*core).size() == 2, "bad predecessor at rest must fault immediately");

        for (const auto mode : {ExecutorDemandMode::Stop, ExecutorDemandMode::Disabled, ExecutorDemandMode::Run, ExecutorDemandMode::FeedHold}) {
            movingAdmissionFault(f, mode);
        }

        enum class Failure { Missing, Discontinuous, WithinPacket, Generation, Speed, Limit, JointLimit, Emergency, Host };
        for (const auto failure : {Failure::Missing, Failure::Discontinuous, Failure::WithinPacket, Failure::Generation, Failure::Speed,
                Failure::Limit, Failure::JointLimit, Failure::Emergency, Failure::Host}) {
            auto config = motionConfiguration();
            if (failure == Failure::Generation) {
                config.controlledStopLimits.jerk.x = 0;
            } else if (failure == Failure::Speed) {
                config.controlledStopLimits.velocity.x = 1.8;
            } else if (failure == Failure::Limit || failure == Failure::JointLimit) {
                config.controlledStopLimits.acceleration.x = 1;
                if (failure == Failure::Limit) {
                    config.axisPosition.maximum.x = 1;
                } else {
                    config.axes[0].joints = config.positionLimitedJoints = 1;
                    config.axes[0].coordinateScale[0] = -2;
                    config.jointMinimum[0] = -2;
                }
            }
            auto rt = std::make_unique<Core>(0.003, config, 12);
            demand(*rt, 1, ExecutorDemandMode::Run);
            auto &resident = *rt->windowPool();
            auto plan = movingFork(f);
            const auto internal = failure == Failure::WithinPacket;
            if (internal) {
                auto &packet = std::get<PlanChunk>(plan->items.front());
                const auto &stop = *plan->window->alternative;
                check(packet.normalMotion.push(stop.chunks.front().normalMotion[0]), "internal continuation");
                packet.exit = ChunkExit::Terminal;
                packet.branchState = plan->window->normalExit = stop.rest;
                plan->window->alternative.reset();
            }

            const auto h = submit(resident, plan, f.planner);
            rt->servoTick();
            // Inject damage after the writer's proof on this single-threaded test clock.
            auto &next = *const_cast<PlanChunk *>(resident.chunk(h, internal ? 0 : 1));
            if (failure == Failure::Missing) {
                next.normalMotion.size = 0;
            } else {
                next.normalMotion[internal ? 1 : 0].origin.x += 1;
            }
            for (unsigned i = 1; i < 167; ++i) {
                rt->servoTick();
            }
            auto code = failure == Failure::Missing ? PLAN_UNDERRUN_FAULT : PLAN_CONTINUATION_DISCONTINUITY_FAULT;
            if (failure == Failure::Generation || failure == Failure::Speed) {
                check(rt->currentSnapshot().commanded.position.x == 0.5, "invalid brake moved beyond the seam");
            } else {
                const auto atSeam = rt->currentSnapshot();
                check(atSeam.state == BackendState::Holding && atSeam.commanded.position.x > 0.5
                    && atSeam.commanded.position.x < 0.502, "fault must consume the residual millisecond braking");
                if (failure == Failure::Emergency) {
                    rt->latchEmergencyStop();
                    code = EMERGENCY_STOP_FAULT;
                } else if (failure == Failure::Host) {
                    rt->reportHostFault(123);
                    code = 123;
                }
                auto previous = atSeam.commanded;
                for (unsigned i = 0; i < 1000 && !resident.returned(h); ++i) {
                    previous = rt->currentSnapshot().commanded;
                    rt->servoTick();
                }
                const auto end = rt->currentSnapshot().commanded;
                if (failure == Failure::Limit || failure == Failure::JointLimit) {
                    code = SOFT_LIMIT_INVARIANT_FAULT;
                    check(end.position.x == previous.position.x && end.position.x <= 1 && end.position.x > 0.99,
                        "soft limit must retain the last valid command");
                } else if (failure == Failure::Missing || failure == Failure::Discontinuous || internal) {
                    check(end.position.x > 0.6 && end.position.x < 0.7 && end.velocity.length() == 0 && end.acceleration.length() == 0,
                        "missing or discontinuous motion must brake to rest");
                }
            }
            checkFault(*rt, code);
            check(resident.returned(h) && effects(*rt).size() == 3, "untrusted continuation entered or retired");
        }

        ProductionExecutorConfiguration config;
        config.axisPosition.maximum.x = 0.1;
        auto limited = std::make_unique<Core>(0.001, config, 12);
        demand(*limited, 1, ExecutorDemandMode::Run);
        const auto h = submit(*limited->windowPool(), f.first, f.planner);
        for (unsigned i = 0; i < 1000 && !limited->windowPool()->returned(h); ++i) {
            limited->servoTick();
        }
        const auto s = limited->currentSnapshot();
        check(limited->windowPool()->returned(h) && s.faultCode == SOFT_LIMIT_INVARIANT_FAULT
            && s.commanded.position.x <= 0.1 + 1e-9, "RT position limit");
    }

    void blockedControlReplies(const Fixture &f) {
        auto core = executor();
        auto &pool = *core->windowPool();
        const auto plan = timed(f, 1, 1, 1);
        const auto h = submit(pool, plan, f.planner);
        core->servoTick();
        const auto submitReset = [&](unsigned id) {
            return core->trySubmit(FaultResetRequest{id}) == SubmitResult::Submitted;
        };
        for (unsigned i = 1; i <= 16; ++i) {
            check(submitReset(i), "stale reset ticket");
            core->servoTick();
        }
        check(!submitReset(17), "undrained rejections spent twice");
        ExecutionEvent event;
        const auto completed = [&](unsigned id, bool success) {
            check(core->tryTakeEvent(event), "missing control reply");
            const auto &reply = std::get<RequestCompleted>(event);
            check(reply.request == id && reply.succeeded == success, "control completion order");
        };
        completed(1, false);
        check(submitReset(17) && !submitReset(18), "dequeue replenishes one ticket");
        core->servoTick();
        for (unsigned i = 2; i <= 17; ++i) {
            completed(i, false);
        }

        for (unsigned i = 1; i <= 32; ++i) {
            demand(*core, 2 * i, ExecutorDemandMode::FeedHold);
            core->servoTick();
            demand(*core, 2 * i + 1, ExecutorDemandMode::Run);
            core->servoTick();
        }
        for (unsigned i = 18; i <= 33; ++i) {
            check(submitReset(i), "pending reset ticket");
        }
        core->servoTick();
        core->latchEmergencyStop();
        check(pool.returned(h) && core->outputState().safeOutputsRequired && !submitReset(34), "protect with blocked replies");
        for (unsigned i = 0; i < 32; ++i) {
            check(core->tryTakeEvent(event) && std::get<BackendHeld>(event).reason == BackendHoldReason::FeedHold, "missing hold");
        }
        for (unsigned i = 18; i <= 33; ++i) {
            completed(i, false);
        }
        check(core->tryTakeEvent(event) && std::holds_alternative<BackendFault>(event) && !core->tryTakeEvent(event), "single protected fault");
        demand(*core, 66, ExecutorDemandMode::Disabled);
        check(submitReset(34) && submitReset(35), "post-fault tickets");
        core->servoTick();
        completed(34, true);
        completed(35, false);
        check(!core->tryTakeEvent(event) && core->currentSnapshot().state == BackendState::Disabled, "reset cancellation");
        reply(pool, h, Status::Ok, plan);
        reply(pool, h, Status::Activated, plan);
        reply(pool, h, Status::Retired, plan);
        check(effects(*core).size() == 2, "interruption fabricated route completion");
    }

    void lifecyclePressure(const Fixture &f) {
        auto core = executor();
        auto &pool = *core->windowPool();
        const auto h = submit(pool, timed(f, 1, 1, 1), f.planner);
        core->servoTick();
        for (unsigned i = 1; i <= 32; ++i) {
            demand(*core, 2 * i, ExecutorDemandMode::FeedHold);
            core->servoTick();
            demand(*core, 2 * i + 1, ExecutorDemandMode::Run);
            core->servoTick();
        }
        check(core->currentSnapshot().state == BackendState::Held && !core->currentSnapshot().demandAccepted,
            "blocked lifecycle reader backpressures Resume");
        demand(*core, 66, ExecutorDemandMode::Stop);
        core->servoTick();
        check(pool.returned(h) && core->currentSnapshot().demandAccepted && core->outputState().safeOutputsRequired,
            "protected stop under pressure");
        ExecutionEvent event;
        unsigned count = 0;
        while (core->tryTakeEvent(event)) {
            ++count;
        }
        check(count == 33, "no lost lifecycle events");
    }

    void pressure(const Fixture &f) {
        auto core = executor(0.01);
        auto &pool = *core->windowPool();
        const auto terminal = packets(f, 33, 4096);
        const auto h = submit(pool, terminal, f.planner);
        for (unsigned i = 0; i < 3400; ++i) {
            core->servoTick();
        }
        check(pool.returned(h) && observe(*core).phase == WindowPhase::Terminal, "blocked terminal drain");
        reply(pool, h, Status::Ok, terminal);
        reply(pool, h, Status::Activated, terminal);
        reply(pool, h, Status::Retired, terminal);

        demand(*core, 2, ExecutorDemandMode::Run, 2);
        auto a = timed(f, 1, 1, 0.01);
        a->window->epoch = 2;
        std::get<PlanChunk>(a->items.front()).epoch = 2;
        a->window->alternative->chunks.front().epoch = 2;
        auto &span = std::get<PlanChunk>(a->items.front()).normalMotion[0];
        span.duration = 0.02;
        span.inverseDuration = 50;
        span.inverseDurationSquared = 2500;
        span.inverseDurationCubed = 125000;
        const auto active = submit(pool, a, f.planner);
        core->servoTick();
        auto n = packets(f, 33, 4096);
        n->window->epoch = 2;
        n->window->id = 2;
        n->window->predecessor = 1;
        for (auto &item : n->items) {
            auto &chunk = std::get<PlanChunk>(item);
            chunk.epoch = 2;
            chunk.id += 2;
            chunk.branch += 2;
            chunk.predecessorBranch = chunk.id == 3 ? 1 : chunk.id - 1;
            chunk.normalMotion[0].id += 4;
            for (auto &marker : chunk.markers) {
                marker.id += 4;
            }
        }
        for (auto &activation : n->activations) {
            activation.marker += 4;
            activation.span += 4;
        }
        const auto deferred = submit(pool, n, f.planner);
        core->servoTick();
        check(pool.returned(deferred) && observe(*core).phase == WindowPhase::Alternative, "pressure misses B");
        core->servoTick();
        check(pool.returned(active) && pool.returned(deferred) && observe(*core).phase == WindowPhase::SupplyHeld
            && effects(*core).size() == 4207, "deferred successor stale with blocked drain");
    }

    void diagnosticReclamation(const Fixture &f) {
        WindowExecutionDiagnostics stats;
        WindowExecutionAccounting accounting(stats);
        PresentationTracker tracker;
        auto plan = packets(f, 1, 0);
        auto &chunk = std::get<PlanChunk>(plan->items.front());
        const auto history = Pool::SLOTS * Pool::CHUNKS;
        for (unsigned i = 1; i <= 2000; ++i) {
            const Pool::Handle handle{1, 0, i};
            plan->window->id = i;
            const Pool::Identity id{1, i, Entry::Initial, 0, 0};
            accounting.stage(plan, handle, id);
            if (i % 2) {
                accounting.cancel(i);
            } else {
                check(accounting.disposition({handle, id, Status::Stale, {}}, plan) && accounting.drained(false),
                    "rejected candidate drains");
            }
            check(accounting.empty() && plan.use_count() == 1 && !stats.liveTickets && !stats.enteredChunks,
                "abandoned candidate releases ownership without credit");
            chunk.id = i;
            chunk.normalMotion[0].id = 2 * i;
            tracker.observeSelected({.entered = &chunk});
            if (i > history) {
                check(!tracker.executionSpanDiagnostic(1, 2 * (i - history))
                    && tracker.executionSpanDiagnostic(1, 2 * (i - history + 1)), "bounded selected diagnostic eviction");
            }
        }
        check(stats.rejections == 1000 && stats.peakTickets == 1 && stats.reservations == 2000,
            "repeated cancellation and rejection accounting");
    }

    void capacity(const Fixture &f) {
        Pool pool(1, 0.001);
        const auto large = packets(f, 41, 0);
        const auto failure = pool.reserve(large, identity(large)).error();
        check(failure.status == Status::ChunkCapacity && failure.required == 41 && failure.allowed == 40, "chunk limit");
        const auto dense = packets(f, 33, 4097);
        check(pool.reserve(dense, identity(dense)).error().status == Status::MarkerCapacity, "marker limit");
        const auto terminal = packets(f, 33, 2100);
        const auto h = submit(pool, terminal, f.planner);
        auto b = boundary(terminal);
        b.occupied = 5928;
        check(pool.admit(b) == Status::Ok && pool.revoke(h), "exact event fit");
        Pool blocked(2, 0.001);
        const auto other = submit(blocked, terminal, f.planner);
        ++b.occupied;
        check(blocked.admit(b) == Status::EventPressure && !blocked.returned(other), "one over event budget");
        --b.occupied;
        check(blocked.admit(b) == Status::Ok && blocked.revoke(other) && blocked.returned(other), "deferred progress");
        Pool shortPackets(3, 10);
        const auto rejected = submit(shortPackets, packets(f, 9, 0), f.planner, Status::WorkCapacity);
        check(shortPackets.cancel(rejected) == Status::Ok, "work overflow cancellation");
        check(!Pool::Work{65}.fits() && !Pool::Work{1, 9}.fits() && !Pool::Work{1, 0, 257}.fits()
            && !Pool::Work{1, 0, 0, 33}.fits(), "work limits");
    }

    namespace transport = window_transport;

    transport::Reserve reservation(const Plan &plan) {
        const auto &window = *plan->window;
        const auto normal = static_cast<unsigned>(plan->items.size());

        return {identity(plan), normal, size(plan) - normal, window.entry, window.normalExit,
            window.alternative ? window.alternative->rest : window.normalExit, boundary(plan).branch};
    }

    struct BridgeFixture {
        using OrderedReply = transport::Ordered<transport::Reply>;
        using OrderedDisposition = transport::Ordered<Pool::Disposition>;
        std::unique_ptr<transport::Channels> channels = std::make_unique<transport::Channels>();
        std::unique_ptr<Core> core = std::make_unique<Core>(0.001, ProductionExecutorConfiguration{}, 17, Core::WindowMode::Session);
        transport::PeerBridge bridge{*core, *channels, {{17, 0.001}}, TrajectoryLimits{}};
        transport::PeerBridge::Ingress ingress{};
        std::unique_ptr<transport::Upload> packet = std::make_unique<transport::Upload>();
        transport::Sequence sent = 0;
        transport::Sequence request = 0;

        void pump(unsigned passes = 1) {
            for (unsigned i = 0; i < passes; ++i) {
                check(bridge.service(ingress), "bridge transport failed");
            }
        }

        void post(auto operation, EpochId epoch = 1, unsigned session = 17) {
            check(ipcTryPush(channels->requests, {session, ++request, epoch, 0, 0, operation}), "post bridge request");
        }

        OrderedReply receive(Status status = Status::Ok) {
            OrderedReply result;
            check(ipcTryPop(channels->replies, result) && result.value.request == request && result.value.status == status,
                "unexpected bridge reply");

            return result;
        }

        void waiting() {
            OrderedReply reply;
            check(!ipcTryPop(channels->replies, reply), "premature or repeated acknowledgement");
        }

        OrderedReply exchange(auto operation, Status status = Status::Ok) {
            post(operation);
            pump();

            return receive(status);
        }

        using Fence = transport::Ordered<ExecutionEpochFence>;

        Fence fence(EpochResult result, DemandGeneration generation, EpochId epoch = 1) {
            Fence record;
            check(ipcTryPop(channels->fences, record) && record.value.session == 17 && record.value.epoch == epoch
                && record.value.result == result && record.value.generation == generation, "missing or mismatched peer fence");

            return record;
        }

        void noFence() {
            Fence record;
            check(!ipcTryPop(channels->fences, record), "premature or repeated peer fence");
        }

        explicit BridgeFixture(bool enter = true) {
            exchange(transport::Registration{0});
            demand(*core, 1, ExecutorDemandMode::Run);
            if (!enter) {
                core->serviceImmediate();
                return;
            }
            check(ipcTryPush(channels->requests, {17, ++request, 1, 1, 1, transport::Enter{}}), "enqueue handoff");
            pump();
            ingress.serviceItems = 1;
            pump();
            check(core->planningWindows()->ownership() == WindowOwnership::Service, "handoff passed pending control");
            ingress.controls = 1;
            pump(2);
            waiting();
            core->serviceImmediate();
            pump();
            check(receive().value.owner == WindowOwnership::Windows, "servo handoff");
        }

        Pool::Handle reserve(const Plan &plan) {
            return exchange(reservation(plan)).value.handle;
        }

        void write(Pool::Handle handle, const Plan &plan, unsigned index) {
            packet->handle = handle;
            packet->index = index;
            packet->chunk = index < plan->items.size() ? std::get<PlanChunk>(plan->items[index])
                : plan->window->alternative->chunks[index - plan->items.size()];
            check(ipcTryPush(channels->uploads, *packet), "enqueue packet");
            ++sent;
        }

        void acknowledge(Pool::Handle handle) {
            check(channels->returns.acquire(17, handle) && !channels->returns.acquire(17, handle), "exact mirrored return");
        }

        Pool::Handle publish(const Plan &plan) {
            const auto handle = reserve(plan);
            const auto count = plan->items.size() + (plan->window->alternative ? plan->window->alternative->chunks.size() : 0);
            for (unsigned i = 0; i < count; ++i) {
                write(handle, plan, i);
                pump();
            }
            exchange(transport::Finish{handle, sent, false});

            return handle;
        }

        void protect(transport::Sequence id, WindowFailureTarget target) {
            check(ipcTryPush(channels->failures, {target, id}), "enqueue failure");
            pump();
        }

        using Failure = transport::Ordered<WindowFailureReply>;
        Failure failure(transport::Sequence id, WindowFailureStatus status, unsigned prior, EpochId epoch = 1) {
            Failure result;
            check(ipcTryPop(channels->failureReplies, result) && result.value.request == id && result.value.epoch == epoch
                && result.value.status == status && result.through.failures == prior, "failure identity or order");

            return result;
        }

        void disposition(Pool::Handle handle, Status status, unsigned prior, unsigned routes) {
            OrderedDisposition record;
            check(ipcTryPop(channels->dispositions, record) && record.value.handle == handle && record.value.status == status
                && record.through.dispositions == prior && record.through.routes == routes, "disposition order or dependencies");
        }
    };

    using Proxy = transport::FrontendProxy;
    struct CoreRuntime : BackendRuntime {
        std::unique_ptr<Core> core = std::make_unique<Core>(0.001, productionExecutorConfiguration(MachineConfiguration{}, 0.001), 17, Core::WindowMode::Session);
        MotionBackend &endpoint() noexcept override { return *core; }
        void start() override { }
        BackendStopResult stop() noexcept override { return core->currentSnapshot(); }
        BackendCapabilities capabilities() const noexcept override { return {}; }
        bool prepareTriggeredJointMove(const TriggeredJointMove &) noexcept override { return false; }
        void serviceImmediate() override { core->serviceImmediate(); }
        std::uint64_t advanceServiceMotionPeriod() override { return 0; }
        void waitForServiceMotion() override { }
    };

    struct RemoteRuntime : CoreRuntime {
        static constexpr transport::Connection connection{17, 0.001};
        std::unique_ptr<transport::Channels> channels = std::make_unique<transport::Channels>();
        transport::PeerBridge bridge{*core, *channels, {connection}, TrajectoryLimits{}};
        transport::FrontendBackend backend{*core, *channels, connection, {connection}};
        MotionBackend &endpoint() noexcept override { return backend; }
    };

    enum class ProbeControl { Stop, HoldAfterContact, ContactDuringHold };

    template<typename Runtime>
    void probeHandoff(ProbeControl action) {
        Runtime runtime;
        auto &core = *runtime.core;
        MachineSession session(MachineConfiguration{}.unit, InterpretationMode::MachineRun, runtime, {});
        check(session.powerOn(), "probe handoff power");
        const auto program = "G20 G90\nM3 S500\nG38.3 X1 F60\nG64 P0.001\nG1 X2\nM5\nM2\n";
        check(session.beginExecutionEpoch(StartProgram{.programs = {{program, "probe-handoff.ngc"}}}, {}).has_value(), "probe handoff epoch");
        unsigned items = 0;
        const auto service = [&] {
            const auto result = session.serviceProgramOperation(core.currentSnapshot(), false, 64, [] { return true; },
                [](auto update) { update(); }, [&](const auto &, const auto &, const auto &, auto) { ++items; });
            if (result.update.error) {
                throw std::runtime_error(*result.update.error);
            }

            return result.update.state;
        };
        const auto tick = [&] {
            if constexpr (std::same_as<Runtime, RemoteRuntime>) {
                check(runtime.bridge.service({items, 0}), "probe handoff bridge");
            }
            core.servoTick();
        };

        for (unsigned i = 0; i < 50000 && core.currentSnapshot().commanded.position.x < 0.1; ++i) {
            tick();
            service();
            std::this_thread::yield();
        }
        check(items == 1 && core.outputState().spindle.enabled && core.currentSnapshot().commanded.velocity.x > 0,
            "probe owns motion after spindle entry");

        auto &commands = session.coordinator().commands();
        const bool stop = action == ProbeControl::Stop;
        if (stop) {
            check(commands.tryPush(Stop{}), "Stop during probe");
            service();
        } else {
            if (action == ProbeControl::ContactDuringHold) {
                check(commands.tryPush(FeedHold{}), "hold moving probe");
                service();
                tick();
                check(core.currentSnapshot().state == BackendState::Holding, "probe braking before contact");
            }
            core.setDigitalInputSample(0, true);
        }

        // Withhold the frontend through the first stationary snapshot.
        for (unsigned i = 0; i < 2000 && core.currentSnapshot().state != BackendState::Held; ++i) {
            tick();
        }
        const auto rest = core.currentSnapshot();
        check(rest.state == BackendState::Held && stationary(rest.commanded) && rest.commanded.position.x < 1, "probe reached early rest");
        if (stop) {
            check(core.outputState().safeOutputsRequired && !core.outputState().spindle.enabled, "probe Stop sealed with unsafe spindle output");
        } else if (action == ProbeControl::HoldAfterContact) {
            check(commands.tryPush(FeedHold{}), "hold before reading completed contact");
            service();
            tick();
            check(core.currentSnapshot().demandedMode == ExecutorDemandMode::FeedHold && service() == ProgramOperationState::Paused,
                "delayed probe completion cancelled a newer Feed Hold");
            check(commands.tryPush(Resume{}), "explicit Resume after contact");
        }
        check(!rest.activeChunk && !rest.spanProgress, "completed probe still advertised as active");

        for (unsigned i = 0; i < 50000; ++i) {
            const auto state = service();
            if (state == (stop ? ProgramOperationState::StopComplete : ProgramOperationState::Completed)) {
                check(session.driver().epochDrained() && !core.outputState().spindle.enabled, "probe handoff drain");
                check(stop ? session.driver().epochFence()->partial.chunk != 0 : std::abs(core.currentSnapshot().commanded.position.x - 2) < 1e-8,
                    "probe partial cursor or resumed endpoint");
                (void)session.finishExecutionEpoch(stop ? ExecutionEpochOutcome::Stopped : ExecutionEpochOutcome::Completed);
                check(session.powerOff(), "probe handoff shutdown");
                return;
            }
            tick();
            std::this_thread::yield();
        }
        throw std::runtime_error(session.driver().activity());
    }

    void remoteSession() {
        RemoteRuntime runtime;
        MachineSession session(MachineConfiguration{}.unit, InterpretationMode::MachineRun, runtime, {});
        check(session.powerOn(), "portable session power");
        unsigned items = 0;
        for (auto activity : {MachineActivity::Program, MachineActivity::Mdi}) {
            session.presentationTracker().reset();
            const auto program = activity == MachineActivity::Program
                ? "G20 G90 G64 P0.001\nG0 X0.1\nG1 X0.2 F60\nM0\nG0 X0.3\nM2\n"
                : "G20 G90 G64 P0.001\nG1 X0.4 F60\nM2\n";
            const auto epoch = session.beginExecutionEpoch(StartProgram{.programs = {{program, "portable.ngc"}}, .activity = activity},
                runtime.core->currentSnapshot().commanded.position);
            check(epoch && session.driver().registering(), "start remote session epoch");
            bool paused = false;
            for (unsigned step = 0; step < 50000; ++step) {
                check(runtime.bridge.service({items, 0}), "portable session bridge");
                runtime.core->servoTick();
                const auto result = session.serviceProgramOperation(runtime.core->currentSnapshot(), false, 64, [] { return true; },
                    [](auto update) { update(); }, [&](const auto &, const auto &, const auto &, auto) { ++items; });
                if (result.update.error) {
                    throw std::runtime_error(*result.update.error);
                }
                if (result.update.state == ProgramOperationState::Paused) {
                    check(!paused && runtime.backend.ownership() == WindowOwnership::Service
                        && session.coordinator().commands().tryPush(Resume{}), "remote M0 after handoff");
                    paused = true;
                }
                if (result.update.state == ProgramOperationState::Completed) {
                    break;
                }
                std::this_thread::yield();
            }
            const auto &stats = session.driver().planningDiagnostics().windows;
            check(stats.epoch == *epoch && stats.terminalRests && stats.fence == EpochResult::Completed && runtime.backend.deliveryDrained()
                && paused == (activity == MachineActivity::Program) && !items
                && stats.markers == (activity == MachineActivity::Program ? 3 : 1), "remote session presentation and fence");
            (void)session.finishExecutionEpoch(ExecutionEpochOutcome::Completed);
        }
        check(session.powerOff(), "portable session shutdown");
    }

    struct RemoteProgram : RemoteRuntime {
        ExecutorDemandController demand{backend};
        PreparedGeometryForwardChannel forward;
        GeometryFeedbackChannel feedback;
        std::atomic<bool> cancelled{false};
        PreparedTrajectoryExecutionDriver driver{backend, demand, forward, feedback, cancelled, {}, 2};
        SessionCommandQueue commands;
        ProgramExecutionController controller{demand, driver, commands};
        const WindowExecutionDiagnostics &stats = driver.planningDiagnostics().windows;
        GeometrySequence sequence = 0;
        PreparedCommandId activated = 0;
        PreparedCommandId completed = 0;
        ChunkId lastChunk = 0;
        unsigned service = 0;

        explicit RemoteProgram(unsigned lines = 8) {
            check(demand.request(1, ExecutorDemandMode::Idle), "remote power on");
            core->servoTick();
            check(driver.begin() && driver.registering(), "remote registration pending");
            controller.begin(1);
            for (unsigned i = 1; i <= lines; ++i) {
                send(lineSlice(i));
            }
            if (lines) {
                send(PreparedContinuousEnd{.chain = 1});
            }
            send(PreparedProgramEnd{});
        }

        void send(auto message) {
            message.epoch = 1;
            message.sequence = ++sequence;
            check(forward.tryPush(std::make_unique<PreparedStreamMessage>(std::move(message))), "remote prepared stream");
        }

        void frontend(bool pump = true, bool observeSnapshot = true) {
            if (observeSnapshot) {
                controller.service(core->currentSnapshot(), false);
            }
            driver.serviceBackend([&](const ExecutionEvent &event) {
                controller.observeBackendEvent(event);
            }, [&](const SelectedExecutionEffect &effect) {
                if (effect.entered) {
                    check(lastChunk < effect.entered->id, "remote physical identifiers");
                    lastChunk = effect.entered->id;
                }
                if (effect.activated) {
                    check(effect.activated == ++activated, "remote activation order");
                }
                if (effect.completed) {
                    check(effect.completed > completed && effect.completed <= activated, "remote completion order");
                    completed = effect.completed;
                }
            }, controller.stopRequested());
            controller.observeDriverState();
            if (pump && controller.active() && !controller.stopRequested()) {
                for (unsigned i = 0; i < 64; ++i) {
                    if (!driver.pumpOne([&](const MachineCommand &, const ExecutionItem &) { ++service; })) {
                        break;
                    }
                }
            }
        }

        void peer(unsigned ticks = 1) {
            check(bridge.service({service, 0}), "remote peer service");
            for (unsigned i = 0; i < ticks; ++i) {
                core->servoTick();
            }
        }

        void until(auto done, bool pump = true) {
            for (unsigned i = 0; i < 10000 && !done(); ++i) {
                frontend(pump);
                peer(20);
            }
            if (!done()) {
                throw std::runtime_error(std::format("remote timeout: {} / {} / {}, state {}", driver.activity(),
                    driver.error().value_or(""), controller.error().value_or(""), static_cast<int>(controller.state())));
            }
        }
    };

    void remoteRegistration() {
        for (bool accepted : {false, true}) {
            RemoteProgram f(0);
            f.frontend();
            f.frontend();
            check(f.driver.registering() && f.demand.mode() == ExecutorDemandMode::Idle, "no Run before registration");
            if (accepted) {
                f.peer();
            }
            check(f.commands.tryPush(Stop{}), "stop registration");
            f.frontend();
            check(f.demand.mode() == ExecutorDemandMode::Stop && f.demand.lastGeneration() == 2, "Stop bypasses registration");
            f.until([&] { return !f.controller.active(); });
            check(f.controller.state() == ProgramExecutionState::StopComplete && f.driver.epochDrained() == accepted
                && f.driver.unregistered() != accepted, "only registered Stop has a fence");
        }
        RemoteProgram f(0);
        check(f.commands.tryPush(FeedHold{}), "hold registration");
        f.until([&] { return f.controller.paused(); });
        check(f.demand.mode() == ExecutorDemandMode::FeedHold && f.commands.tryPush(Resume{}), "start held until explicit resume");
        f.until([&] { return !f.controller.active(); });
        check(f.controller.state() == ProgramExecutionState::Completed && f.driver.epochDrained(), "empty remote program");
    }

    void remoteRecovery(bool starve) {
        RemoteProgram f;
        f.until([&] { return f.stats.enteredChunks != 0; });
        if (starve) {
            f.peer(60000);
            f.until([&] { return f.driver.supplyHeld() && f.driver.hasPendingPublication(); });
            check(f.commands.tryPush(FeedHold{}), "hold pending restart");
            f.until([&] { return f.controller.paused() && !f.driver.hasPendingPublication(); });
            check(!f.stats.restartActivations && f.stats.cancellations && f.commands.tryPush(Resume{}), "cancel old restart");
        }
        f.until([&] { return f.driver.state() == PreparedDriverState::Completed || !f.controller.active(); });
        check(f.controller.active() && f.backend.ownership() == WindowOwnership::Service && f.completed == 8
            && f.activated == 8 && !f.stats.liveTickets && f.stats.peakTickets <= 2, "remote selected effects and ownership");
        check(starve ? f.stats.restartActivations && f.stats.supplyRests : f.stats.successors && !f.stats.supplyRests,
            "remote selected continuation");
        f.frontend();
        f.peer();
        if (starve) {
            f.controller.service(f.core->currentSnapshot(), false);
            check(f.controller.active() && !f.driver.epochDrained(), "terminal snapshot waits for delivery");
        } else {
            for (unsigned i = 0; i < 10 && !f.driver.epochDrained(); ++i) {
                f.peer();
                f.frontend(false, false);
            }
            check(f.controller.active() && f.driver.epochDrained(), "delivery waits for terminal snapshot");
        }
        f.until([&] { return !f.controller.active(); });
        check(f.controller.state() == ProgramExecutionState::Completed && f.stats.fence == EpochResult::Completed, "remote join");
    }

    void remoteInterrupt(bool commit) {
        RemoteProgram f(2);
        f.until([&] { return f.driver.hasPendingPublication(); });
        f.frontend();
        check(f.stats.reservations == 1 && !f.stats.commits && f.driver.hasPendingPublication(), "Finish pending");
        if (commit) {
            check(f.bridge.service({}), "commit before Stop");
        }
        check(f.commands.tryPush(Stop{}), "interrupt remote Finish");
        f.frontend();
        f.core->servoTick();
        f.until([&] { return !f.controller.active(); });
        check(f.controller.state() == ProgramExecutionState::StopComplete && f.driver.epochDrained() && !f.stats.liveTickets
            && !f.activated && !f.completed && f.stats.commits == commit && f.stats.cancellations == !commit,
            "settle interrupted Finish by disposition or cancellation");
    }

    void remoteLateReserve() {
        RemoteProgram f;
        f.until([&] { return f.stats.commits == 1 && f.driver.hasPendingPublication(); });
        transport::Ordered<transport::Reply> delayed;
        check(ipcTryPop(f.channels->replies, delayed) && delayed.value.handle.generation, "hold moving reservation reply");
        f.peer(60000);
        f.until([&] { return f.driver.supplyHeld(); });
        check(f.driver.hasPendingPublication() && !f.stats.restartCommits && !f.stats.cancellations, "retain obsolete Reserve until reply");
        check(ipcTryPush(f.channels->replies, delayed), "deliver obsolete Reserve");
        f.frontend();
        check(f.driver.hasPendingPublication() && !f.stats.cancellations, "pending private cancellation");
        f.until([&] { return !f.controller.active(); });
        check(f.controller.state() == ProgramExecutionState::Completed && f.stats.cancellations == 1
            && f.stats.restartActivations && f.completed == 8, "fresh recovery after late reservation");
    }

    void remoteFinishPressure() {
        RemoteProgram f;
        f.until([&] { return f.driver.hasPendingPublication(); });
        f.frontend();
        transport::Ordered<transport::Reply> finish{};
        for (unsigned i = 0; i < Pool::CHUNKS && !ipcTryPop(f.channels->replies, finish); ++i) {
            f.peer();
        }
        check(finish.value.handle.generation && finish.value.status == Status::Ok, "withhold successful Finish");
        f.peer(60000);
        for (unsigned i = 0; i < 32; ++i) {
            f.peer();
            f.frontend();
        }
        check(f.driver.hasPendingPublication() && !f.stats.commits && !f.stats.admissions && !f.completed
            && !f.activated && f.backend.returned(finish.value.handle), "returns and early effects cannot settle pending Finish");
        check(f.commands.tryPush(Stop{}), "Stop under reply pressure");
        for (unsigned i = 0; i < 8; ++i) {
            f.frontend();
            f.peer();
        }
        check(f.controller.active() && f.controller.stoppedPosition() && !f.driver.epochDrained()
            && f.backend.sealed() && !f.driver.epochFence(), "Stop acknowledged independently of blocked delivery");
        check(ipcTryPush(f.channels->replies, finish), "release Finish");
        f.until([&] { return !f.controller.active(); });
        check(f.controller.state() == ProgramExecutionState::StopComplete && f.driver.epochDrained()
            && f.stats.activations == 1 && f.stats.supplyRests == 1 && f.completed && f.completed < 8
            && !f.stats.cancellations && !f.stats.restartActivations, "settle selected prefix after delayed Finish");
    }

    void remoteFailure() {
        RemoteProgram f;
        f.until([&] { return f.stats.enteredChunks != 0; });
        f.send(PreparedFailure{.error = "remote preparation failure"});
        f.cancelled.store(true);
        f.until([&] { return !f.controller.active(); });
        check(f.controller.error() == "remote preparation failure" && f.driver.epochDrained() && f.stats.failedRests == 1
            && f.stats.fence == EpochResult::PlanningFailed && !f.stats.liveTickets && f.completed < 8
            && f.controller.stoppedPosition() && f.controller.stoppedPosition()->x == f.core->currentSnapshot().commanded.position.x,
            "remote protected failure reconciled at selected rest");
    }

    void remoteLoss() {
        RemoteProgram f;
        f.until([&] { return f.driver.hasPendingPublication(); });
        check(ipcTryPush(f.channels->fences, {{}, {18, 1, EpochResult::Completed, 1, 0, {}}}), "stale connection fence");
        f.frontend();
        check(f.controller.state() == ProgramExecutionState::Error && !f.driver.windowOutstanding() && !f.driver.epochDrained()
            && !f.completed && !f.backend.deliveryDrained(), "invalidate outstanding remote ownership without credit");
        f.bridge.closeWriter();
        f.bridge.quiesce();
    }

    struct ProxyFixture {
        static constexpr transport::Connection connection{17, 0.001};
        std::unique_ptr<transport::Channels> channels = std::make_unique<transport::Channels>();
        std::unique_ptr<Core> core = std::make_unique<Core>(0.001, ProductionExecutorConfiguration{}, 17, Core::WindowMode::Session);
        transport::PeerBridge bridge{*core, *channels, {connection}, TrajectoryLimits{}};
        Proxy proxy{*channels, connection, {connection}};
        transport::Sequence service = 0;

        void pump(unsigned passes = 1) {
            for (unsigned i = 0; i < passes; ++i) {
                check(bridge.service({1, 1}), "proxy peer service");
            }
        }

        template<typename T>
        T take() {
            const auto delivery = proxy.service(service);
            check(delivery && std::holds_alternative<T>(*delivery), "unexpected proxy delivery");

            return std::get<T>(*delivery);
        }

        transport::Reply reply(Status status = Status::Ok) {
            const auto result = take<transport::Reply>();
            check(result.status == status, "proxy reply status");

            return result;
        }

        void drainService() {
            ExecutionEvent event;
            while (core->tryTakeEvent(event)) {
                ++service;
            }
        }

        explicit ProxyFixture(bool windows = true) {
            check(proxy.registerEpoch(1, 0, {}) == Status::Ok && proxy.enter({}) != Status::Ok, "registration pending");
            pump();
            reply();
            demand(*core, 1, ExecutorDemandMode::Run);
            if (windows) {
                check(proxy.enter({1, 1}) == Status::Ok && bridge.service({1, 0}), "post frontend entry");
                core->serviceImmediate();
                take<std::monostate>();
                pump();
                core->serviceImmediate();
                pump();
                check(reply().owner == WindowOwnership::Windows, "proxy ownership");
            }
        }

        Pool::Handle reserve(const Plan &plan) {
            check(proxy.reserve(plan, identity(plan)).status == Status::Ok, "proxy reserve");
            pump();

            return reply().handle;
        }

        Pool::Handle upload(const Plan &plan) {
            const auto handle = reserve(plan);
            for (unsigned i = 0; i < size(plan); ++i) {
                check(proxy.stage(handle, i) == Status::Ok, "proxy stage");
                pump();
            }
            check(proxy.finish(handle, false) == Status::Ok && proxy.finish(handle, true) == Status::Busy, "one pending Finish");
            pump();

            return handle;
        }

        void leave(transport::Sequence completedSupply = 0) {
            check(proxy.leave(completedSupply) == Status::Ok, "proxy leave");
            pump();
            core->serviceImmediate();
            pump();
            drainService();
            check(reply().owner == WindowOwnership::Service, "proxy service acknowledgement");
        }
    };

    void proxyHandoff(const Fixture &f) {
        ProxyFixture b(false);
        auto &proxy = b.proxy;
        b.core->serviceImmediate();
        check(b.core->tryPublish(test::serviceProbe(1, 1, 0)) == PublishResult::Published, "proxy service publication");
        // Allow the service probe to finish braking.
        for (unsigned i = 0; i < 1003; ++i) {
            b.core->servoTick();
        }
        ExecutionEvent event;
        unsigned held = 0;
        while (b.core->tryTakeEvent(event)) {
            ++held;
        }
        check(held && proxy.enter({1, 0}) == Status::Ok, "entry with outstanding service effects");
        b.pump();
        b.core->serviceImmediate();
        b.pump();
        b.service = held - 1;
        b.take<std::monostate>();
        check(proxy.reserve(f.first, identity(f.first)).status != Status::Ok, "handoff crossed service effect");
        b.service = held;
        check(b.reply().owner == WindowOwnership::Windows, "missing frontend entry");

        check(proxy.requestFailure({1, WindowFailureScope::Moving, 9}).value() == 1, "obsolete failure");
        b.pump();
        b.core->servoTick();
        b.pump();
        check(b.take<WindowFailureReply>().status == WindowFailureStatus::Stale, "stale failure blocked publication");
        check(proxy.requestFailure({1, WindowFailureScope::Epoch}).value() == 2, "fresh failure");
        b.pump();
        b.bridge.quiesce();
        b.pump();
        check(b.take<WindowFailureReply>().status == WindowFailureStatus::Interrupted && !proxy.drained(),
            "quiescence manufactured protected rest");
        b.take<std::monostate>();
        check(!proxy.service(held - 1), "accepted regressing delivery count");
    }

    void proxySelection(const Fixture &f) {
        for (const bool late : {false, true}) {
            ProxyFixture b;
            const auto first = timed(f, 1, 1, 0.002);
            const auto next = timed(f, 1, 0, 0.002, 2);
            const auto a = b.upload(first);
            b.reply();
            b.core->servoTick();
            b.pump(2);
            check(b.take<Proxy::Disposition>().value.status == Status::Ok
                && b.proxy.reserve(next, identity(next)).status == Status::Busy, "admission allowed speculation");
            check(b.take<Proxy::Disposition>().value.status == Status::Activated, "missing initial activation");
            const auto n = b.reserve(next);
            check(b.proxy.stage(n, 0) == Status::Ok, "stage successor");
            b.pump();
            if (late) {
                for (unsigned i = 0; i < 3; ++i) {
                    b.core->servoTick();
                }
            }
            check(b.proxy.finish(n, false) == Status::Ok, "post moving Finish");
            b.pump();
            b.reply();
            for (unsigned i = 0; i < 4; ++i) {
                b.core->servoTick();
            }
            b.pump(16);
            for (unsigned i = 0; i < 11; ++i) {
                if (!late && i == 2) {
                    check(b.take<Proxy::Disposition>().value.status == Status::Ok, "successor admission order");
                }
                if (!late && i == 5) {
                    check(b.take<Proxy::Disposition>().value.status == Status::Retired
                        && b.take<Proxy::Disposition>().value.status == Status::Activated, "moving activation dependencies");
                }
                const auto event = b.take<WindowEvent>();
                check(event.window == (late || i < 5 ? 1 : 2), "effects from unselected window");
                if (i == 3) {
                    check(std::get<WindowDecision>(event.effect).choice == (late ? WindowChoice::Alternative : WindowChoice::Successor),
                        "frontend moving decision");
                }
            }
            check(b.take<Proxy::Disposition>().value.status == Status::Retired, "missing selected retirement");
            if (late) {
                const auto stale = b.take<Proxy::Disposition>();
                check(stale.value.status == Status::Stale && stale.associations == next, "late work earned credit");
            }
            check(b.proxy.returned(a) && b.proxy.returned(n) && !b.proxy.drained(), "storage return sealed epoch");
            b.take<std::monostate>();
            b.leave(late ? 1 : 0);
            demand(*b.core, 2, ExecutorDemandMode::Idle);
            b.core->serviceImmediate();
            b.pump();
            b.drainService();
            check(b.take<ExecutionEpochFence>().result == EpochResult::Completed && b.proxy.drained(), "proxy normal drain");
        }
    }

    void proxyPressure(const Fixture &f) {
        ProxyFixture b;
        auto &proxy = b.proxy;
        auto plan = timed(f, 32, 1, 0.001);
        std::weak_ptr<const PlannedExecution> retained = plan;
        const auto handle = b.upload(plan);
        plan.reset();
        BridgeFixture::OrderedReply delayed;
        check(ipcTryPop(b.channels->replies, delayed), "delay Finish");
        for (unsigned i = 0; i < 16; ++i) {
            b.core->servoTick();
        }
        b.pump(70);
        const auto &routes = b.channels->routes;
        check(routes.head == 64 && !routes.tail, "route ring must fill before failure");
        b.take<std::monostate>();
        check(proxy.requestFailure({1, WindowFailureScope::Moving, 1}).value() == 1
            && !proxy.requestFailure({1, WindowFailureScope::Epoch}), "independent failure ticket");
        b.pump();
        for (unsigned i = 0; i < 20; ++i) {
            b.core->servoTick();
        }
        b.pump(3);
        b.take<std::monostate>();
        WindowSnapshot snapshot;
        check(proxy.snapshot(snapshot) && snapshot.phase == WindowPhase::FailedRest && proxy.returned(handle)
            && !retained.expired() && !proxy.drained() && b.core->outputState().safeOutputsRequired,
            "snapshot or return settled undelivered plan");
        check(ipcTryPush(b.channels->replies, delayed), "release Finish");
        b.reply();
        for (auto status : {Status::Ok, Status::Activated}) {
            const auto d = b.take<Proxy::Disposition>();
            check(d.value.status == status && d.associations == retained.lock(), "admission before activation");
        }
        for (unsigned i = 0; i < 166; ++i) {
            b.pump();
            if (i == 82) {
                check(b.take<WindowFailureReply>().status == WindowFailureStatus::Latched, "latch dependencies");
            }
            const auto event = b.take<WindowEvent>();
            check(event.window == 1 && !retained.expired(), "premature association release");
            const auto chunk = i / 5 + 1;
            if (i == 165) {
                check(std::get<WindowRest>(event.effect).supply, "missing protected supply rest");
            } else if (i % 5 == 0) {
                check(std::get<ChunkAccepted>(event.effect).chunk == chunk, "proxy acceptance");
            } else if (i % 5 <= 2) {
                const auto &marker = std::get<ExecutionMarkerReached>(event.effect);
                check(marker.chunk == chunk && marker.marker == 2 * (chunk - 1) + i % 5 && marker.parameter == i % 5 - 1, "proxy marker");
            } else if (i % 5 == 3) {
                const auto choice = chunk == 33 ? WindowChoice::Complete : chunk == 32 ? WindowChoice::Alternative : WindowChoice::Internal;
                check(std::get<WindowDecision>(event.effect).choice == choice, "proxy branch");
            } else {
                check(std::get<ChunkRetired>(event.effect).chunk == chunk, "proxy retirement");
            }
        }
        check(b.take<Proxy::Disposition>().value.status == Status::Retired, "retirement dependencies");
        check(retained.expired() && b.take<WindowFailureReply>().status == WindowFailureStatus::AtRest, "failed rest dependencies");
        const auto fence = b.take<ExecutionEpochFence>();
        check(fence.result == EpochResult::PlanningFailed && fence.failureRequest == 1 && !proxy.drained(), "seal before ownership return");
        b.leave();
        check(proxy.drained(), "proxy failed drain");
        b.take<std::monostate>();
    }

    void proxyInterrupted(const Fixture &f) {
        ProxyFixture b;
        auto &proxy = b.proxy;
        const auto plan = timed(f, 10, 0, 0.001);
        const auto handle = b.reserve(plan);
        for (unsigned i = 0; i < 8; ++i) {
            check(proxy.stage(handle, i) == Status::Ok, "fill upload ring");
        }
        check(proxy.stage(handle, 8) == Status::Busy && proxy.stage(handle, 0) == Status::Duplicate
            && proxy.finish(handle, false) == Status::Incomplete, "upload backpressure");
        b.pump();
        check(proxy.stage(handle, 8) == Status::Ok, "retry upload");
        b.pump();
        check(proxy.stage(handle, 9) == Status::Ok && proxy.finish(handle, false) == Status::Ok, "pending commit");
        b.pump();
        b.take<std::monostate>();
        demand(*b.core, 2, ExecutorDemandMode::Stop);
        b.core->servoTick();
        b.pump(7);
        b.reply(Status::Stale);
        b.take<std::monostate>();
        check(proxy.finish(handle, true) == Status::Ok, "cancel sealed upload");
        b.pump();
        b.reply();
        check(proxy.returned(handle) && !proxy.drained(), "private cancellation without completion");
        b.drainService();
        check(b.take<ExecutionEpochFence>().result == EpochResult::Stopped, "Stop fence passed held service event");
        b.leave();
        check(proxy.drained() && proxy.registerEpoch(1, 2, {1, 1}) == Status::Stale
            && proxy.registerEpoch(2, 2, {1, 1}) == Status::Ok, "proxy epoch rollover");
        b.pump();
        b.reply();
        check(proxy.cancelRegistration() == Status::Ok, "cancel unstarted epoch");
        b.pump();
        b.reply();
        b.take<std::monostate>();
    }

    void proxyValidation(const Fixture &f) {
        ProxyFixture b;
        auto &proxy = b.proxy;
        auto plan = timed(f, 1, 1, 0.002);
        auto &activation = plan->window->alternative->activations.front();
        ++activation.marker;
        check(proxy.reserve(plan, identity(plan)).status == Status::Invalid, "alternative association mismatch");
        --activation.marker;
        auto &chunk = std::get<PlanChunk>(plan->items.front());
        chunk.normalMotion[0].duration = 0;
        const auto handle = b.upload(plan);
        b.reply(Status::Invalid);
        check(!proxy.returned(handle) && proxy.finish(handle, true) == Status::Ok, "failed peer verification lost writer");
        b.pump();
        b.reply();
        check(proxy.returned(handle) && proxy.reserve(plan, identity(plan)).status == Status::Stale, "private ID replay");
        auto next = timed(f, 1, 0, 0.001);
        next->window->id = 2;
        const auto fresh = b.reserve(next);
        check(fresh.slot == handle.slot && fresh.generation == handle.generation + 1
            && proxy.stage(handle, 0) == Status::Stale && proxy.stage(fresh, 0) == Status::Ok, "proxy stale generation");
        std::weak_ptr<const PlannedExecution> retained = next;
        next.reset();
        check(!retained.expired(), "private plan lifetime");
        proxy.disconnect();
        b.bridge.quiesce();
        check(retained.expired() && !proxy.service(0) && !proxy.drained() && !proxy.returned(fresh), "loss manufactured drain");

        ProxyFixture bad;
        check(bad.proxy.reserve(f.first, identity(f.first)).status == Status::Ok, "stale reply setup");
        bad.pump();
        BridgeFixture::OrderedReply reply;
        check(ipcTryPop(bad.channels->replies, reply), "intercept reservation");
        ++reply.value.session;
        check(ipcTryPush(bad.channels->replies, reply) && !bad.proxy.service(0) && !bad.proxy.service(0), "foreign reply accepted");
    }

    void bridgeInterruptions(const Fixture &f) {
        BridgeFixture b;
        const auto plan = timed(f, 1, 1, 0.002);
        const auto invalid = b.reserve(plan);
        auto malformed = timed(f, 1, 1, 0.002);
        std::get<PlanChunk>(malformed->items.front()).normalMotion[0].duration = 0;
        b.write(invalid, malformed, 0);
        b.write(invalid, malformed, 1);
        b.pump();
        b.exchange(transport::Finish{invalid, b.sent, false}, Status::Invalid);
        b.exchange(transport::Finish{invalid, b.sent, true});
        b.acknowledge(invalid);
        const auto first = b.reserve(plan);
        b.write(first, plan, 1);
        b.exchange(transport::Finish{first, b.sent, false}, Status::Incomplete);
        b.exchange(reservation(plan), Status::Busy);
        b.write(first, plan, 0);
        b.write(first, plan, 0);
        b.post(transport::Finish{first, b.sent, false});
        b.pump();
        b.waiting();
        b.pump();
        b.receive(Status::Duplicate);
        b.core->servoTick();
        check(!b.channels->returns.acquire(17, first), "bad transfer released privately owned bytes");

        b.write(first, plan, 1);
        b.write(first, plan, 0);
        b.post(transport::Finish{first, b.sent, true});
        b.pump();
        b.waiting();
        check(!b.channels->returns.acquire(17, first), "cancel before drain");
        b.pump();
        b.receive();
        const auto second = b.reserve(plan);
        check(second.slot != first.slot, "reissued unobserved generation");
        b.exchange(transport::Finish{second, b.sent, true});
        b.exchange(reservation(plan), Status::Busy);
        b.acknowledge(first);
        const auto next = b.reserve(plan);
        check(next.slot == first.slot && next.generation == first.generation + 1, "fresh generation");
        b.write(first, plan, 0);
        b.exchange(transport::Finish{first, UINT64_MAX, true}, Status::Stale);
        b.write(next, plan, 1);
        b.exchange(transport::Finish{next, b.sent, false}, Status::Incomplete);
        b.post(transport::Finish{next, b.sent, true}, 2);
        b.pump();
        b.receive(Status::Stale);
        b.exchange(transport::Finish{next, b.sent - 1, true}, Status::Invalid);
        b.exchange(transport::Finish{next, UINT64_MAX, true}, Status::Invalid);
        b.write(next, plan, 0);
        b.write(first, plan, 0);
        b.exchange(transport::Finish{next, b.sent - 1, false}, Status::Invalid);
        b.exchange(transport::Finish{next, b.sent, false});
        b.core->servoTick();
        b.pump(2);
        b.disposition(next, Status::Ok, 0, 0);
        b.disposition(next, Status::Activated, 1, 0);
        b.acknowledge(second);
        b.bridge.quiesce();
        b.acknowledge(next);
        check(!b.bridge.drained(), "teardown lost active ticket");
        b.pump(8);
        b.disposition(next, Status::Retired, 2, 2);
        check(b.bridge.drained(), "quiescent active drain");
    }

    void bridgeOrdering(const Fixture &f) {
        BridgeFixture b;
        const auto plan = timed(f, 33, 0, 0.001);
        const auto handle = b.reserve(plan);
        for (unsigned index = 0; index < 33; ++index) {
            b.write(handle, plan, 32 - index);
            if (index == 7) {
                check(!ipcTryPush(b.channels->uploads, *b.packet), "upload ring exceeded");
            }
            if (index >= 7) {
                b.pump();
            }
        }
        b.post(transport::Finish{handle, b.sent, false});
        b.pump(6);
        b.waiting();
        b.core->servoTick();
        b.pump();
        b.receive();
        BridgeFixture::OrderedDisposition disposition;
        check(!ipcTryPop(b.channels->dispositions, disposition), "commit implied admission");
        b.core->serviceImmediate();
        b.pump();
        b.disposition(handle, Status::Ok, 0, 0);
        WindowEvent event;
        check(!ipcTryPop(b.channels->routes, event), "admission implied activation");
        for (unsigned i = 0; i < 35; ++i) {
            b.core->servoTick();
        }
        b.pump(70);
        b.acknowledge(handle);
        b.disposition(handle, Status::Activated, 1, 0);
        b.disposition(handle, Status::Retired, 2, 166);
        SharedLatestValueConsumer<WindowSnapshot> snapshots(b.channels->snapshots);
        WindowSnapshot snapshot;
        check(snapshots.consumeLatest(snapshot) && snapshot.phase == WindowPhase::Terminal, "blocked route obscured snapshot");
        b.exchange(transport::Leave{}, Status::Busy);
        for (unsigned i = 0; i < 166; ++i) {
            check(ipcTryPop(b.channels->routes, event) && event.window == 1, "missing route");
            if (i < 165 && i % 5 == 0) {
                check(std::get<ChunkAccepted>(event.effect).chunk == i / 5 + 1, "route sequence");
            }
            b.pump();
        }
        check(std::holds_alternative<WindowRest>(event.effect) && !ipcTryPop(b.channels->routes, event), "ordered rest");
        b.post(transport::Leave{});
        b.pump();
        b.waiting();
        b.core->serviceImmediate();
        b.pump();
        const auto leave = b.receive();
        check(leave.value.owner == WindowOwnership::Service && leave.through.routes == 166 && leave.through.dispositions == 3,
            "leave bypassed ordered effects");
    }

    void bridgeSelection(const Fixture &f) {
        const auto first = timed(f, 1, 1, 0.002);
        const auto next = timed(f, 1, 0, 0.002, 2);
        for (bool late : {false, true}) {
            BridgeFixture b;
            const auto a = b.reserve(first);
            b.write(a, first, 0);
            b.write(a, first, 1);
            b.pump();
            b.exchange(transport::Finish{a, b.sent, false});
            b.core->servoTick();
            const auto n = b.reserve(next);
            b.write(n, next, 0);
            b.pump();
            if (late) {
                // All bytes staged, but no Finish at the moving exit.
                for (unsigned i = 0; i < 3; ++i) {
                    b.core->servoTick();
                }
            }
            b.exchange(transport::Finish{n, b.sent, false});
            for (unsigned i = 0; i < 4; ++i) {
                b.core->servoTick();
            }
            b.pump(16);
            b.acknowledge(a);
            b.acknowledge(n);
            b.disposition(a, Status::Ok, 0, 0);
            b.disposition(a, Status::Activated, 1, 0);
            if (late) {
                b.disposition(a, Status::Retired, 2, 11);
                b.disposition(n, Status::Stale, 3, 11);
            } else {
                b.disposition(n, Status::Ok, 2, 2);
                b.disposition(a, Status::Retired, 3, 5);
                b.disposition(n, Status::Activated, 4, 5);
                b.disposition(n, Status::Retired, 5, 11);
            }
            WindowEvent event;
            for (unsigned i = 0; i < 11; ++i) {
                check(ipcTryPop(b.channels->routes, event), "selected effect missing");
                if (i == 3) {
                    const auto choice = std::get<WindowDecision>(event.effect).choice;
                    check(choice == (late ? WindowChoice::Alternative : WindowChoice::Successor), "wrong fork decision");
                }
            }
            check(std::get<WindowRest>(event.effect).supply == late, "wrong stationary boundary");
            b.noFence();
        }
    }

#ifdef __linux__
    enum class RestartRace { StopBefore, StopAfter, CoalescedRun, ObservedHold };

    void bridgeRestartRace(const Fixture &f, RestartRace race) {
        BridgeFixture b;
        const auto first = b.publish(timed(f, 1, 1, 0.001));
        b.core->servoTick();
        b.core->servoTick();
        b.pump(16);
        b.acknowledge(first);
        b.disposition(first, Status::Ok, 0, 0);
        b.disposition(first, Status::Activated, 1, 0);
        b.disposition(first, Status::Retired, 2, 11);

        auto plan = timed(f, 1, 0, 0.1, 2);
        plan->window->predecessor.reset();
        std::get<PlanChunk>(plan->items.front()).predecessorBranch = 2;
        auto request = reservation(plan);
        request.id = {1, 2, Entry::Restart, 1, 1};
        request.predecessor = 2;
        const auto handle = b.exchange(request).value.handle;
        b.write(handle, plan, 0);
        b.exchange(transport::Finish{handle, b.sent, false});
        b.core->serviceImmediate();
        b.pump();
        b.disposition(handle, Status::Ok, 3, 11);

        // Leave the route ring unread. Hold back the independent IPC
        // demand consumer across exactly one advancing tick for StopAfter.
        auto region = std::make_unique<IpcSharedRegion>();
        initializeIpcSharedRegion(*region, {}, 1, {RemoteRuntime::connection});
        RemoteRuntime timing;
        IpcExecutorBridge bridge(*region, timing, *b.core, b.bridge);
        SharedLatestValueProducer<ExecutorDemand> producer(region->demand);
        const bool after = race == RestartRace::StopAfter;
        const bool stop = after || race == RestartRace::StopBefore;
        producer.publish({2, 1, stop ? ExecutorDemandMode::Stop : ExecutorDemandMode::FeedHold});
        if (after) {
            b.core->servoTick();
            check(b.core->currentSnapshot().activeChunk == 3, "delayed Stop allowed restart entry");
        }
        if (race == RestartRace::ObservedHold) {
            bridge.service(true);
            b.core->servoTick();
            check(b.core->currentSnapshot().acknowledgedDemandGeneration == 2, "Hold consumed before Resume");
        }
        if (!stop) {
            producer.publish({3, 1, ExecutorDemandMode::Run});
        }
        bridge.service(true);
        for (unsigned i = 0; i < 4; ++i) {
            b.core->servoTick();
        }
        b.pump(16);
        b.acknowledge(handle);
        const auto snapshot = b.core->currentSnapshot();
        check(snapshot.demandAccepted && snapshot.acknowledgedDemandGeneration == (stop ? 2 : 3)
            && snapshot.demandedMode == (stop ? ExecutorDemandMode::Stop : ExecutorDemandMode::Run)
            && snapshot.state == BackendState::Held && !snapshot.activeChunk, "restart race stationary acknowledgement");
        if (after) {
            b.disposition(handle, Status::Activated, 4, 11);
            b.disposition(handle, Status::Retired, 5, 13);
        } else {
            b.disposition(handle, Status::Revoked, 4, 11);
        }
        WindowEvent event;
        unsigned routes = 0;
        while (ipcTryPop(b.channels->routes, event)) {
            check(event.window == (routes < 11 ? 1 : 2), "restart route identity");
            ++routes;
        }
        check(routes == (after ? 13 : 11), "only activated restart earns entry effects");
        if (stop) {
            b.fence(EpochResult::Stopped, 2);
        } else {
            b.noFence();
        }
    }
#endif

    void bridgePressure(const Fixture &f) {
        BridgeFixture b;
        const auto plan = timed(f, 1, 0, 0.001);
        const auto handle = b.reserve(plan);
        for (unsigned i = 0; i < 8; ++i) {
            b.post(reservation(plan));
            b.pump();
            check(ipcTryPush(b.channels->dispositions, {}), "fill disposition channel");
        }
        b.write(handle, plan, 0);
        b.post(transport::Finish{handle, b.sent, false});
        const auto commit = b.request;
        b.pump();
        b.core->servoTick();
        b.pump(10);
        b.acknowledge(handle);
        b.post(transport::Finish{handle, b.sent, false});
        b.pump(3);
        BridgeFixture::OrderedReply reply;
        for (unsigned i = 8; i > 0; --i) {
            check(ipcTryPop(b.channels->replies, reply) && reply.value.request == commit - i
                && reply.value.status == Status::Busy, "reply overwritten");
        }
        b.pump();
        check(ipcTryPop(b.channels->replies, reply) && reply.value.request == commit && reply.value.status == Status::Ok,
            "lost or repeated blocked publication");
        b.waiting();
        b.pump();
        b.receive(Status::Stale);

        // Reuse while the first generation's value dispositions are blocked.
        auto next = reservation(plan);
        ++next.id.window;
        const auto reused = b.exchange(next).value.handle;
        check(reused.slot == handle.slot && reused.generation == handle.generation + 1, "return tied to disposition drain");
        b.exchange(transport::Finish{reused, b.sent, true});
        b.acknowledge(reused);
        b.bridge.quiesce();
        check(!b.bridge.drained(), "pending disposition lost at close");
        BridgeFixture::OrderedDisposition record;
        for (unsigned i = 0; i < 8; ++i) {
            check(ipcTryPop(b.channels->dispositions, record) && !record.value.handle.generation, "disposition overwritten");
        }
        b.pump(5);
        b.disposition(handle, Status::Ok, 0, 0);
        b.disposition(handle, Status::Activated, 1, 0);
        b.disposition(handle, Status::Retired, 2, 6);
        check(b.bridge.drained() && !ipcTryPop(b.channels->dispositions, record), "duplicate disposition");
    }

    void bridgeFailureOrder(const Fixture &f) {
        using Scope = WindowFailureScope;
        using Result = WindowFailureStatus;
        BridgeFixture b;
        b.protect(0, {1, Scope::Epoch});
        b.failure(0, Result::Stale, 0);
        b.protect(8, {2, Scope::Epoch});
        b.failure(8, Result::Stale, 1, 2);
        b.protect(8, {1, Scope::Epoch});
        b.failure(8, Result::Stale, 2);

        const auto handle = b.publish(timed(f, 1, 1, 0.002));
        b.core->servoTick();
        b.core->servoTick();
        b.protect(11, {1, Scope::Moving, 1});
        b.core->serviceImmediate();
        b.pump();
        const auto stale = b.failure(11, Result::Stale, 3);
        check(stale.value.window == 1 && stale.through.routes == 7 && stale.through.dispositions == 2,
            "stale moving result must follow alternative selection");
        b.protect(12, {1, Scope::Restart, 1});
        b.core->servoTick();
        b.core->servoTick();
        b.pump(12);
        const auto latch = b.failure(12, Result::Latched, 4);
        const auto rest = b.failure(12, Result::AtRest, 5);
        check(latch.through.routes == 7 && latch.through.dispositions == 2 && rest.through.routes == 11
            && rest.through.dispositions == 3 && rest.value.window == 1 && rest.value.branch == 2, "selected failure boundaries");
        b.acknowledge(handle);
        const auto fence = b.fence(EpochResult::PlanningFailed, 1);
        check(fence.value.failureRequest == 12 && fence.through.failures == 6 && fence.through.routes == 11
            && fence.through.dispositions == 3, "failed rest lost prior transport rejections or effects");
        b.post(transport::Leave{});
        b.pump();
        b.core->serviceImmediate();
        b.pump();
        check(b.receive().through.failures == 6, "handoff omitted failure replies");
    }

    void bridgeInitialFailure(const Fixture &f) {
        using Scope = WindowFailureScope;
        using Result = WindowFailureStatus;
        BridgeFixture b;
        b.protect(1, {1, Scope::Epoch, 42});
        b.failure(1, Result::Stale, 0);
        for (unsigned i = 0; i < 8; ++i) {
            check(ipcTryPush(b.channels->replies, {}), "block ordinary replies");
        }
        b.post(transport::Enter{});
        b.pump();
        b.protect(2, {1, Scope::Initial});
        b.core->serviceImmediate();
        b.pump(2);
        b.failure(2, Result::Latched, 1);
        const auto rest = b.failure(2, Result::AtRest, 2);
        check(!rest.value.window && !rest.through.routes && !rest.through.dispositions, "initial failure credited motion");
        BridgeFixture::OrderedReply reply;
        for (unsigned i = 0; i < 8; ++i) {
            check(ipcTryPop(b.channels->replies, reply) && !reply.value.request, "ordinary reply overwritten");
        }
        b.pump();
        b.receive(Status::Stale);
        b.exchange(reservation(timed(f, 1, 0, 0.001)), Status::Stale);
    }

    void bridgeFailurePressure(const Fixture &f) {
        using Result = WindowFailureStatus;
        BridgeFixture b;
        const auto handle = b.publish(timed(f, 32, 1, 0.001));
        for (unsigned i = 0; i < 8; ++i) {
            check(ipcTryPush(b.channels->dispositions, {}), "block dispositions");
        }
        for (unsigned i = 0; i < 16; ++i) {
            b.core->servoTick();
        }
        b.pump(70);
        b.protect(9, {1, WindowFailureScope::Moving, 1});
        for (unsigned i = 0; i < 20; ++i) {
            b.core->servoTick();
        }
        b.pump(3);
        b.acknowledge(handle);
        const auto fence = b.fence(EpochResult::PlanningFailed, 1);
        check(fence.value.failureRequest == 9 && fence.through.routes == 166 && fence.through.dispositions == 3
            && fence.through.failures == 2, "fence sampled forwarded counts under pressure");
        const auto latch = b.failure(9, Result::Latched, 0);
        const auto rest = b.failure(9, Result::AtRest, 1);
        check(latch.through.routes == 82 && latch.through.dispositions == 2 && rest.through.routes == 166
            && rest.through.dispositions == 3 && rest.value.branch == 33 && b.core->outputState().safeOutputsRequired,
            "failure used forwarded counts or failed to complete under pressure");
    }

    void bridgeFailureInterruption(const Fixture &f) {
        using Scope = WindowFailureScope;
        using Result = WindowFailureStatus;
        for (bool latched : {false, true}) {
            BridgeFixture b;
            const auto h = b.publish(timed(f, 3, 1, 0.001));
            b.core->servoTick();
            b.protect(3, {1, Scope::Epoch});
            if (latched) {
                b.core->serviceImmediate();
            }
            b.bridge.quiesce();
            check(!b.bridge.drained(), "lost outstanding failure at quiescence");
            b.pump(5);
            if (latched) {
                b.failure(3, Result::Latched, 0);
            }
            const auto interrupted = b.failure(3, Result::Interrupted, latched ? 1 : 0);
            check(interrupted.through.dispositions == 3 && interrupted.through.routes == 7 && !b.bridge.drained(),
                "teardown skipped the final route effect");
            b.pump();
            check(b.bridge.drained(), "missing teardown retirement");
            b.acknowledge(h);
        }

        BridgeFixture b;
        const auto h = b.publish(timed(f, 3, 1, 0.001));
        b.core->servoTick();
        const auto next = timed(f, 9, 0, 0.001, 4);
        const auto n = b.reserve(next);
        b.write(n, next, 0);
        b.pump();
        for (unsigned i = 1; i < 9; ++i) {
            b.write(n, next, i);
        }
        b.post(transport::Finish{n, b.sent, false});
        for (unsigned id = 1; id <= 2; ++id) {
            b.protect(id, {1, Scope::Moving, 77});
            b.core->serviceImmediate();
            b.pump();
        }
        b.protect(3, {1, Scope::Epoch});
        b.core->serviceImmediate();
        b.pump(2);
        b.waiting();
        b.pump();
        b.receive(Status::Stale);
        b.exchange(transport::Finish{n, b.sent, true});
        b.acknowledge(n);
        demand(*b.core, 2, ExecutorDemandMode::Stop);
        for (unsigned i = 0; i < 8; ++i) {
            b.core->servoTick();
        }
        b.pump(12);
        b.acknowledge(h);
        const auto stopped = b.fence(EpochResult::Stopped, 2);
        check(stopped.through.failures == 4 && stopped.through.dispositions == 3 && stopped.through.serviceEvents
            && !stopped.value.failureRequest, "Stop omitted blocked Interrupted or service acknowledgement");
        b.exchange(transport::Leave{}, Status::Busy);
        b.failure(1, Result::Stale, 0);
        b.failure(2, Result::Stale, 1);
        b.pump(4);
        b.failure(3, Result::Latched, 2);
        b.failure(3, Result::Interrupted, 3);
        BridgeFixture::Failure extra;
        check(!ipcTryPop(b.channels->failureReplies, extra), "duplicate failure reply");
        b.noFence();
    }

    void bridgeMixedDelivery(const Fixture &f) {
        BridgeFixture b(false);
        check(b.core->tryPublish(test::serviceProbe(1, 1, 0)) == PublishResult::Published, "probe before handoff");
        for (unsigned i = 0; i < 3; ++i) {
            b.core->servoTick();
        }
        auto enter = [&](Status expected) {
            b.post(transport::Enter{});
            b.pump();
            b.core->serviceImmediate();
            b.pump();

            return b.receive(expected).through.serviceEvents;
        };
        const auto unread = enter(Status::Busy);
        ExecutionEvent event;
        unsigned count = 0;
        while (b.core->tryTakeEvent(event)) {
            ++count;
        }
        check(count && unread == count && enter(Status::Ok) == count, "handoff missed service effects");

        const auto plan = timed(f, 1, 0, 0.002, 2);
        plan->window->predecessor.reset();
        const auto handle = b.publish(plan);
        b.core->servoTick();
        b.protect(1, {1, WindowFailureScope::Epoch});
        b.core->servoTick();
        b.pump(8);
        b.acknowledge(handle);
        const auto latch = b.failure(1, WindowFailureStatus::Latched, 0);
        const auto rest = b.failure(1, WindowFailureStatus::AtRest, 1);
        check(latch.through.serviceEvents == count && latch.through.dispositions == 2 && rest.through.serviceEvents == count
            && rest.through.dispositions == 3, "failure omitted earlier service or window effects");
        for (unsigned i = 0; i < 3; ++i) {
            BridgeFixture::OrderedDisposition disposition;
            check(ipcTryPop(b.channels->dispositions, disposition) && disposition.value.handle == handle
                && disposition.through.dispositions == i && disposition.through.serviceEvents == count
                && disposition.through.failures == (i == 2 ? 1 : 0), "disposition crossed latch or depends on later rest");
        }
        const auto fence = b.fence(EpochResult::PlanningFailed, 1);
        check(fence.through.serviceEvents == count && fence.through.routes == 6 && fence.through.dispositions == 3
            && fence.through.failures == 2, "mixed epoch fence omitted prior effects");
    }

    void bridgeServiceFence(const Fixture &) {
        BridgeFixture b(false);
        check(b.core->tryPublish(test::serviceProbe(1, 2)) == PublishResult::Published, "probe before fence");
        for (unsigned i = 0; i < 3; ++i) {
            b.core->servoTick();
        }
        ExecutionEvent pending;
        check(b.core->tryTakeEvent(pending), "hold one service event outside core");
        demand(*b.core, 2, ExecutorDemandMode::Stop);
        for (unsigned i = 0; i < 100; ++i) {
            b.core->servoTick();
        }
        b.pump();
        const auto stopped = b.fence(EpochResult::Stopped, 2);
        check(stopped.value.partial.chunk == 2 && stopped.value.partial.polynomial == 0
            && !stopped.through.routes && !stopped.through.dispositions && !stopped.through.failures, "service partial cursor");
        unsigned count = 1;
        while (b.core->tryTakeEvent(pending)) {
            ++count;
        }
        check(count > 1 && stopped.through.serviceEvents == count, "fence omitted held or unread service events");
        b.exchange(transport::Registration{2}, Status::Busy);
        b.post(transport::Registration{1}, 2);
        b.pump();
        b.receive(Status::Stale);
        b.post(transport::Registration{2}, 2);
        b.pump();
        b.receive();
        demand(*b.core, 3, ExecutorDemandMode::Run, 2);
        demand(*b.core, 4, ExecutorDemandMode::Idle, 2);
        b.core->serviceImmediate();
        b.pump(3);
        const auto completed = b.fence(EpochResult::Completed, 4, 2);
        check(completed.through.serviceEvents == count && !completed.value.partial.chunk, "new epoch reset delivery or inherited partial");
        b.noFence();
    }

    void bridgeFencePressure() {
        BridgeFixture b(false);
        check(ipcTryPush(b.channels->fences, {}), "occupy fence ring");
        demand(*b.core, 2, ExecutorDemandMode::Idle);
        b.core->serviceImmediate();
        b.pump(2);
        b.post(transport::Registration{2}, 2);
        b.pump();
        b.receive(Status::Busy);
        b.protect(4, {1, WindowFailureScope::Epoch});
        b.failure(4, WindowFailureStatus::Stale, 0);
        b.core->latchEmergencyStop();
        b.bridge.quiesce();
        b.pump();
        check(!b.bridge.drained() && b.core->outputState().safeOutputsRequired, "blocked fence lost or protection delayed");
        BridgeFixture::Fence occupied;
        check(ipcTryPop(b.channels->fences, occupied) && !occupied.value.session, "overwrote blocked fence");
        b.pump(3);
        const auto completed = b.fence(EpochResult::Completed, 2);
        check(!completed.through.serviceEvents && !completed.through.failures && b.bridge.drained(), "post-seal observations changed fence");
        b.noFence();

        BridgeFixture fault;
        fault.core->reportHostFault(42);
        fault.bridge.quiesce();
        check(!fault.bridge.drained(), "unacquired core fence lost on close");
        fault.pump();
        check(fault.fence(EpochResult::Faulted, 1).through.serviceEvents == 1 && fault.bridge.drained(), "direct fault missing at seal");
        fault.noFence();
    }

    void bridgeProtection(const Fixture &f) {
        const auto plan = timed(f, 2, 0, 0.001);
        BridgeFixture b;
        b.post(reservation(plan), 1, 18);
        b.pump();
        b.receive(Status::Stale);
        auto bad = reservation(plan);
        bad.id.epoch = 2;
        b.exchange(bad, Status::Stale);
        const auto handle = b.reserve(plan);
        check(ipcTryPush(b.channels->requests, {17, b.request, 1, 0, 0, transport::Finish{handle, 0, true}}), "replayed request");
        b.pump();
        b.receive(Status::Stale);
        b.write(handle, plan, 0);
        b.write(handle, plan, 1);
        b.post(transport::Finish{handle, b.sent, false});
        b.pump();
        b.waiting();
        demand(*b.core, 2, ExecutorDemandMode::Stop);
        b.core->servoTick();
        b.pump();
        const auto stopped = b.fence(EpochResult::Stopped, 2);
        check(!stopped.through.routes && !stopped.through.dispositions && stopped.through.serviceEvents == 1,
            "pending transfer delayed protection or earned execution credit");
        b.receive(Status::Stale);
        b.exchange(transport::Finish{handle, b.sent, true});
        b.acknowledge(handle);
        b.exchange(reservation(plan), Status::Stale);
        BridgeFixture::OrderedDisposition record;
        check(!ipcTryPop(b.channels->dispositions, record), "private cancellation generated execution evidence");

        for (bool submitted : {false, true}) {
            BridgeFixture interrupted;
            const auto h = interrupted.reserve(plan);
            interrupted.write(h, plan, 0);
            interrupted.write(h, plan, 1);
            interrupted.post(transport::Finish{h, interrupted.sent, false});
            interrupted.pump();
            if (submitted) {
                interrupted.pump();
                interrupted.receive();
            }
            interrupted.bridge.closeWriter();
            check(interrupted.channels->returns.acquire(17, h) == !submitted, "writer released submitted storage");
            interrupted.bridge.quiesce();
            interrupted.pump(3);
            if (submitted) {
                interrupted.acknowledge(h);
                interrupted.disposition(h, Status::Revoked, 0, 0);
            }
            interrupted.waiting();
            check(interrupted.bridge.drained() && !ipcTryPop(interrupted.channels->dispositions, record), "interrupted teardown");
        }
    }

    struct PeerFixture {
        transport::Returns returns;
        Pool pool{17, 0.001};
        std::unique_ptr<transport::Upload> upload = std::make_unique<transport::Upload>();
        transport::Sequence consumed = 0;

        explicit PeerFixture(TrajectoryLimits limits = {}) {
            check(pool.bindPeer(returns, limits) == Status::Ok, "bind peer writer");
        }

        Status write(Pool::Handle handle, unsigned index, const PlanChunk &chunk) {
            upload->handle = handle;
            upload->index = index;
            upload->chunk = chunk;
            ++consumed;

            return pool.stagePeer(*upload);
        }

        Pool::Handle stage(const Plan &plan) {
            const auto handle = pool.reservePeer(reservation(plan)).value();
            for (unsigned i = size(plan); i > 0; --i) {
                const auto index = i - 1;
                const auto &chunk = index < plan->items.size() ? std::get<PlanChunk>(plan->items[index])
                    : plan->window->alternative->chunks[index - plan->items.size()];
                check(write(handle, index, chunk) == Status::Ok, "peer indexed staging");
            }

            return handle;
        }

        Status finish(Pool::Handle handle, bool cancel = false) {
            return pool.finishPeer({handle, consumed, cancel}, consumed);
        }

        void acknowledge(Pool::Handle handle) {
            check(pool.returned(handle) && returns.release(17, handle) && returns.acquire(17, handle), "mirror peer return");
        }

        void reply(Pool::Handle handle, Status status) {
            Pool::Disposition result;
            check(pool.pollPeer(result) && result.handle == handle && result.status == status, "peer disposition");
        }
    };

    // All durations in these routes are integer multiples of 2^-17 s.
    // A millisecond covers 131 whole units. For any nonempty intersection
    // slide the left edge to the first touched polynomial's right endpoint.
    constexpr double unit = 0x1p-17;
    using Route = std::vector<const PlanChunk *>;

    Pool::Work referenceWork(const Route &route, bool prefix = false, bool suffix = false) {
        struct Interval {
            unsigned start;
            unsigned end;
            unsigned markers;
            bool transition;
        };
        std::vector<Interval> path;
        Pool::Work peak;
        unsigned time = 0;
        const auto add = [&](const AxisPolynomialSpan &span, unsigned markers, bool transition) {
            const auto length = static_cast<unsigned>(span.duration / unit);
            check(length && length * unit == span.duration, "exact reference time grid");
            path.push_back({time, time + length, markers, transition});
            time += length;
        };
        const auto evaluate = [&] {
            for (const auto &edge : path) {
                const unsigned start = prefix ? 0 : suffix ? time - std::min(time, 131u) : edge.end;
                Pool::Work work;
                for (const auto &interval : path) {
                    if (interval.start <= start + 131 && start <= interval.end) {
                        ++work.intervals;
                        work.transitions += interval.transition;
                        work.markers += interval.markers;
                    }
                }
                peak.intervals = std::max(peak.intervals, work.intervals);
                peak.transitions = std::max(peak.transitions, work.transitions);
                peak.markers = std::max(peak.markers, work.markers);
                if (prefix || suffix) {
                    break;
                }
            }
        };

        for (const auto *chunk : route) {
            for (unsigned i = 0; i < chunk->normalMotion.size; ++i) {
                add(chunk->normalMotion[i], std::ranges::count(chunk->markers, i, &ExecutionMarker::span),
                    i + 1 == chunk->normalMotion.size);
            }
        }
        evaluate();

        return peak;
    }

    Route route(const Plan &plan, bool alternative = true) {
        Route chunks;
        for (const auto &item : plan->items) {
            chunks.push_back(&std::get<PlanChunk>(item));
        }
        if (alternative && plan->window->alternative) {
            for (const auto &chunk : plan->window->alternative->chunks) {
                chunks.push_back(&chunk);
            }
        }

        return chunks;
    }

    void covers(Pool::Work bound, Pool::Work actual) {
        check(bound.intervals >= actual.intervals && bound.transitions >= actual.transitions
            && bound.markers >= actual.markers && !actual.outputs, "descriptor undercounts exact closed interval");
    }

    void traversalLimits(const Fixture &f) {
        check(Pool::Work{64, 8, 256, 32}.fits(), "abstract exact work");
        const auto verify = [&](const Plan &plan, bool fits) {
            check(referenceWork(route(plan)).fits() == fits, "reference traversal boundary");
            Pool pool(17, 0.001);
            PeerFixture peer;
            const auto expected = fits ? Status::Ok : Status::WorkCapacity;
            const auto h = submit(pool, plan, f.planner, expected);
            const auto remote = peer.stage(plan);
            check(peer.finish(remote) == expected, "peer traversal boundary");
            if (!fits) {
                check(pool.cancel(h) == Status::Ok && peer.finish(remote, true) == Status::Ok, "cancel excess");
                return;
            }
            for (auto *writer : {&pool, &peer.pool}) {
                check(writer->admit(boundary(plan)) == Status::Ok, "reference admission");
                const auto &d = *writer->readyDescriptor();
                covers(d.prefix, referenceWork(route(plan), true));
                covers(d.normalSuffix, referenceWork(route(plan, false), false, true));
                check(writer->revoke(d.handle), "reference release");
            }
        };
        for (unsigned extra : {0u, 1u}) {
            verify(timed(f, 4, 4 + extra, unit), !extra);
            auto markers = timed(f, 1, 1, unit);
            constantMotion(markers, {unit}, 254 + extra, 1);
            verify(markers, !extra);
            auto dense = timed(f, 1, 0, unit);
            constantMotion(dense, std::vector<double>(64 + extra, unit), 0, 0);
            verify(dense, !extra);

            // Exercise eviction before and after an interior burst.
            std::vector<double> durations(80, 256 * unit);
            durations.insert(durations.end(), 62 + extra, unit);
            durations.insert(durations.end(), 70, 256 * unit);
            auto rolling = timed(f, 1, 0, unit);
            constantMotion(rolling, durations, 1, 1);
            verify(rolling, !extra);
        }

        for (const auto duration : {std::nextafter(0.001, 0.0), 0.001, std::nextafter(0.001, 1.0)}) {
            auto core = executor();
            const auto plan = timed(f, 2, 0, duration);
            submit(*core->windowPool(), plan, f.planner);
            core->servoTick();
            const auto &s = core->currentSnapshot();
            check(s.activeChunk == (duration > 0.001 ? 1 : 2) && (duration != 0.001 || s.spanProgress == 0)
                && (duration >= 0.001 || s.spanProgress > 0), "endpoint or residual timing");
        }
    }

    enum class Seam { Fit, Intervals, Transitions, Markers, Snapshot };

    std::pair<Plan, Plan> denseSeam(const Fixture &f, Seam scenario) {
        auto first = timed(f, 1, 1, 144 * unit);
        auto &chunk = std::get<PlanChunk>(first->items.front());
        chunk.markers[0].parameter = first->activations[0].parameter = 1;
        setDuration(first->window->alternative->chunks[0].normalMotion[0], unit);
        const unsigned normal = scenario == Seam::Transitions || scenario == Seam::Snapshot ? 7 : 6;
        auto next = timed(f, normal, 1, unit, 2);
        constantMotion(next, std::vector<double>(63 - normal + (scenario == Seam::Intervals), unit),
            254 - 2 * normal + (scenario == Seam::Markers), 0);

        return {first, next};
    }

    void checkSelectedMarker(const ExecutionMarkerReached &actual, const PlanChunk &chunk, const ExecutionMarker &marker) {
        check(actual.epoch == chunk.epoch && actual.chunk == chunk.id && actual.marker == marker.id
            && actual.span == chunk.normalMotion[marker.span].id && actual.parameter == marker.parameter, "selected marker identity");
    }

    void checkSelectedRetirement(const WindowDecision &decision, const ChunkRetired &retired, const PlanChunk &chunk, WindowChoice choice) {
        check(decision.choice == choice && decision.branch == chunk.branch && decision.successor == (choice == WindowChoice::Successor ? 2 : 0)
            && retired.epoch == chunk.epoch && retired.chunk == chunk.id, "ordered choice and retirement");
    }

    void checkSeam(const Plan &first, const Plan &next, const std::vector<WindowEvent> &events, const WindowSnapshot &snapshot, bool accepted) {
        auto selected = route(first, !accepted);
        if (accepted) {
            const auto successor = route(next);
            selected.insert(selected.end(), successor.begin(), successor.end());
        }
        unsigned index = 0;
        for (const auto *chunk : selected) {
            check(std::get<ChunkAccepted>(events.at(index++).effect).chunk == chunk->id, "ordered chunk entry");
            for (const auto &marker : chunk->markers) {
                const auto &actual = std::get<ExecutionMarkerReached>(events.at(index++).effect);
                checkSelectedMarker(actual, *chunk, marker);
            }
            const auto &decision = std::get<WindowDecision>(events.at(index++).effect);
            const auto choice = chunk == selected.back() ? WindowChoice::Complete
                : chunk == selected.front() && accepted ? WindowChoice::Successor
                : chunk == selected[selected.size() - 2] ? WindowChoice::Alternative : WindowChoice::Internal;
            checkSelectedRetirement(decision, std::get<ChunkRetired>(events.at(index++).effect), *chunk, choice);
        }
        const auto &rest = std::get<WindowRest>(events.at(index++).effect);
        check(index == events.size() && index == (accepted ? 281 : 11) && rest.supply && stationaryAtOrigin(rest.commanded)
            && snapshot.phase == WindowPhase::SupplyHeld && snapshot.window == (accepted ? 2 : 1)
            && snapshot.execution.state == BackendState::Held && !snapshot.execution.faultCode
            && snapshot.execution.lastBranch == selected.back()->branch && stationaryAtOrigin(snapshot.execution.commanded), "one stationary supply rest");
    }

    void traversalSeam(const Fixture &f, Seam scenario) {
        const auto [first, next] = denseSeam(f, scenario);
        const bool fit = scenario == Seam::Fit;
        auto combined = route(first, false);
        const auto successor = route(next);
        combined.insert(combined.end(), successor.begin(), successor.end());
        const auto peak = referenceWork(combined);
        check(referenceWork(route(first)).fits() && referenceWork(successor).fits()
            && peak.intervals == 64 + (scenario == Seam::Intervals) && peak.transitions == 8 + (scenario == Seam::Transitions)
            && peak.markers == 256 + (scenario == Seam::Markers), "individually valid seam boundary");

        auto core = executor();
        auto &pool = *core->windowPool();
        const auto a = submit(pool, first, f.planner);
        core->servoTick();
        const auto n = submit(pool, next, f.planner);
        core->servoTick();
        check(pool.returned(a) && pool.returned(n), "local seam returns");
        checkSeam(first, next, effects(*core), observe(*core), fit);
        reply(pool, a, Status::Ok, first);
        reply(pool, a, Status::Activated, first);
        reply(pool, n, fit ? Status::Ok : Status::WorkCapacity, next);
        reply(pool, a, Status::Retired, first);
        if (fit) {
            reply(pool, n, Status::Activated, next);
            reply(pool, n, Status::Retired, next);
        }

        ProxyFixture peer;
        const auto initial = peer.upload(first);
        peer.reply();
        peer.core->servoTick();
        peer.pump(3);
        check(peer.take<Proxy::Disposition>().value.status == Status::Ok
            && peer.take<Proxy::Disposition>().value.status == Status::Activated, "peer initial activation");
        std::vector<WindowEvent> events{peer.take<WindowEvent>()};
        const auto moving = peer.upload(next);
        peer.reply();
        peer.core->servoTick();
        peer.pump(300);
        check(peer.take<Proxy::Disposition>().value.status == (fit ? Status::Ok : Status::WorkCapacity), "peer seam admission");
        for (unsigned i = 0; i < 4; ++i) {
            events.push_back(peer.take<WindowEvent>());
        }
        if (fit) {
            check(peer.take<Proxy::Disposition>().value.status == Status::Retired, "peer predecessor retirement");
            check(peer.take<Proxy::Disposition>().value.status == Status::Activated, "peer moving activation");
        }
        while (!std::holds_alternative<WindowRest>(events.back().effect)) {
            peer.pump();
            events.push_back(peer.take<WindowEvent>());
        }
        check(peer.take<Proxy::Disposition>().value.status == Status::Retired, "peer final retirement");
        WindowSnapshot snapshot;
        check(peer.proxy.returned(initial) && peer.proxy.returned(moving) && peer.proxy.snapshot(snapshot), "peer returns and snapshot");
        checkSeam(first, next, events, snapshot, fit);
    }

    void traversalPreflight(bool whole) {
        TrajectoryLimits limits;
        if (whole) {
            limits.lookaheadDuration = std::numeric_limits<double>::infinity();
        }
        TrajectoryPlanner planner(limits, 8);
        Coordinator owner(planner, {.referencePeriod = 100});
        PreparedCommandId id = 0;
        for (unsigned i = 1; i <= 8; ++i) {
            check(owner.append(stationLine(i, id, 40)).value(), "marker traversal input");
        }
        check(owner.end({1, 9, 1}).has_value() && owner.solve() == Outcome::Pending, "private traversal solve");
        auto result = collectResult(owner);
        const auto &stats = planner.diagnostics().windows;
        check(!owner.candidate() && stats.capacityRejections == 1, "traversal excess withheld");
        if (whole) {
            check(!result && result.error().message.contains("per-tick marker capacity exceeded")
                && result.error().message.contains("allowed=256") && !stats.capacityRetries, "whole traversal diagnostic");
            return;
        }

        for (unsigned retry = 0; retry < 5 && result == Outcome::Waiting; ++retry) {
            check(owner.solve() == Outcome::Pending, "earlier traversal solve");
            result = collectResult(owner);
        }
        check(result == Outcome::Candidate && stats.capacityRetries > 0 && stats.capacityRetries <= 5, "bounded traversal repartition");
        const auto plan = owner.candidate();
        const auto &packet = std::get<PlanChunk>(plan->items.front());
        check(plan->window->alternative && plan->window->id > 1 && packet.id > 1 && packet.normalMotion[0].id > 1
            && packet.markers[0].id > id && plan->window->normalExit.velocity.length() > 0, "fresh moving traversal retry");
    }

    // Eight completions with one more chunk entered. The last touch
    // leaves a full array to scan during snapshot publication.
    std::pair<Plan, Plan> snapshotSeam(const Fixture &f) {
        auto [first, next] = denseSeam(f, Seam::Snapshot);
        auto &stop = *next->window->alternative;
        auto &chunk = stop.chunks.front();
        chunk.markers[1].parameter = stop.activations[1].parameter = 0;
        setDuration(chunk.normalMotion[0], 256 * unit);
        for (unsigned i = 1; i < MAX_NORMAL_SPANS_PER_CHUNK; ++i) {
            auto span = chunk.normalMotion[0];
            span.id = 3000 + i;
            check(chunk.normalMotion.push(span), "full normal array");
        }

        return {first, next};
    }

    // Time only the core call. Keep publication, verification and draining
    // outside the sample and all clocks outside production code.
    void traversalTiming(const Fixture &f, unsigned repetitions) {
        if (repetitions > 1) {
            std::cout << "case,samples,median_ns,max_ns\n";
        }
        for (std::string_view name : {"seam", "snapshot", "resume", "stop", "moving-stop", "emergency"}) {
            const auto [first, next] = name == "snapshot" ? snapshotSeam(f)
                : name == "moving-stop" ? std::pair{f.first, f.second} : denseSeam(f, Seam::Fit);
            std::vector<long long> samples;
            for (unsigned iteration = 0; iteration < repetitions; ++iteration) {
                auto core = executor();
                auto &pool = *core->windowPool();
                const auto a = submit(pool, first, f.planner);
                core->servoTick();
                const auto n = submit(pool, next, f.planner);
                if (name == "resume") {
                    demand(*core, 2, ExecutorDemandMode::FeedHold);
                    core->servoTick();
                    check(core->currentSnapshot().state == BackendState::Held, "held before dense seam");
                    demand(*core, 3, ExecutorDemandMode::Run);
                } else if (name == "moving-stop") {
                    for (unsigned i = 0; i < 500; ++i) {
                        core->servoTick();
                    }
                    check(pool.ready() == n && core->currentSnapshot().commanded.velocity.length() > 0, "moving before Stop");
                    demand(*core, 2, ExecutorDemandMode::Stop);
                } else if (name == "stop" || name == "emergency") {
                    core->serviceImmediate();
                    check(pool.ready() == n, "ready before cancellation");
                    demand(*core, 2, ExecutorDemandMode::Stop);
                }
                for (unsigned i = 1; i <= Core::CONTROL_CAPACITY; ++i) {
                    check(core->trySubmit(FaultResetRequest{i}) == SubmitResult::Submitted, "timed ingress batch");
                }

                const auto start = std::chrono::steady_clock::now();
                if (name == "emergency") {
                    core->latchEmergencyStop();
                } else {
                    core->servoTick();
                }
                const auto elapsed = std::chrono::steady_clock::now() - start;
                samples.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count());

                if (name == "snapshot") {
                    const auto s = observe(*core);
                    const auto events = effects(*core);
                    check(pool.returned(a) && !pool.returned(n) && s.phase == WindowPhase::Alternative
                        && s.execution.activeChunk == 10 && s.execution.spanProgress > 0 && s.execution.spanProgress < 1
                        && s.execution.activeNormalMotionRemainingSeconds > 255 * 256 * unit && events.size() == 281
                        && std::ranges::count_if(events, [](const auto &e) {
                            return std::holds_alternative<ExecutionMarkerReached>(e.effect);
                        }) == 256, "64 touches through active alternative");
                    core->latchEmergencyStop();
                } else if (name == "moving-stop") {
                    check(core->currentSnapshot().state == BackendState::Holding && pool.returned(n), "moving Stop convergence");
                    for (unsigned i = 0; i < 500 && !pool.returned(a); ++i) {
                        core->servoTick();
                    }
                } else if (name == "seam" || name == "resume") {
                    checkSeam(first, next, effects(*core), observe(*core), true);
                } else {
                    check(effects(*core).size() == 1 && core->outputState().safeOutputsRequired, "timed cancellation");
                }
                check(pool.returned(a) && pool.returned(n), "timed returns");
                ExecutionEvent event;
                unsigned replies = 0;
                while (core->tryTakeEvent(event)) {
                    if (const auto *reply = std::get_if<RequestCompleted>(&event)) {
                        check(reply->request == ++replies && !reply->succeeded, "timed control reply");
                    }
                }
                check(replies == Core::CONTROL_CAPACITY, "timed control count");
            }
            if (repetitions == 1) {
                continue;
            }
            std::ranges::sort(samples);
            std::cout << std::format("{},{},{},{}\n", name, samples.size(), samples[samples.size() / 2], samples.back());
        }
    }

    void peerEquivalent(const Fixture &f, const Plan &plan) {
        PeerFixture peer;
        Pool local(17, 0.001);
        const auto h = peer.stage(plan);
        check(peer.finish(h) == Status::Ok && submit(local, plan, f.planner) == h, "equivalent publication");
        const auto b = boundary(plan);
        auto blocked = b;
        blocked.occupied = Pool::ROUTE_EVENTS;
        check(peer.pool.admit(blocked) == Status::EventPressure && !peer.pool.returned(h), "peer event backpressure");
        check(peer.pool.admit(b) == Status::Ok && local.admit(b) == Status::Ok, "equivalent admission");
        const auto &a = *peer.pool.readyDescriptor();
        const auto &d = *local.readyDescriptor();
        const auto range = [](Pool::Range x, Pool::Range y) {
            return x.chunks == y.chunks && x.markers == y.markers && x.duration == y.duration;
        };
        const auto work = [](Pool::Work x, Pool::Work y) {
            return x.intervals == y.intervals && x.markers == y.markers && x.transitions == y.transitions && x.outputs == y.outputs;
        };
        const auto state = [](const MotionState &x, const MotionState &y) {
            return (x.position - y.position).length() == 0 && (x.velocity - y.velocity).length() == 0
                && (x.acceleration - y.acceleration).length() == 0;
        };
        check(a.handle == d.handle && a.id == d.id && range(a.normal, d.normal) && range(a.alternative, d.alternative)
            && state(a.entry, d.entry) && state(a.normalExit, d.normalExit) && state(a.rest, d.rest)
            && a.predecessor == d.predecessor && a.normalBranch == d.normalBranch
            && work(a.prefix, d.prefix) && work(a.normalSuffix, d.normalSuffix), "identical executable descriptors");
        check(local.revoke(h) && peer.pool.revoke(h), "revoke both descriptors");
        peer.acknowledge(h);
        peer.reply(h, Status::Ok);
        check(peer.pool.hasTickets(), "peer ticket through final disposition");
        peer.reply(h, Status::Revoked);
        check(!peer.pool.hasTickets(), "release peer ticket");
    }

    Plan dividedPackets(const Fixture &f, unsigned count, unsigned markers, unsigned normal = 0) {
        auto plan = packets(f, count, markers);
        auto &stop = plan->window->alternative.emplace();
        if (!normal) {
            normal = count / 2;
        }
        const unsigned first = markers * normal / count;
        for (unsigned i = normal; i < count; ++i) {
            stop.chunks.push_back(std::get<PlanChunk>(plan->items[i]));
        }
        for (unsigned i = first; i < markers; ++i) {
            auto activation = plan->activations[i];
            activation.input -= first;
            activation.chunk -= normal;
            stop.activations.push_back(activation);
            stop.geometry.commands.emplace_back();
        }
        if (plan->window->alternative) {
            plan->window->alternative->completesThrough.resize(count - normal);
        }
        plan->completesThrough.resize(normal);
        plan->items.resize(normal);
        plan->inputs.erase(plan->inputs.begin() + first, plan->inputs.end());
        plan->activations.resize(first);

        return plan;
    }

    // Fill before draining. Keep the last batch queued across Finish so
    // the peer must join the two rings even after several wraps.
    void streamedWindows(const Fixture &f, unsigned repetitions) {
        using Clock = std::chrono::steady_clock;
        if (repetitions > 1) {
            std::cout << "normal,alternative,markers,peak_queued,busy,upload_passes,finish_passes,copy_bytes,samples,median_ns,max_ns\n";
        }
        for (unsigned count : {1u, 8u, 9u, 33u, 40u}) {
            const auto markers = count == 40 ? 4096 : count == 33 ? 2100 : count * 2;
            const auto plan = count == 40 ? dividedPackets(f, count, markers) : packets(f, count, markers);
            const auto chunks = route(plan);
            std::vector<long long> samples;
            for (unsigned trial = 0; trial < repetitions; ++trial) {
                ProxyFixture b;
                auto &proxy = b.proxy;
                auto &wire = b.channels->uploads;
                unsigned busy = 0;
                unsigned peak = 0;
                unsigned passes = 0;
                const auto start = Clock::now();
                const auto handle = b.reserve(plan);
                for (unsigned i = 0; i < count; ++i) {
                    if (i && i % 8 == 0) {
                        check(proxy.stage(handle, i) == Status::Busy && ipcPending(wire) == 8, "full upload lost retry");
                        ++busy;
                        b.pump(8);
                        passes += 8;
                    }
                    check(proxy.stage(handle, i) == Status::Ok, "streamed packet");
                    peak = std::max(peak, static_cast<unsigned>(ipcPending(wire)));
                }
                check(proxy.finish(handle, false) == Status::Ok, "streamed Finish");
                const auto remaining = count - passes;
                for (unsigned i = 1; i < remaining; ++i) {
                    b.pump();
                    check(ipcPending(wire) == remaining - i && !ipcPending(b.channels->replies), "Finish overtook queued packet");
                }
                b.pump();
                check(b.reply().handle == handle, "streamed reply identity");
                samples.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count());
                check(!ipcPending(wire) && wire.tail == count % 9 && peak == std::min(count, 8u)
                    && busy == (count - 1) / 8 && !ipcPending(b.channels->dispositions), "streaming bounds");
                if (trial + 1 < repetitions) {
                    b.bridge.quiesce();
                    continue;
                }

                // Withhold both readers through rest, then block route forwarding.
                for (unsigned i = 0; i <= count * 1000; ++i) {
                    b.core->servoTick();
                }
                b.pump(70);
                for (auto status : {Status::Ok, Status::Activated}) {
                    const auto d = b.take<Proxy::Disposition>();
                    check(d.value.handle == handle && d.value.status == status && d.associations == plan, "streamed admission");
                }
                check(proxy.returned(handle) && !proxy.drained(), "return granted completion");
                const auto effect = [&] {
                    b.pump();
                    const auto event = b.take<WindowEvent>();
                    check(event.window == plan->window->id && event.epoch == 1, "streamed event owner");

                    return event.effect;
                };
                for (const auto *chunk : chunks) {
                    check(std::get<ChunkAccepted>(effect()).chunk == chunk->id, "streamed chunk order");
                    for (const auto &marker : chunk->markers) {
                        const auto reached = std::get<ExecutionMarkerReached>(effect());
                        check(reached.chunk == chunk->id && reached.marker == marker.id && reached.span == chunk->normalMotion[0].id
                            && reached.parameter == marker.parameter, "streamed marker identity");
                    }
                    const auto choice = chunk == chunks.back() ? WindowChoice::Complete
                        : chunk->id == plan->items.size() ? WindowChoice::Alternative : WindowChoice::Internal;
                    const auto decision = std::get<WindowDecision>(effect());
                    check(decision.branch == chunk->branch && decision.choice == choice
                        && std::get<ChunkRetired>(effect()).chunk == chunk->id, "streamed decision");
                }
                const bool supply = plan->window->alternative.has_value();
                check(std::get<WindowRest>(effect()).supply == supply, "streamed rest");
                const auto final = b.take<Proxy::Disposition>();
                check(final.value.status == Status::Retired && final.value.handle == handle && final.associations == plan, "streamed retirement");
                b.leave(supply ? 1 : 0);
                demand(*b.core, 2, ExecutorDemandMode::Idle);
                b.core->serviceImmediate();
                b.pump();
                b.drainService();
                check(b.take<ExecutionEpochFence>().result == EpochResult::Completed && proxy.drained(), "streamed epoch closure");

                if (repetitions > 1) {
                    std::ranges::sort(samples);
                    const auto bytes = 2 * count * (sizeof(PlanChunk) + sizeof(transport::Upload)) + busy * sizeof(PlanChunk);
                    std::cout << std::format("{},{},{},{},{},{},{},{},{},{},{}\n", plan->items.size(), count - plan->items.size(),
                        markers, peak, busy, passes + remaining, remaining, bytes, repetitions, samples[repetitions / 2], samples.back());
                }
            }
        }
    }

    void speculativeStaging(const Fixture &f) {
        ProxyFixture b;
        auto &proxy = b.proxy;
        const auto excess = dividedPackets(f, 41, 4096);
        check(proxy.reserve(excess, identity(excess)).status == Status::ChunkCapacity && !ipcPending(b.channels->requests), "oversize reached wire");
        const auto first = timed(f, 32, 1, 0.001);
        const auto a = b.upload(first);
        b.reply();
        b.core->servoTick();
        b.pump(2);
        check(b.take<Proxy::Disposition>().value.status == Status::Ok && b.take<Proxy::Disposition>().value.status == Status::Activated,
            "speculative predecessor activation");
        const auto next = timed(f, 40, 0, 0.001, 33);
        for (unsigned generation = 1; generation <= 4; ++generation) {
            next->window->id = generation + 1;
            const auto h = b.reserve(next);
            check(h.slot != a.slot && h.generation == generation, "speculative generation");
            const auto other = timed(f, 1, 0, 0.001, 33);
            other->window->id = generation + 2;
            check(proxy.reserve(other, identity(other)).status == Status::Busy, "second speculative writer");
            const bool late = generation == 4;
            if (late) {
                for (unsigned i = 0; i < 16; ++i) {
                    b.core->servoTick();
                }
                b.pump(70);
                check(ipcPending(b.channels->routes) == 64, "route pressure before upload");
            }
            const unsigned count = generation == 1 ? 8 : 40;
            for (unsigned i = 0; i < count; ++i) {
                if (i && i % 8 == 0) {
                    b.pump(8);
                }
                check(proxy.stage(h, i) == Status::Ok, "speculative stage");
            }
            check(proxy.finish(h, !late) == Status::Ok, "speculative Finish");
            if (late) {
                for (unsigned i = 0; i < 35; ++i) {
                    b.core->servoTick();
                }
            }
            b.pump(7);
            check(!proxy.returned(h) && !ipcPending(b.channels->replies), "early speculative return");
            b.pump();
            check(b.reply().handle == h, "speculative acknowledgement");
            if (!late) {
                check(proxy.returned(h) && !proxy.returned(a), "private cancellation disturbed predecessor");
                continue;
            }
            b.core->servoTick();
            b.pump(70);
            check(ipcPending(b.channels->routes) == 64, "late transfer route pressure");
            for (unsigned i = 0; i < 166; ++i) {
                b.pump();
                const auto event = b.take<WindowEvent>();
                check(event.window == 1 && proxy.returned(a) && proxy.returned(h), "late activation or blocked return");
                if (i == 158) {
                    check(std::get<WindowDecision>(event.effect).choice == WindowChoice::Alternative, "missed B changed selection");
                }
            }
            check(b.take<Proxy::Disposition>().value.status == Status::Retired, "speculative predecessor retirement");
            const auto stale = b.take<Proxy::Disposition>();
            check(stale.value.status == Status::Stale && stale.value.handle == h && stale.associations == next, "late speculative credit");
            b.take<std::monostate>();
            b.leave(1);
        }
    }

    enum class DenseCase { Exact, DrainOne, Miss, Failure };

    void denseAdmission(const Fixture &f, DenseCase scenario) {
        static_assert(Pool::ROUTE_EVENTS == 8128 && Core::EVENT_CAPACITY == 2104);
        auto core = std::make_unique<Core>(0.125, ProductionExecutorConfiguration{}, 123, Core::WindowMode::Session);
        auto &writer = *core->planningWindows();
        check(writer.registerEpoch(1, 0) && writer.requestWindows(1), "dense registration");
        demand(*core, 1, ExecutorDemandMode::Run);
        core->serviceImmediate();

        // A normal costs 3993 + 117. Leave N's first packet empty of
        // markers so the independent seam traversal proof also fits.
        const auto first = dividedPackets(f, 40, 4096, 39);
        const bool over = scenario == DenseCase::DrainOne || scenario == DenseCase::Miss;
        const auto next = packets(f, 40, over ? 3898 : 3897, true);
        next->window->id = 2;
        next->window->predecessor = 1;
        for (auto &item : next->items) {
            auto &chunk = std::get<PlanChunk>(item);
            chunk.id += 40;
            chunk.branch = chunk.id;
            chunk.predecessorBranch = chunk.id == 41 ? 39 : chunk.id - 1;
            chunk.normalMotion[0].id += 80;
            for (auto &marker : chunk.markers) {
                marker.id += 4096;
            }
        }
        for (auto &activation : next->activations) {
            activation.marker += 4096;
            activation.span += 80;
        }

        const auto a = submit(writer, first, f.planner);
        core->servoTick();
        const auto n = submit(writer, next, f.planner);
        core->servoTick();
        reply(writer, a, Status::Ok, first);
        reply(writer, a, Status::Activated, first);
        Pool::Disposition disposition;
        std::shared_ptr<const PlannedExecution> associations;
        if (over) {
            check(!writer.poll(disposition, associations) && !writer.returned(n), "one over must defer");
        }
        const bool drained = scenario == DenseCase::DrainOne;
        if (drained) {
            WindowEvent event;
            check(writer.tryTakeWindowEvent(event) && std::get<ChunkAccepted>(event.effect).chunk == 1, "release one credit");
            core->servoTick();
        }
        if (scenario != DenseCase::Miss) {
            reply(writer, n, Status::Ok, next);
        }
        const bool failed = scenario == DenseCase::Failure;
        if (failed) {
            check(writer.requestFailure({1, WindowFailureScope::Moving, 1}) == 1, "protect admitted fork");
        }

        // No more dequeue from any ordered channel through guaranteed rest.
        for (unsigned i = 0; i < 640; ++i) {
            core->servoTick();
        }
        const bool supply = failed || scenario == DenseCase::Miss;
        const auto snapshot = observe(*core);
        check(snapshot.phase == (failed ? WindowPhase::FailedRest : supply ? WindowPhase::SupplyHeld : WindowPhase::Terminal)
            && snapshot.execution.state == BackendState::Held && snapshot.execution.demandAccepted
            && snapshot.execution.acknowledgedDemandGeneration == 1 && writer.returned(a) && writer.returned(n)
            && !writer.releaseWindows(1, supply ? 1 : 0), "blocked dense route settlement");
        if (supply) {
            reply(writer, n, failed ? Status::Revoked : Status::Stale, next);
        }
        reply(writer, a, Status::Retired, first);
        if (!supply) {
            reply(writer, n, Status::Activated, next);
            reply(writer, n, Status::Retired, next);
        }
        check(!writer.poll(disposition, associations), "duplicate dense disposition");

        const auto events = effects(*core);
        check(events.size() == (supply ? 4217 : 8128), "dense route high water");
        unsigned index = 0;
        const auto verify = [&](const PlanChunk &chunk, unsigned window, WindowChoice choice) {
            const auto take = [&]() -> const WindowEvent & {
                const auto &event = events.at(index++);
                check(event.epoch == 1 && event.window == window, "dense effect owner");

                return event;
            };
            if (!drained || chunk.id != 1) {
                check(std::get<ChunkAccepted>(take().effect).chunk == chunk.id, "dense acceptance");
            }
            for (const auto &marker : chunk.markers) {
                const auto &reached = std::get<ExecutionMarkerReached>(take().effect);
                check(marker.span == 0, "dense marker on first execution span");
                checkSelectedMarker(reached, chunk, marker);
            }
            const auto &decision = std::get<WindowDecision>(take().effect);
            checkSelectedRetirement(decision, std::get<ChunkRetired>(take().effect), chunk, choice);
        };
        for (const auto &item : first->items) {
            const auto &chunk = std::get<PlanChunk>(item);
            verify(chunk, 1, chunk.id != 39 ? WindowChoice::Internal : supply ? WindowChoice::Alternative : WindowChoice::Successor);
        }
        if (supply) {
            verify(first->window->alternative->chunks.front(), 1, WindowChoice::Complete);
        } else {
            for (const auto &item : next->items) {
                const auto &chunk = std::get<PlanChunk>(item);
                verify(chunk, 2, chunk.id == 80 ? WindowChoice::Complete : WindowChoice::Internal);
            }
        }
        const auto &rest = std::get<WindowRest>(events.at(index++).effect);
        check(index == events.size() && rest.supply == supply && stationaryAtOrigin(rest.commanded) && stationaryAtOrigin(snapshot.execution.commanded),
            "dense stationary PVA");
        if (failed) {
            WindowFailureReply failure;
            ExecutionEpochFence fence;
            check(writer.pollFailure(failure) && failure.status == WindowFailureStatus::Latched && failure.request == 1
                && writer.pollFailure(failure) && failure.status == WindowFailureStatus::AtRest && failure.request == 1
                && stationaryAtOrigin(failure.commanded) && !writer.pollFailure(failure) && writer.pollFence(fence)
                && fence.result == EpochResult::PlanningFailed && fence.failureRequest == 1 && !writer.pollFence(fence)
                && core->outputState().safeOutputsRequired, "dense protected fence");
        }
    }

    void alternativeBudget(const Fixture &f) {
        Pool pool(123, 0.001);
        const auto first = timed(f, 1, 3, 0.01);
        const auto next = timed(f, 1, 0, 0.01, 4);
        std::get<PlanChunk>(next->items.front()).predecessorBranch = 1;
        const auto a = submit(pool, first, f.planner);
        check(pool.admit(boundary(first)) == Status::Ok && pool.activate(a, boundary(first)) == Status::Ok, "alternative budget entry");
        const auto n = submit(pool, next, f.planner);
        auto moving = boundary(next);
        moving.emittedNormal = 2;
        moving.occupied = Pool::ROUTE_EVENTS - 18;
        check(pool.admit(moving) == Status::EventPressure, "larger alternative still reserved");
        --moving.occupied;
        check(pool.admit(moving) == Status::Ok && pool.revoke(n) && pool.retire(a, {}), "alternative exact fit");
    }

    void combinedCapacity(const Fixture &f) {
        peerEquivalent(f, dividedPackets(f, 40, 4096));
        Pool local(17, 0.001);
        PeerFixture peer;
        for (const bool chunks : {true, false}) {
            const auto plan = dividedPackets(f, chunks ? 41 : 40, chunks ? 4096 : 4097);
            const auto expected = chunks ? Status::ChunkCapacity : Status::MarkerCapacity;
            const auto limit = chunks ? Pool::CHUNKS : Pool::MARKERS;
            const auto excess = [&](const Pool::Failure &failure) {
                return failure.status == expected && failure.required == limit + 1 && failure.allowed == limit;
            };
            check(excess(local.reserve(plan, identity(plan)).error()) && excess(transport::describe(*plan, identity(plan)).error())
                && !local.hasTickets(), "combined excess before local reservation or frontend transfer");
            if (chunks) {
                check(excess(peer.pool.reservePeer(reservation(plan)).error()) && !peer.pool.hasTickets(),
                    "peer rejects 20 plus 21 before allocation");
            } else {
                const auto h = peer.stage(plan);
                check(peer.finish(h) == expected && !peer.pool.admit(boundary(plan)) && peer.finish(h, true) == Status::Ok,
                    "peer recounts 2048 plus 2049 before publication");
                peer.acknowledge(h);
            }
        }

        const auto full = packets(f, 1, 256);
        auto &chunk = std::get<PlanChunk>(full->items.front());
        SpanId id = 2;
        while (chunk.normalMotion.size < MAX_NORMAL_SPANS_PER_CHUNK) {
            auto span = chunk.normalMotion[0];
            span.id = ++id;
            check(chunk.normalMotion.push(span), "fill normal array");
        }
        peerEquivalent(f, full);
        check(!chunk.normalMotion.push({}) && !chunk.markers.push({}), "fixed array overflow");
        for (unsigned i = 0; i < MAX_EVENTS_PER_CHUNK; ++i) {
            check(chunk.events.push({0, SpindleEvent{}}), "physical event array");
        }
        check(!chunk.events.push({}), "event array overflow");
        const auto h = submit(local, full, f.planner, Status::Invalid);
        check(local.cancel(h) == Status::Ok && !local.admit(boundary(full)), "scheduled outputs cannot enter continuous windows");
    }

    void peerOwnership(const Fixture &f) {
        PeerFixture peer;
        auto &pool = peer.pool;
        auto plan = timed(f, 1, 1, 1);
        const auto request = reservation(plan);
        const auto b = boundary(plan);
        const auto first = pool.reservePeer(request).value();
        const auto &normal = std::get<PlanChunk>(plan->items.front());
        const auto &stop = plan->window->alternative->chunks.front();
        check(pool.hasTickets() && pool.reservePeer(request).error().status == Status::Busy, "one peer upload");
        check(!pool.reserve(plan, request.id) && pool.stage(first, 0) == Status::Stale && pool.cancel(first) == Status::Stale
            && pool.commit(first, f.planner) == Status::Stale, "peer excludes local writer");
        check(peer.write(first, 1, stop) == Status::Ok && peer.write(first, 1, normal) == Status::Duplicate
            && peer.write(first, 2, normal) == Status::Invalid, "indexed write checks");
        check(peer.finish(first) == Status::Incomplete && !pool.admit(b), "partial upload stays private");
        check(pool.finishPeer({first, peer.consumed + 1, true}, peer.consumed) == Status::Busy && !pool.returned(first),
            "cancel waits for pending packet");
        check(peer.write(first, 0, normal) == Status::Ok && peer.finish(first, true) == Status::Ok
            && pool.returned(first) && !pool.hasTickets() && !pool.admit(b), "cancel after drain");
        const auto other = pool.reservePeer(request).value();
        check(other.slot != first.slot && peer.finish(other, true) == Status::Ok
            && pool.reservePeer(request).error().status == Status::Busy, "unacknowledged generations block both slots");
        peer.acknowledge(first);
        const auto next = pool.reservePeer(request).value();
        check(next.slot == first.slot && next.generation == first.generation + 1, "reuse acknowledged generation");
        check(peer.write(first, 0, normal) == Status::Stale && peer.finish(first, true) == Status::Stale
            && peer.write({18, next.slot, next.generation}, 0, normal) == Status::Stale
            && peer.write({17, Pool::SLOTS, next.generation}, 0, normal) == Status::Stale, "reject delayed peer accesses");
        check(peer.write(next, 1, stop) == Status::Ok && peer.finish(next) == Status::Incomplete, "no stale packet credit");
        check(peer.write(next, 0, normal) == Status::Ok && peer.write(next, 0, stop) == Status::Duplicate, "no overwrite");
        std::weak_ptr<PlannedExecution> source = plan;
        plan.reset();
        peer.upload.reset();
        check(source.expired() && pool.finishPeer({next, peer.consumed, false}, peer.consumed - 1) == Status::Busy
            && !pool.admit(b) && peer.finish(next) == Status::Ok && peer.finish(next) == Status::Stale, "resident bytes only");
        check(pool.admit(b) == Status::Ok && pool.activate(next, b) == Status::Ok && pool.chunk(next, 0)->id == 1
            && pool.chunk(next, 1)->id == 2 && pool.retire(next, {}), "immutable peer payload");
        peer.acknowledge(next);
        peer.acknowledge(other);
        check(pool.reservePeer(request).error().status == Status::Stale, "no replay");
        peer.reply(next, Status::Ok);
        peer.reply(next, Status::Activated);
        peer.reply(next, Status::Retired);
    }

    void exactTerminalValidation(const Fixture &f) {
        for (unsigned variant = 0; variant < 10; ++variant) {
            auto plan = packets(f, 1, 1);
            auto &chunk = std::get<PlanChunk>(plan->items.front());
            auto &span = chunk.normalMotion[0];
            span.degree = ExecutionPolynomialDegree::Cubic;
            check(chunk.events.push({0, SpindleEvent{true, Direction::CW, 1000}}), "spindle fixture");
            switch (variant) {
                case 0: break;
                case 1: chunk.markers[0].parameter = plan->activations[0].parameter = 0.1; break;
                case 2: chunk.events.push({0, SpindleEvent{}}); break;
                case 3: span.coefficients[4].x = 1; break;
                case 4: span.degree = ExecutionPolynomialDegree::Quintic; break;
                case 5: chunk.events[0].value = SpindleEvent{false, Direction::CW, 1}; break;
                case 6: chunk.events[0].value = SpindleEvent{true, Direction::CW, NAN}; break;
                case 7: span.coefficients[0].x = 1e-10; break;
                case 8: chunk.branchState.velocity.x = 1e-6; break;
                case 9: chunk.exit = ChunkExit::ContinuationRequired; break;
            }
            Pool local(17, 0.001);
            PeerFixture peer;
            const auto expected = variant ? Status::Invalid : Status::Ok;
            const auto handle = submit(local, plan, f.planner, expected);
            const auto remote = peer.stage(plan);
            check(peer.finish(remote) == expected, "peer exact terminal verification");
            if (variant) {
                check(!local.admit(boundary(plan)) && !peer.pool.admit(boundary(plan))
                    && local.cancel(handle) == Status::Ok && peer.finish(remote, true) == Status::Ok,
                    "invalid exact terminal became visible");
            } else {
                for (auto *pool : {&local, &peer.pool}) {
                    check(pool->admit(boundary(plan)) == Status::Ok && pool->readyDescriptor()->prefix.outputs == 1
                        && pool->readyDescriptor()->normalSuffix.outputs == 1 && pool->revoke(*pool->ready()),
                        "terminal spindle output omitted from traversal accounting");
                }
            }
        }
    }

    void peerValidation(const Fixture &f) {
        PeerFixture peer;
        auto request = reservation(f.first);
        request.alternative = UINT32_MAX;
        check(peer.pool.reservePeer(request).error().status == Status::ChunkCapacity, "overflowing peer count");
        request.normal = 0;
        check(peer.pool.reservePeer(request).error().status == Status::Invalid, "empty normal route");
        const auto reject = [](PeerFixture &writer, const Plan &plan, Status expected) {
            const auto h = writer.stage(plan);
            check(writer.finish(h) == expected && !writer.pool.admit(boundary(plan)) && !writer.pool.returned(h),
                "rejected peer upload stays private");
            check(writer.finish(h, true) == Status::Ok, "cancel rejected peer upload");
            writer.acknowledge(h);
        };
        for (unsigned i = 0; i < 17; ++i) {
            auto plan = timed(f, 1, 1, 1);
            auto &chunk = plan->window->alternative->chunks.front();
            switch (i) {
                case 0: chunk.normalMotion.size = MAX_NORMAL_SPANS_PER_CHUNK + 1; break;
                case 1: chunk.normalMotion.size = 0; break;
                case 2: chunk.normalMotion[0].duration = std::numeric_limits<double>::quiet_NaN(); break;
                case 3: chunk.branchState.position.x += 1; break;
                case 4: chunk.events.push({0, SpindleEvent{}}); break;
                case 5: chunk.markers[0].span = 1; break;
                case 6: chunk.markers[0].id = 1; break;
                case 7: chunk.normalMotion[0].id = 1; break;
                case 8: ++chunk.predecessorBranch; break;
                case 9: ++chunk.epoch; break;
                case 10: chunk.exit = ChunkExit::ContinuationRequired; break;
                case 11: plan->window->normalExit.position.x += 1; break;
                case 12: plan->window->alternative->rest.velocity.x = 1e-8; break;
                case 13:
                    chunk.normalMotion[0].origin.x = chunk.branchState.position.x = 1;
                    plan->window->alternative->rest.position.x = 1;
                    break;
                case 14: chunk.exit = static_cast<ChunkExit>(255); break;
                case 15: chunk.markers.size = MAX_EXECUTION_MARKERS_PER_CHUNK + 1; break;
                case 16: chunk.events.size = MAX_EVENTS_PER_CHUNK + 1; break;
            }
            reject(peer, plan, Status::Invalid);
        }
        reject(peer, packets(f, 33, 4097), Status::MarkerCapacity);
        reject(peer, timed(f, 4, 5, 0.00001), Status::WorkCapacity);
        TrajectoryLimits limits;
        limits.axisPosition.maximum.x = 0.1;
        PeerFixture limited(limits);
        reject(limited, f.first, Status::Invalid);

        // Only the alternative travels outside the peer's limits.
        auto moving = timed(f, 1, 1, 2);
        auto &stop = *moving->window->alternative;
        auto &packet = stop.chunks.front();
        auto &polynomial = packet.normalMotion[0];
        polynomial.coefficients[2].x = 10;
        polynomial.coefficients[3].x = -15;
        polynomial.coefficients[4].x = 6;
        stop.rest = packet.branchState = executionSpanEnd(polynomial);
        check(f.planner.verifiedContinuousPacket(packet) && stop.rest.position.x == 1, "valid unrestricted alternative");
        reject(limited, moving, Status::Invalid);
        limits.axisPosition.maximum.x = 3;
        limits.axisJerk.x = 0.5;
        PeerFixture dynamic(limits);
        reject(dynamic, moving, Status::Invalid);

        const auto first = timed(f, 4, 1, 0.00001);
        const auto h = peer.stage(first);
        const auto b = boundary(first);
        check(peer.finish(h) == Status::Ok && peer.pool.admit(b) == Status::Ok && peer.pool.activate(h, b) == Status::Ok,
            "failed uploads consume no physical identifiers");
        for (unsigned i = 0; i < 3; ++i) {
            auto plan = timed(f, 1, 0, 1, 5);
            auto &chunk = std::get<PlanChunk>(plan->items.front());
            switch (i) {
                case 0: chunk.id = chunk.branch = 5; break;
                case 1: chunk.normalMotion[0].id = 5; break;
                case 2: chunk.markers[0].id = 10; break;
            }
            reject(peer, plan, Status::Invalid);
        }
        auto successor = timed(f, 5, 0, 0.00001, 5);
        const auto next = peer.stage(successor);
        check(peer.finish(next) == Status::Ok && peer.pool.admit(boundary(successor)) == Status::WorkCapacity,
            "combined moving seam work");
        peer.acknowledge(next);
        check(peer.pool.retire(h, {}), "peer active return");
        peer.acknowledge(h);
        successor->window->id = 3;
        check(peer.pool.reservePeer(reservation(successor)).error().status == Status::Busy, "peer reply tickets exhausted");
        peer.reply(h, Status::Ok);
        peer.reply(h, Status::Activated);
        peer.reply(next, Status::WorkCapacity);
        const auto writing = peer.pool.reservePeer(reservation(successor)).value();
        peer.pool.closeWriter();
        check(peer.pool.returned(writing) && peer.pool.reservePeer(reservation(successor)).error().status == Status::Closed,
            "peer shutdown releases private upload");
        peer.reply(h, Status::Retired);
        check(!peer.pool.hasTickets(), "all peer dispositions drained");
    }

    void delayed(const Fixture &f) {
        Pool pool(1, 0.001);
        const auto a = submit(pool, f.first, f.planner);
        const auto initial = boundary(f.first);
        check(pool.admit(initial) == Status::Ok && pool.activate(a, initial) == Status::Ok, "initial ownership");
        const auto n = submit(pool, f.second, f.planner);
        auto moving = boundary(f.second);
        const auto *d = pool.active(a);
        moving.occupied = Pool::ROUTE_EVENTS - d->normal.events() - d->alternative.events() - 1;
        check(pool.admit(moving) == Status::EventPressure && !pool.returned(n), "joint event budget");
        moving.entry = Entry::Restart;
        check(pool.admit(moving) == Status::Stale && pool.returned(n), "late moving commit");
        check(pool.retire(a, {}) && pool.returned(a), "active return behind blocked replies");

        const auto fresh = packets(f, 1, 0);
        fresh->window->epoch = 2;
        std::get<PlanChunk>(fresh->items.front()).epoch = 2;
        check(pool.reserve(fresh, identity(fresh)).error().status == Status::Busy, "reply tickets exhausted");
        reply(pool, a, Status::Ok, f.first);
        reply(pool, a, Status::Activated, f.first);
        reply(pool, n, Status::Stale, f.second);
        const auto writing = pool.reserve(fresh, identity(fresh)).value();
        check(writing.slot == a.slot && pool.cancel(writing) == Status::Ok, "reuse before old disposition");
        const auto retry = submit(pool, fresh, f.planner);
        check(pool.stage(writing, 0) == Status::Stale && !pool.retire(a, {}), "delayed access");
        reply(pool, a, Status::Retired, f.first);
        check(pool.admit(boundary(fresh)) == Status::Ok && pool.revoke(retry), "retry ownership");
    }

    void malformed(const Fixture &f) {
        Pool pool(1, 0.001);
        for (unsigned i = 0; i < 8; ++i) {
            const auto plan = std::make_shared<PlannedExecution>(*f.first);
            auto &stop = plan->window->alternative->chunks.front();
            switch (i) {
                case 0: stop.normalMotion.size = 0; break;
                case 1: stop.normalMotion[0].duration = 0; break;
                case 2: ++stop.predecessorBranch; break;
                case 3: stop.branchState.position.x += 0.1; break;
                case 4: ++plan->activations.front().marker; break;
                case 5: stop.normalMotion[0].id = std::get<PlanChunk>(plan->items.front()).normalMotion[0].id; break;
                case 6: stop.events.push({0, SpindleEvent{}}); break;
                case 7: stop.normalMotion.size = MAX_NORMAL_SPANS_PER_CHUNK + 1; break;
            }
            if (i == 7) {
                check(pool.reserve(plan, identity(plan)).error().status == Status::Invalid, "oversized alternative");
                continue;
            }
            const auto h = submit(pool, plan, f.planner, Status::Invalid);
            check(!pool.admit(boundary(plan)) && pool.cancel(h) == Status::Ok, "malformed route escaped");
        }
        const auto residual = packets(f, 1, 0);
        std::get<PlanChunk>(residual->items.front()).normalMotion[0].coefficients[0].x = 1e-8;
        const auto h = submit(pool, residual, f.planner, Status::Invalid);
        check(pool.cancel(h) == Status::Ok, "stationary residual");
    }

    void restartProtection(const Fixture &f, ExecutorDemandMode mode, bool activated) {
        auto core = executor();
        auto &pool = *core->windowPool();
        const auto a = timed(f, 1, 1, 0.001);
        const auto first = submit(pool, a, f.planner);
        core->servoTick();
        core->servoTick();
        reply(pool, first, Status::Ok, a);
        reply(pool, first, Status::Activated, a);
        reply(pool, first, Status::Retired, a);
        effects(*core);

        auto plan = timed(f, 1, 0, 0.1, 2);
        plan->window->predecessor.reset();
        std::get<PlanChunk>(plan->items.front()).predecessorBranch = 2;
        const auto handle = submit(pool, plan, f.planner, Status::Ok, Pool::Identity{1, 2, Entry::Restart, 1, 1});
        core->serviceImmediate();
        reply(pool, handle, Status::Ok, plan);
        if (activated) {
            core->servoTick();
            reply(pool, handle, Status::Activated, plan);
            check(effects(*core).size() == 2, "restart entered before Stop");
        }
        demand(*core, 2, mode);
        for (unsigned i = 0; i < 100 && !pool.returned(handle); ++i) {
            core->servoTick();
        }
        reply(pool, handle, activated ? Status::Retired : Status::Revoked, plan);
        check(observe(*core).phase == WindowPhase::None && effects(*core).empty()
            && core->outputState().safeOutputsRequired, "protective demand closes recovery without completion credit");
    }

    void stationaryRestart(const Fixture &f, bool coalesced) {
        auto core = executor();
        auto &pool = *core->windowPool();
        const auto a = timed(f, 1, 1, 0.001);
        const auto first = submit(pool, a, f.planner);
        core->servoTick();
        core->servoTick();
        reply(pool, first, Status::Ok, a);
        reply(pool, first, Status::Activated, a);
        reply(pool, first, Status::Retired, a);
        check(observe(*core).phase == WindowPhase::SupplyHeld && !effects(*core).empty(), "selected alternative reached rest");

        const auto recovery = [&](unsigned id, DemandGeneration run) {
            auto plan = timed(f, 1, 0, 0.002, id);
            plan->window->id = id;
            plan->window->predecessor.reset();
            std::get<PlanChunk>(plan->items.front()).predecessorBranch = 2;
            auto handle = submit(pool, plan, f.planner, Status::Ok, Pool::Identity{1, id, Entry::Restart, 1, run});
            core->serviceImmediate();
            reply(pool, handle, Status::Ok, plan);
            check(effects(*core).empty(), "restart admission emits no effects");

            return std::pair{plan, handle};
        };
        const auto [old, pending] = recovery(2, 1);
        demand(*core, 2, ExecutorDemandMode::FeedHold);
        if (!coalesced) {
            core->servoTick();
        }
        demand(*core, 3, ExecutorDemandMode::Run);
        core->servoTick();
        reply(pool, pending, Status::Revoked, old);
        check(pool.returned(pending) && effects(*core).empty() && observe(*core).phase == WindowPhase::SupplyHeld,
            "generation change revokes restart without consuming rest");

        const auto [fresh, handle] = recovery(3, 3);
        core->servoTick();
        reply(pool, handle, Status::Activated, fresh);
        check(observe(*core).phase == WindowPhase::Normal && effects(*core).size() == 2, "fresh restart and zero marker");
        core->servoTick();
        reply(pool, handle, Status::Retired, fresh);
        check(observe(*core).phase == WindowPhase::Terminal && effects(*core).size() == 4, "restart completes once");
        check(!pool.reserve(fresh, {1, 3, Entry::Restart, 1, 3}), "reject replay");
    }

    void restart(const Fixture &f) {
        Pool pool(1, 0.001);
        auto plan = packets(f, 1, 0);
        plan->window->id = 19;
        const auto h = submit(pool, plan, f.planner, Status::Ok, Pool::Identity{1, 19, Entry::Restart, 17, 5});
        auto b = boundary(plan);
        b.demand.generation = 5;
        b.entry = Entry::Restart;
        b.predecessor = 17;
        check(pool.admit(b) == Status::Ok, "restart admission");
        b.demand.generation += 2;
        check(pool.activate(h, b) == Status::Stale && pool.returned(h), "coalesced demand change");
    }

    void reuse(const Fixture &f) {
        Pool pool(4, 0.001);
        constexpr unsigned iterations = 2000;
        const auto source = packets(f, 1, 1);
        std::jthread consumer([&] {
            auto b = boundary(source);
            for (unsigned i = 1; i <= iterations; ++i) {
                b.demand.epoch = i;
                std::optional<Status> status;
                while (!(status = pool.admit(b))) {
                    std::this_thread::yield();
                }
                check(*status == Status::Ok, "concurrent admission");
                const auto h = pool.ready().value();
                check(h.session == 4 && h.generation == i, "published generation");
                check(pool.revoke(h) && !pool.revoke(h), "duplicate revoke");
            }
        });
        for (unsigned i = 1; i <= iterations; ++i) {
            auto plan = std::make_shared<PlannedExecution>(*source);
            plan->window->epoch = i;
            std::get<PlanChunk>(plan->items.front()).epoch = i;
            const auto h = submit(pool, plan, f.planner);
            while (!pool.returned(h)) {
                std::this_thread::yield();
            }
            reply(pool, h, Status::Ok, plan);
            reply(pool, h, Status::Revoked, plan);
        }
    }
}

int main(int argc, char **argv) {
    try {
        if (argc == 2 && std::string_view(argv[1]) == "--traversal-timing") {
            traversalTiming(Fixture{}, 100);
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--staging-timing") {
            streamedWindows(Fixture{}, 31);
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--decision15") {
            check(camRecovery(false) == camRecovery(true), "CAM ordered activations and completions");
            return 0;
        }
        continuousPlaneChanges();
        traversalPreflight(true);
        traversalPreflight(false);
        modalCompletionOrder();
        sessionFenceOrder();
        for (auto action : {ProbeControl::Stop, ProbeControl::HoldAfterContact, ProbeControl::ContactDuringHold}) {
            probeHandoff<CoreRuntime>(action);
            probeHandoff<RemoteRuntime>(action);
        }
        overrideSealedIdle(false);
        overrideSealedIdle(true);
        sessionWindows();
        const auto cam = camRecovery(false);
        check(cam == camRecovery(true), "CAM restart preserves nested block order");
        check(cam == camRecovery(false), "repeat CAM preserves nested block order");
        sessionRecovery(false);
        sessionRecovery(true);
        for (const auto target : {WindowFailureScope::Initial, WindowFailureScope::Moving, WindowFailureScope::Restart}) {
            workerControl(target, false);
            workerControl(target, true);
        }
        workerControl(WindowFailureScope::Initial, false, true);
        workerControl(WindowFailureScope::Initial, false, false, true);
        workerControl(WindowFailureScope::Initial, true, false, true);
        workerException();
        readyWorkerAtDecision(false);
        readyWorkerAtDecision(true);
        workerSelection(false, true);
        workerSelection(false, false);
        workerSelection(true, false);
        sessionFailure(false);
        sessionFailure(true);
        driverHoldBeforeAdmission();
        driverProofFailure(false);
        driverProofFailure(true);
        driverCancelled(false);
        driverCancelled(true);
        driverTerminal();
        mixedRecovery();
        driverExhaustion(false);
        driverExhaustion(true);
        driverExhaustion(false, true);
        driverExhaustion(true, true);
        driverExhaustion(false, true, true);
        driverRestartFailure(false);
        driverRestartFailure(true);
        driverRestartHold(false);
        driverRestartHold(true);
        driverStarvation(false);
        driverStarvation(true);
        physicalIdentifiers();
        historyLimits();
        historyOwnership();
        overlappingCommandHistory(true);
        overlappingCommandHistory(false);
        exhaustedHistory();
        historyBytes();
        denseHistory(true);
        denseHistory(false);
        gentleWorker();
        gentleCapacity(false);
        gentleCapacity(true);
        markerPressure(true, false);
        markerPressure(true, true);
        markerPressure(false, true);
        movingExcess(false);
        movingExcess(true);
        unsplittableMarkers();
        protectedMarkerFailure();
        boundedSearch(false, false);
        boundedSearch(false, true);
        boundedSearch(true, false);
        unenteredCandidate();
        failureOwnership(false, false);
        failureOwnership(true, false);
        failureOwnership(true, true);
        exhaustedCursor(false);
        exhaustedCursor(true);
        cursorSelection(true);
        cursorSelection(false);
        cursorStarvation(true);
        cursorStarvation(false);
        const Fixture fixture;
        traversalTiming(fixture, 1);
        traversalLimits(fixture);
        for (auto scenario : {Seam::Fit, Seam::Intervals, Seam::Transitions, Seam::Markers}) {
            traversalSeam(fixture, scenario);
        }
        roundedSeam(fixture, false);
        roundedSeam(fixture, true);
        ownership(fixture);
        rejection(fixture);
        capacity(fixture);
        alternativeBudget(fixture);
        for (auto scenario : {DenseCase::Exact, DenseCase::DrainOne, DenseCase::Miss, DenseCase::Failure}) {
            denseAdmission(fixture, scenario);
        }
        combinedCapacity(fixture);
        streamedWindows(fixture, 1);
        speculativeStaging(fixture);
        peerEquivalent(fixture, fixture.first);
        peerEquivalent(fixture, packets(fixture, 33, 2100));
        peerOwnership(fixture);
        remoteSession();
        remoteRegistration();
        remoteLateReserve();
        remoteRecovery(false);
        remoteRecovery(true);
        remoteInterrupt(false);
        remoteInterrupt(true);
        remoteFinishPressure();
        remoteFailure();
        remoteLoss();
        proxyHandoff(fixture);
        proxySelection(fixture);
        proxyPressure(fixture);
        proxyInterrupted(fixture);
        proxyValidation(fixture);
        bridgeInterruptions(fixture);
        bridgeOrdering(fixture);
        bridgePressure(fixture);
        bridgeSelection(fixture);
#ifdef __linux__
        for (auto race : {RestartRace::StopBefore, RestartRace::StopAfter, RestartRace::CoalescedRun, RestartRace::ObservedHold}) {
            bridgeRestartRace(fixture, race);
        }
#endif
        bridgeMixedDelivery(fixture);
        bridgeServiceFence(fixture);
        bridgeFencePressure();
        bridgeProtection(fixture);
        bridgeFailureOrder(fixture);
        bridgeInitialFailure(fixture);
        bridgeFailurePressure(fixture);
        bridgeFailureInterruption(fixture);
        exactTerminalValidation(fixture);
        peerValidation(fixture);
        diagnosticReclamation(fixture);
        delayed(fixture);
        malformed(fixture);
        restart(fixture);
        stationaryRestart(fixture, false);
        stationaryRestart(fixture, true);
        restartProtection(fixture, ExecutorDemandMode::Stop, false);
        restartProtection(fixture, ExecutorDemandMode::Stop, true);
        restartProtection(fixture, ExecutorDemandMode::Disabled, false);
        reuse(fixture);
        epochFences(fixture);
        sessionExecution(fixture);
        sessionSupplyHold(fixture);
        acceleratedSupply(fixture, false);
        acceleratedSupply(fixture, true);
        acceleratedBatchBoundary(fixture, false);
        acceleratedBatchBoundary(fixture, true);
        protectedRoutes(fixture);
        protectedOverride(fixture);
        sealedUpload(fixture);
        sessionShutdown(fixture);
        individualCoverage();
        denseMotion();
        resident(fixture);
        decisionTick(fixture);
        realMotion(fixture);
        controls(fixture);
        pressure(fixture);
        independentFaults(fixture);
        lifecyclePressure(fixture);
        blockedControlReplies(fixture);
        std::cout << "Chunk " << sizeof(PlanChunk) << ", descriptor " << sizeof(Pool::Descriptor)
            << ", slot " << Pool::slotBytes() << ", handle " << sizeof(Pool::Handle) << ", disposition " << sizeof(Pool::Disposition) << '\n';
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';

        return 1;
    }

    return 0;
}
