// Separate Linux test driver. Reuse the hardware-free IPC harness and policy checks.
#include <source_location>

#define main ipcTestMain
#include "IpcTests.cpp"
#undef main

namespace {
    using namespace ngc;
    using Pool = PlanningWindowPool;
    using Status = Pool::Status;

    std::shared_ptr<PlannedExecution> payload(bool successor) {
        auto plan = std::make_shared<PlannedExecution>(SpindleStop{}, TrajectoryPlanningMetadata{},
            std::vector<ExecutionItem>{}, std::vector<TrajectoryPlannerInput>{},
            std::vector<TimedCommandActivation>{}, std::vector<PreparedCommandId>{});
        auto &window = plan->window.emplace();
        window.epoch = 2;
        window.id = successor ? 2 : 1;
        if (successor) {
            window.predecessor = 1;
        } else {
            window.alternative.emplace();
        }

        // One second per constant polynomial keeps the predecessor active.
        // The second slot exercises both ID sets at their maximum sizes.
        constexpr unsigned count = Pool::CHUNKS;
        plan->items.reserve(count);
        SpanId polynomial = successor ? count * (256 + 16) : 0;
        for (unsigned i = 0; i < count; ++i) {
            auto &chunk = !successor && i + 1 == count ? window.alternative->chunks.emplace_back()
                : std::get<PlanChunk>(plan->items.emplace_back());
            chunk.epoch = 2;
            chunk.id = chunk.branch = i + (successor ? count + 1 : 1);
            chunk.predecessorBranch = successor && !i ? count - 1 : chunk.id - 1;
            chunk.stopTailPolicy = i + 1 == count ? StopTailPolicy::StopAllowed : StopTailPolicy::ContinuationRequired;
            const auto first = polynomial + 1;
            const auto fill = [&](auto &array, unsigned size, ExecutionPolynomialDegree degree) {
                for (unsigned j = 0; j < size; ++j) {
                    require(array.push({.id = ++polynomial, .degree = degree, .duration = 1, .inverseDuration = 1,
                        .inverseDurationSquared = 1, .inverseDurationCubed = 1}), "polynomial capacity");
                }
            };
            fill(chunk.normalMotion, 256, ExecutionPolynomialDegree::Quintic);
            fill(chunk.stopTail, 16, ExecutionPolynomialDegree::Cubic);
            if (successor) {
                for (unsigned j = i * 4096 / count; j < (i + 1) * 4096 / count; ++j) {
                    require(chunk.markers.push({j + 1, 0, 0}), "marker capacity");
                    plan->inputs.push_back(TrajectoryPlannerInput{SpindleStop{}});
                    plan->activations.push_back({j, first, i, j + 1, 0});
                }
            }
        }

        plan->completesThrough.resize(plan->items.size());
        if (window.alternative) {
            window.alternative->completesThrough.resize(window.alternative->chunks.size());
        }

        return plan;
    }

    void exercise(const std::filesystem::path &peer, const std::filesystem::path &host) {
        auto options = configuration(peer, host);
        options.mode = window_transport::Mode::Shared;
        ExternalExecutorRuntime runtime(std::move(options));
        auto &backend = runtime.endpoint();
        ExecutorDemandController demand(backend);
        BackendLifecycleController lifecycle(runtime, demand);
        require(lifecycle.startAndEnable(1).has_value(), "power");
        checkRealtimePeer(host);
        auto &windows = *backend.planningWindows();
        require(windows.registerEpoch(2, demand.lastGeneration()), "register");
        std::optional<PlanningWindowBackend::PublicationReply> reply;
        bool activated = false;
        bool admitted = false;
        bool sealed = false;
        const auto wait = [&](auto ready, std::source_location where = std::source_location::current()) {
            waitForWindow([&] {
                ExecutionEvent legacy;
                while (backend.tryTakeEvent(legacy)) {
                    require(!std::holds_alternative<BackendUnavailable>(legacy), "lost peer");
                }
                require(windows.serviceFrontend(), "delivery");
                if (auto ack = windows.pollPublication()) {
                    require(ack->status == Status::Ok, "publication");
                    reply = ack;
                }
                WindowEvent event;
                windows.tryTakeWindowEvent(event);
                Pool::Disposition result;
                std::shared_ptr<const PlannedExecution> association;
                if (windows.poll(result, association)) {
                    activated |= result.id.window == 1 && result.status == Status::Activated;
                    admitted |= result.id.window == 2 && result.status == Status::Ok;
                }
                ExecutionEpochFence fence;
                if (windows.pollFence(fence)) {
                    require(fence.result == EpochResult::Disabled, "unexpected fence");
                    sealed = true;
                }

                return ready();
            }, std::format("window progress timed out at line {}", where.line()));
        };

        wait([&] { return windows.registrationStatus() == Status::Ok; });
        require(demand.request(2, ExecutorDemandMode::Run) && windows.requestWindows(2), "enter");
        wait([&] { return windows.ownership() == WindowOwnership::Windows; });
        TrajectoryPlanner planner;
        for (bool successor : {false, true}) {
            auto plan = payload(successor);
            reply.reset();
            const auto pending = windows.reserve(plan, {2, plan->window->id, successor ? Pool::Entry::Moving : Pool::Entry::Initial,
                successor ? 1u : 0u, 0});
            require(!pending && pending.error().status == Status::Pending, "reserve");
            wait([&] { return reply.has_value(); });
            const auto handle = reply->handle;
            for (unsigned i = 0; i < Pool::CHUNKS; ++i) {
                wait([&] {
                    const auto status = windows.stage(handle, i);
                    require(status == Status::Ok || status == Status::Busy, "stage");

                    return status == Status::Ok;
                });
            }
            reply.reset();
            require(windows.commit(handle, planner) == Status::Pending, "commit");
            wait([&] { return reply && (successor ? admitted : activated); });
        }
        std::this_thread::sleep_for(150ms);
        require(demand.request(2, ExecutorDemandMode::Disabled), "disable");
        wait([&] { return sealed; });
        wait([&] { return windows.requestLegacy(2); });
        wait([&] { return windows.deliveryDrained(); });
        checkRealtimeTiming(runtime);
        const auto stopped = runtime.stop();
        require(stopped && stopped->state == BackendState::Disabled && !stopped->faultCode, "unverified stop");
    }
}

int main(int argc, char **argv) {
    try {
        require(argc == 4, "expected test peer, host file and mode");
        const auto peer = std::filesystem::absolute(argv[1]);
        require(peer.filename() == "ngc_ipc_test_peer.exe", "hardware-free peer required");
        if (std::string_view(argv[3]) == "legacy") {
            testConfiguredMachineSessionRunsThroughIpcExecutor(peer, true);
        } else {
            require(std::string_view(argv[3]) == "full", "expected legacy or full");
            exercise(peer, std::filesystem::absolute(argv[2]));
        }
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }

    return 0;
}
