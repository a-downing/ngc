#include <atomic>
#include <bit>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <variant>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include "IpcDeadlineTest.h"
#include "IpcPlatform.h"
#include "config/BackendRuntimeConfiguration.h"
#include "config/ConfigurationFingerprint.h"
#include "machine/BackendLifecycleController.h"
#include "machine/ExecutorDemandController.h"
#include "machine/ExternalExecutorRuntime.h"
#include "machine/HostedExecutorRuntime.h"
#include "machine/IpcExecutorBridge.h"
#include "machine/IpcProtocol.h"
#include "machine/MachineConfiguration.h"
#include "machine/MachineSessionManager.h"
#include "machine/WindowPeerBridge.h"

namespace {
    using namespace std::chrono_literals;

    void require(const bool condition, const std::string_view message) {
        if (!condition) {
            throw std::runtime_error(std::string(message));
        }
    }

    ngc::IpcIdentity identity() {
        return {
            .configurationFingerprint = 0x10101010,
            .sessionGeneration = 7,
            .epochGeneration = 9,
            .authorityGeneration = 11,
        };
    }

    ngc::ExternalExecutorRuntimeConfiguration configuration(
        const std::filesystem::path &peer, const std::filesystem::path &host = {}) {
        const auto machine =
            ngc::loadMachineConfiguration(NGC_TEST_DIR "/machine.toml");
        require(machine.has_value(),
                machine ? "" : machine.error());
        const auto servoPeriod =
            machine->machineExecutor.has_value()
                ? machine->machineExecutor->servoPeriod
                : machine->simulation.servoPeriod;
        std::vector<std::string> arguments{
            "--machine-configuration", std::filesystem::absolute(NGC_TEST_DIR "/machine.toml").string(),
        };
        std::optional<std::uint64_t> fingerprint;
        if (host.empty()) {
            arguments.emplace_back("--non-realtime");
        } else {
            const auto loaded = ngc::toml_configuration::fileFingerprint(host);
            require(loaded.has_value(), loaded ? "" : loaded.error());
            fingerprint = *loaded;
            arguments.insert(arguments.end(), {"--backend-configuration", host.string()});
        }
        auto configuredIdentity = identity();
        configuredIdentity.configurationFingerprint =
            ngc::toml_configuration::combinedFingerprint(
                machine->sourceFingerprint,
                fingerprint,
                servoPeriod);

        return {
            .peerExecutable = peer,
            .identity = configuredIdentity,
            .peerExpectedIdentity = configuredIdentity,
            .servoPeriod = servoPeriod,
            .handshakeTimeout = 2s,
            .shutdownTimeout = 2s,
            .peerArguments = std::move(arguments),
        };
    }

    ngc::ExecutionEvent waitForEvent(
        ngc::ExternalExecutorRuntime &runtime,
        const std::chrono::milliseconds timeout = 2s) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        ngc::ExecutionEvent event;
        while (std::chrono::steady_clock::now() < deadline) {
            if (runtime.endpoint().tryTakeEvent(event)) {
                return event;
            }
            std::this_thread::sleep_for(1ms);
        }

        throw std::runtime_error("timed out waiting for IPC event");
    }

    ngc::RequestCompleted waitForRequest(
        ngc::ExternalExecutorRuntime &runtime,
        const ngc::RequestId request) {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < deadline) {
            const auto event = waitForEvent(runtime);
            if (const auto *completed =
                    std::get_if<ngc::RequestCompleted>(&event);
                completed != nullptr && completed->request == request) {
                return *completed;
            }
        }

        throw std::runtime_error("timed out waiting for IPC control completion");
    }

    ngc::ExecutionSnapshot waitForSnapshot(
        ngc::ExternalExecutorRuntime &runtime,
        const ngc::BackendState expected,
        const std::optional<double> expectedX = std::nullopt) {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        ngc::ExecutionSnapshot snapshot;
        while (std::chrono::steady_clock::now() < deadline) {
            while (runtime.endpoint().tryTakeSnapshot(snapshot)) {
                if (snapshot.state == expected
                    && (!expectedX.has_value()
                        || std::abs(
                            snapshot.commanded.position.x - *expectedX)
                            < 1e-9)) {
                    return snapshot;
                }
            }
            std::this_thread::sleep_for(1ms);
        }

        throw std::runtime_error("timed out waiting for IPC snapshot");
    }

    ngc::RealtimeTimingSummary waitForRealtimeTiming(
        ngc::ExternalExecutorRuntime &runtime,
        const std::chrono::milliseconds timeout = 2s) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        ngc::RealtimeTimingSummary timing;
        while (std::chrono::steady_clock::now() < deadline) {
            if (runtime.tryTakeRealtimeTiming(timing)) {
                return timing;
            }
            std::this_thread::sleep_for(1ms);
        }

        throw std::runtime_error(
            "timed out waiting for IPC real-time timing summary");
    }

    ngc::ExecutionSnapshot waitForMotionProgress(
        ngc::ExternalExecutorRuntime &runtime, const double minimumX) {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        ngc::ExecutionSnapshot snapshot;
        while (std::chrono::steady_clock::now() < deadline) {
            while (runtime.endpoint().tryTakeSnapshot(snapshot)) {
                if (snapshot.state == ngc::BackendState::Running
                    && snapshot.commanded.position.x >= minimumX) {
                    return snapshot;
                }
            }
            std::this_thread::sleep_for(1ms);
        }

        throw std::runtime_error("timed out waiting for IPC motion progress");
    }

    ngc::BackendHeld waitForHeld(
        ngc::ExternalExecutorRuntime &runtime,
        const ngc::BackendHoldReason reason) {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < deadline) {
            const auto event = waitForEvent(runtime);
            if (const auto *fault = std::get_if<ngc::BackendFault>(&event)) {
                throw std::runtime_error(
                    "IPC executor faulted while waiting for held state: "
                    + std::to_string(fault->code));
            }
            if (const auto *held = std::get_if<ngc::BackendHeld>(&event);
                held != nullptr && held->reason == reason) {
                return *held;
            }
        }

        throw std::runtime_error("timed out waiting for IPC held event");
    }

    ngc::AxisPolynomialSpan linearSpan(
        const ngc::SpanId id, const double from, const double to,
        const double duration) {
        ngc::AxisPolynomialSpan span;
        span.id = id;
        span.duration = duration;
        span.inverseDuration = 1.0 / duration;
        span.inverseDurationSquared =
            span.inverseDuration * span.inverseDuration;
        span.inverseDurationCubed =
            span.inverseDurationSquared * span.inverseDuration;
        span.origin.x = from;
        span.coefficients[0].x = to - from;

        return span;
    }

    ngc::PlanChunk linearChunk(
        const ngc::EpochId epoch, const ngc::ChunkId id,
        const double from, const double to, const double duration) {
        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = epoch;
        chunk.id = id;
        chunk.branch = id + 100;
        require(chunk.normalMotion.push(
                    linearSpan(id + 200, from, to, duration)),
                "IPC normal span fixture did not fit");
        require(chunk.stopTail.push(
                    linearSpan(id + 201, to, to, 0.01)),
                "IPC stop span fixture did not fit");
        require(chunk.markers.push({id + 300, 0, 0.5}),
                "IPC marker fixture did not fit");
        chunk.branchState = ngc::executionSpanEnd(chunk.normalMotion[0]);
        chunk.stopState.position.x = to;

        return chunk;
    }

    void testProtocolLayoutAndBoundedRings() {
        const auto region = std::make_unique<ngc::IpcSharedRegion>();
        ngc::initializeIpcSharedRegion(*region, identity(), 42, {{1, ngc::window_transport::Mode::Legacy, 0.001}});
        require(ngc::validateIpcSharedRegion(*region, identity())
                    == ngc::IpcRejection::None,
                "valid IPC region should pass its ABI and identity checks");
        ngc::SharedLatestValueProducer<ngc::ExecutorDemand> producer(
            region->demand);
        ngc::SharedLatestValueConsumer<ngc::ExecutorDemand> consumer(
            region->demand);
        producer.publish({1, 2, ngc::ExecutorDemandMode::Run});
        ngc::ExecutorDemand demand;
        require(consumer.consumeLatest(demand)
                    && demand.generation == 1 && demand.epoch == 2
                    && demand.mode == ngc::ExecutorDemandMode::Run,
                "initialized IPC demand mailbox should transfer a coherent value");

        ++region->capacities[0];
        require(ngc::validateIpcSharedRegion(*region, identity()) == ngc::IpcRejection::RegionLayout,
            "reject mismatched legacy capacity");
        --region->capacities[0];
        ++region->abiVersion;
        require(ngc::validateIpcSharedRegion(*region, identity())
                    == ngc::IpcRejection::AbiVersion,
                "IPC ABI version mismatch should be rejected");
        --region->abiVersion;
        ++region->regionSize;
        require(ngc::validateIpcSharedRegion(*region, identity())
                    == ngc::IpcRejection::RegionLayout,
                "IPC region layout mismatch should be rejected");
        --region->regionSize;

        auto wrong = identity();
        ++wrong.configurationFingerprint;
        require(ngc::validateIpcSharedRegion(*region, wrong)
                    == ngc::IpcRejection::ConfigurationFingerprint,
                "configuration mismatch should be rejected");
        wrong = identity();
        ++wrong.sessionGeneration;
        require(ngc::validateIpcSharedRegion(*region, wrong)
                    == ngc::IpcRejection::SessionGeneration,
                "stale session should be rejected");
        wrong = identity();
        ++wrong.epochGeneration;
        require(ngc::validateIpcSharedRegion(*region, wrong)
                    == ngc::IpcRejection::EpochGeneration,
                "stale epoch generation should be rejected");
        wrong = identity();
        ++wrong.authorityGeneration;
        require(ngc::validateIpcSharedRegion(*region, wrong)
                    == ngc::IpcRejection::AuthorityGeneration,
                "stale authority should be rejected");

        for (std::uint64_t index = 0;
             index < ngc::IPC_CONTROL_CAPACITY; ++index) {
            const ngc::ControlRequest request = ngc::EnableRequest{index + 1};
            require(ngc::ipcTryPush(region->controls, request),
                    "IPC control ring should accept its advertised capacity");
        }
        const ngc::ControlRequest overflow = ngc::EnableRequest{100};
        require(!ngc::ipcTryPush(region->controls, overflow),
                "IPC control ring should report backpressure when full");
        for (std::uint64_t index = 0;
             index < ngc::IPC_CONTROL_CAPACITY; ++index) {
            ngc::ControlRequest request;
            require(ngc::ipcTryPop(region->controls, request),
                    "IPC control ring should retain every accepted request");
            require(std::get<ngc::EnableRequest>(request).id == index + 1,
                    "IPC control ring should preserve FIFO order");
        }

        for (std::uint64_t index = 0;
             index < ngc::IPC_EVENT_CAPACITY; ++index) {
            const ngc::ExecutionEvent event = ngc::RequestCompleted{index + 1, true};
            require(ngc::ipcTryPush(region->events, event),
                    "IPC event ring should accept its advertised capacity");
        }
        const ngc::ExecutionEvent eventOverflow =
            ngc::RequestCompleted{1000, true};
        require(!ngc::ipcTryPush(region->events, eventOverflow),
                "IPC event ring should report backpressure when full");

        ngc::SharedLatestValueProducer<ngc::ExecutionSnapshot> writer(region->snapshots);
        ngc::SharedLatestValueConsumer<ngc::ExecutionSnapshot> reader(region->snapshots);
        ngc::ExecutionSnapshot snapshot;
        for (ngc::EpochId epoch = 1; epoch <= 100; ++epoch) {
            snapshot.epoch = epoch;
            writer.publish(snapshot);
        }
        require(reader.consumeLatest(snapshot) && snapshot.epoch == 100 && !reader.consumeLatest(snapshot),
                "delayed IPC reader should receive only the latest executor observation");

        for (std::uint64_t index = 0;
             index < ngc::IPC_REALTIME_TIMING_CAPACITY; ++index) {
            ngc::RealtimeTimingSummary timing;
            timing.firstTick = index + 1;
            require(ngc::ipcTryPush(region->realtimeTiming, timing),
                    "IPC timing ring should accept its advertised capacity");
        }
        ngc::RealtimeTimingSummary timingOverflow;
        timingOverflow.firstTick = 1000;
        require(!ngc::ipcTryPush(
                    region->realtimeTiming, timingOverflow),
                "IPC timing ring should report backpressure when full");
        for (std::uint64_t index = 0;
             index < ngc::IPC_REALTIME_TIMING_CAPACITY; ++index) {
            ngc::RealtimeTimingSummary timing;
            require(ngc::ipcTryPop(region->realtimeTiming, timing),
                    "IPC timing ring should retain every accepted summary");
            require(timing.firstTick == index + 1,
                    "IPC timing ring should preserve FIFO order");
        }
    }

    void testExternalRuntimeExecutesThroughProductionCore(
        const std::filesystem::path &peer) {
        ngc::ExternalExecutorRuntime runtime(configuration(peer));
        runtime.start();
        runtime.start();
        require(runtime.connected(), "external runtime should complete its handshake");
        const auto timing = waitForRealtimeTiming(runtime);
        require(timing.sampleCount != 0
                    && timing.maximumExecutionNanoseconds != 0,
                "external runtime should expose peer servo timing");

        constexpr ngc::EpochId epoch = 17;
        require(runtime.endpoint().trySubmit(ngc::ResetRequest{21, epoch})
                    == ngc::SubmitResult::Submitted,
                "external runtime should submit an executor reset");
        require(waitForRequest(runtime, 21).succeeded,
                "IPC executor should accept its epoch reset");
        require(runtime.endpoint().trySubmit(ngc::EnableRequest{22})
                    == ngc::SubmitResult::Submitted,
                "external runtime should submit an enable request");
        require(waitForRequest(runtime, 22).succeeded,
                "IPC executor should enable through the production core");
        static_cast<void>(waitForSnapshot(runtime, ngc::BackendState::Held));

        const auto chunk = linearChunk(epoch, 23, 0.0, 0.125, 0.03);
        require(runtime.endpoint().tryPublish(chunk)
                    == ngc::PublishResult::Published,
                "external runtime should publish an execution item");
        require(runtime.endpoint().trySubmit(ngc::StartRequest{24, epoch})
                    == ngc::SubmitResult::Submitted,
                "external runtime should start the published epoch");
        require(waitForRequest(runtime, 24).succeeded,
                "IPC executor should start the published epoch");

        const auto accepted = waitForEvent(runtime);
        require(std::get<ngc::ChunkAccepted>(accepted).epoch == epoch
                    && std::get<ngc::ChunkAccepted>(accepted).chunk == chunk.id,
                "IPC executor should accept the exact execution identity");
        const auto marker = waitForEvent(runtime);
        require(std::get<ngc::ExecutionMarkerReached>(marker).marker
                    == chunk.markers[0].id,
                "IPC executor should report a marker from its timed cursor");
        const auto branch = waitForEvent(runtime);
        require(std::get<ngc::BranchSelected>(branch).choice
                    == ngc::BranchChoice::Stop,
                "IPC executor should select the terminal stop branch");
        const auto retired = waitForEvent(runtime);
        require(std::get<ngc::ChunkRetired>(retired).chunk == chunk.id,
                "IPC executor should retire the executed chunk");
        const auto held = waitForEvent(runtime);
        require(std::get<ngc::BackendHeld>(held).reason
                    == ngc::BackendHoldReason::StopBranch,
                "IPC executor should report its terminal held state");
        static_cast<void>(waitForSnapshot(
            runtime, ngc::BackendState::Held, 0.125));

        constexpr ngc::EpochId underrunEpoch = 18;
        require(runtime.endpoint().trySubmit(
                    ngc::ResetRequest{25, underrunEpoch})
                    == ngc::SubmitResult::Submitted,
                "IPC underrun reset should fit");
        require(waitForRequest(runtime, 25).succeeded,
                "IPC underrun reset should succeed");
        require(runtime.endpoint().trySubmit(ngc::EnableRequest{26})
                    == ngc::SubmitResult::Submitted,
                "IPC underrun enable should fit");
        require(waitForRequest(runtime, 26).succeeded,
                "IPC underrun enable should succeed");

        auto requiredChunk = linearChunk(
            underrunEpoch, 27, 0.125, 0.25, 0.03);
        requiredChunk.stopTailPolicy =
            ngc::StopTailPolicy::ContinuationRequired;
        require(runtime.endpoint().tryPublish(requiredChunk)
                    == ngc::PublishResult::Published,
                "IPC required-continuation chunk should fit");
        require(runtime.endpoint().trySubmit(
                    ngc::StartRequest{28, underrunEpoch})
                    == ngc::SubmitResult::Submitted,
                "IPC required-continuation epoch should start");
        require(waitForRequest(runtime, 28).succeeded,
                "IPC required-continuation start should succeed");
        require(std::get<ngc::ChunkAccepted>(waitForEvent(runtime)).chunk
                    == requiredChunk.id,
                "IPC executor should accept the required-continuation chunk");
        static_cast<void>(
            std::get<ngc::ExecutionMarkerReached>(waitForEvent(runtime)));
        require(std::get<ngc::BranchSelected>(waitForEvent(runtime)).choice
                    == ngc::BranchChoice::Stop,
                "IPC underrun should execute the proved stop tail");
        require(std::get<ngc::ChunkRetired>(waitForEvent(runtime)).chunk
                    == requiredChunk.id,
                "IPC underrun should retire the stopped chunk");
        require(std::get<ngc::BackendFault>(waitForEvent(runtime)).code
                    == ngc::PLAN_UNDERRUN_FAULT,
                "IPC underrun should report the dedicated backend fault");
        const auto faulted = waitForSnapshot(
            runtime, ngc::BackendState::Faulted, 0.25);
        require(faulted.faultCode == ngc::PLAN_UNDERRUN_FAULT,
                "IPC underrun should latch its fault in the backend snapshot");

        const auto stopped = runtime.stop();
        const auto repeated = runtime.stop();
        require(stopped && repeated
                    && stopped->state == ngc::BackendState::Faulted
                    && repeated->faultCode == ngc::PLAN_UNDERRUN_FAULT,
                "external runtime did not retain its checked terminal stop result");
        require(!runtime.connected(), "stopped external runtime should disconnect");
        runtime.start();
        require(runtime.connected(), "external runtime should support a fresh restart");
        require(runtime.stop().has_value(),
                "restarted external runtime did not report verified shutdown");
    }

    void testExternalRuntimeSimulatesUdpExchange(
        const std::filesystem::path &peer) {
        auto options = configuration(peer);
        options.peerArguments.push_back(
            "--simulated-udp-response-us");
        options.peerArguments.push_back("50");
        ngc::ExternalExecutorRuntime runtime(std::move(options));
        runtime.start();

        const auto timing = waitForRealtimeTiming(runtime);
        require(timing.sampleCount != 0
                    && timing.maximumExecutionNanoseconds >= 50'000,
                "simulated UDP exchange was not included in peer execution timing");

        static_cast<void>(runtime.stop());
    }

    void testExternalRuntimeReportsUnverifiedSafeShutdown(
        const std::filesystem::path &peer) {
        auto options = configuration(peer);
        options.peerArguments.push_back("--fail-safe-outputs");
        ngc::ExternalExecutorRuntime runtime(std::move(options));
        runtime.start();

        const auto stopped = runtime.stop();
        const auto repeated = runtime.stop();
        require(!stopped && !repeated
                    && stopped.error().reason
                        == ngc::BackendStopFailureReason::SafeOutputsUnverified
                    && stopped.error().faultCode == 0x4950'4301
                    && repeated.error().reason == stopped.error().reason
                    && repeated.error().faultCode == stopped.error().faultCode,
                "external runtime did not preserve an unverified safe-output shutdown result");
    }

    void testExternalRuntimeFeedHoldAndResume(
        const std::filesystem::path &peer) {
        ngc::ExternalExecutorRuntime runtime(configuration(peer));
        runtime.start();

        constexpr ngc::EpochId epoch = 18;
        require(runtime.endpoint().trySubmit(ngc::ResetRequest{41, epoch})
                    == ngc::SubmitResult::Submitted,
                "feed-hold IPC reset should fit");
        require(waitForRequest(runtime, 41).succeeded,
                "feed-hold IPC reset should succeed");
        require(runtime.endpoint().trySubmit(ngc::EnableRequest{42})
                    == ngc::SubmitResult::Submitted,
                "feed-hold IPC enable should fit");
        require(waitForRequest(runtime, 42).succeeded,
                "feed-hold IPC enable should succeed");

        const auto chunk = linearChunk(epoch, 43, 0.0, 10.0, 10.0);
        require(runtime.endpoint().tryPublish(chunk)
                    == ngc::PublishResult::Published,
                "feed-hold IPC chunk should fit");
        require(runtime.endpoint().trySubmit(ngc::StartRequest{44, epoch})
                    == ngc::SubmitResult::Submitted,
                "feed-hold IPC start should fit");
        require(waitForRequest(runtime, 44).succeeded,
                "feed-hold IPC start should succeed");
        const auto accepted = waitForEvent(runtime);
        require(std::get<ngc::ChunkAccepted>(accepted).chunk == chunk.id,
                "feed-hold IPC chunk should activate");
        static_cast<void>(waitForMotionProgress(runtime, 0.1));

        require(runtime.endpoint().trySubmit(ngc::FeedHoldRequest{45})
                    == ngc::SubmitResult::Submitted,
                "IPC feed hold should fit");
        require(waitForRequest(runtime, 45).succeeded,
                "production executor should accept IPC feed hold");
        const auto feedHeld = waitForHeld(
            runtime, ngc::BackendHoldReason::FeedHold);
        require(feedHeld.state.position.x > 0.0
                    && feedHeld.state.position.x < 10.0,
                "IPC feed hold should stop on the active path");

        require(runtime.endpoint().trySubmit(
                    ngc::ResumeRequest{46, epoch})
                    == ngc::SubmitResult::Submitted,
                "IPC resume should fit");
        require(waitForRequest(runtime, 46).succeeded,
                "production executor should resume the held IPC cursor");
        static_cast<void>(waitForMotionProgress(
            runtime, feedHeld.state.position.x + 0.01));
        require(runtime.endpoint().trySubmit(ngc::AbortRequest{47})
                    == ngc::SubmitResult::Submitted,
                "resumed IPC abort should fit");
        require(waitForRequest(runtime, 47).succeeded,
                "resumed IPC motion should accept Abort");
        static_cast<void>(waitForSnapshot(
            runtime, ngc::BackendState::Held));

        static_cast<void>(runtime.stop());
    }

    void testFrontendLossShutdownStopsAndDisables(
        const std::filesystem::path &peer) {
        ngc::ExternalExecutorRuntime runtime(configuration(peer));
        runtime.start();

        constexpr ngc::EpochId epoch = 20;
        require(runtime.endpoint().trySubmit(
                    ngc::ResetRequest{61, epoch})
                    == ngc::SubmitResult::Submitted,
                "frontend-loss reset should fit");
        require(waitForRequest(runtime, 61).succeeded,
                "frontend-loss reset should succeed");
        require(runtime.endpoint().trySubmit(ngc::EnableRequest{62})
                    == ngc::SubmitResult::Submitted,
                "frontend-loss enable should fit");
        require(waitForRequest(runtime, 62).succeeded,
                "frontend-loss enable should succeed");

        const auto chunk = linearChunk(
            epoch, 63, 0.0, 10.0, 10.0);
        require(runtime.endpoint().tryPublish(chunk)
                    == ngc::PublishResult::Published,
                "frontend-loss chunk should fit");
        require(runtime.endpoint().trySubmit(
                    ngc::StartRequest{64, epoch})
                    == ngc::SubmitResult::Submitted,
                "frontend-loss start should fit");
        require(waitForRequest(runtime, 64).succeeded,
                "frontend-loss start should succeed");
        const auto accepted = waitForEvent(runtime);
        require(std::get<ngc::ChunkAccepted>(accepted).chunk
                    == chunk.id,
                "frontend-loss chunk should activate");
        const auto moving = waitForMotionProgress(runtime, 0.1);

        ngc::ExecutorDemandController demand(runtime.endpoint());
        ngc::BackendLifecycleController lifecycle(runtime, demand);
        require(lifecycle.disableAndStop().has_value(),
                "frontend-loss shutdown should converge");
        const auto stopped = runtime.stop();
        require(stopped && stopped->state == ngc::BackendState::Disabled,
                "frontend-loss shutdown should disable the executor");
        require(stopped->commanded.position.x
                    > moving.commanded.position.x
                    && stopped->commanded.position.x < 10.0,
                "frontend-loss shutdown should stop from the current "
                "state before the published target");
        require(std::abs(stopped->commanded.velocity.x) < 1e-12
                    && std::abs(stopped->commanded.acceleration.x)
                        < 1e-12,
                "frontend-loss shutdown should finish at rest");
    }

    void testExternalRuntimeFakesTriggeredJointInput(
        const std::filesystem::path &peer) {
        ngc::ExternalExecutorRuntime runtime(configuration(peer));
        runtime.start();

        constexpr ngc::EpochId epoch = 19;
        require(runtime.endpoint().trySubmit(ngc::ResetRequest{51, epoch})
                    == ngc::SubmitResult::Submitted,
                "triggered-joint IPC reset should fit");
        require(waitForRequest(runtime, 51).succeeded,
                "triggered-joint IPC reset should succeed");
        require(runtime.endpoint().trySubmit(ngc::EnableRequest{52})
                    == ngc::SubmitResult::Submitted,
                "triggered-joint IPC enable should fit");
        require(waitForRequest(runtime, 52).succeeded,
                "triggered-joint IPC enable should succeed");

        ngc::TriggeredJointMove move;
        move.epoch = epoch;
        move.id = 53;
        move.branch = 54;
        move.moveId = 55;
        move.joints = ngc::JointMask{1};
        move.targetMode = ngc::JointTargetMode::Relative;
        move.target[0] = 2.0;
        move.limits.velocity[0] = 2.0;
        move.limits.acceleration[0] = 5.0;
        move.limits.jerk[0] = 100.0;
        require(move.triggers.push({
                    0, 1, ngc::InputCondition::Active,
                }),
                "triggered-joint IPC fixture should fit its input");
        move.triggerRequired = true;

        require(runtime.endpoint().tryPublish(move)
                    == ngc::PublishResult::Published,
                "triggered-joint IPC move should fit");
        require(runtime.endpoint().trySubmit(ngc::StartRequest{56, epoch})
                    == ngc::SubmitResult::Submitted,
                "triggered-joint IPC start should fit");
        require(waitForRequest(runtime, 56).succeeded,
                "triggered-joint IPC start should succeed");

        std::optional<ngc::TriggeredJointMoveCompleted> completed;
        const auto deadline = std::chrono::steady_clock::now() + 3s;
        while (!completed.has_value()
               && std::chrono::steady_clock::now() < deadline) {
            ngc::ExecutionSnapshot snapshot;
            while (runtime.endpoint().tryTakeSnapshot(snapshot)) { }
            ngc::ExecutionEvent event;
            while (runtime.endpoint().tryTakeEvent(event)) {
                if (const auto *result =
                        std::get_if<ngc::TriggeredJointMoveCompleted>(&event)) {
                    completed = *result;
                }
            }
            std::this_thread::sleep_for(1ms);
        }

        require(completed.has_value(),
                "temporary IPC joint input should complete the triggered move");
        require(completed->status == ngc::TriggeredMoveStatus::Triggered
                    && completed->triggeredJoints == ngc::JointMask{1},
                "temporary IPC joint input should report the selected joint");
        require(completed->triggerState.position[0] >= 0.5
                    && completed->stoppedState.position[0]
                        < move.target[0],
                "temporary IPC joint input should trigger 0.5 units after "
                "the relative move starts and stop short of its target");

        static_cast<void>(runtime.stop());
    }

    void homeAndJog(ngc::MachineSessionManager &manager, const ngc::MachineControlAuthority authority, const ngc::MachineConfiguration &configuration) {
        require(manager.home(authority),
                "configured IPC Machine session should accept homing");
        auto homed = manager.snapshot();
        for (auto attempt = 0; attempt < 60'000
             && homed.status != ngc::SimulationStatus::Completed
             && homed.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(1ms);
            homed = manager.snapshot();
        }
        require(homed.status == ngc::SimulationStatus::Completed,
                homed.error.empty()
                    ? "configured IPC Machine homing should complete"
                    : homed.error);
        require(static_cast<std::size_t>(std::popcount(homed.homedJoints))
                    == configuration.joints.size(),
                "configured IPC Machine homing should mark every joint homed");

        const auto xAxis = std::ranges::find(
            configuration.axes, ngc::Machine::Axis::X,
            &ngc::AxisConfiguration::axis);
        require(xAxis != configuration.axes.end(),
                "configured IPC Machine jog should find X");
        const auto xJoint = std::ranges::find(
            configuration.joints, xAxis->joints.front(),
            &ngc::JointConfiguration::id);
        require(xJoint != configuration.joints.end(),
                "configured IPC Machine jog should find the X joint");
        const auto jogLeaseTicks = static_cast<std::uint32_t>(std::ceil(
            configuration.pendant.velocity.leaseDuration
            / configuration.machineExecutor->servoPeriod));
        constexpr ngc::JogId jog = 700;
        const ngc::StartContinuousJogRequest jogRequest {
            .id = 701,
            .jog = jog,
            .target = {
                ngc::JogTargetType::JointGroup,
                ngc::AxisId::X,
                static_cast<ngc::JointMask>(
                    ngc::JointMask {1} << xJoint->id),
            },
            .signedVelocity = -0.5,
            .limits = {
                xAxis->maxVelocity,
                std::min(xAxis->maxAcceleration,
                         configuration.jogging.acceleration),
                std::min(xJoint->maxJerk, configuration.jogging.jerk),
            },
            .stopLimits = {
                xAxis->maxVelocity,
                xAxis->maxAcceleration,
                xJoint->maxJerk,
            },
            .travel = {
                xAxis->minimum,
                xAxis->maximum,
                true,
            },
            .leaseTicks = jogLeaseTicks,
        };
        require(manager.startJog(
                    authority, ngc::ControlRequest {jogRequest}),
                "configured IPC Machine session should accept a post-home jog");
        for (ngc::RequestId request = 702; request < 722; ++request) {
            std::this_thread::sleep_for(5ms);
            if (!manager.renewJog(authority, request, jog)) {
                const auto failed = manager.snapshot();
                require(false, std::format(
                    "configured IPC Machine session should queue post-home jog "
                    "renewal {}, status={}, jogging={}, reason={}, error={}",
                    request, static_cast<int>(failed.status), failed.jogging,
                    failed.lastJogStopReason.has_value()
                        ? static_cast<int>(*failed.lastJogStopReason) : -1,
                    failed.error));
            }
        }
        require(manager.stopJog(authority, 722, jog),
                "configured IPC Machine session should accept the post-home jog stop");
        auto jogged = manager.snapshot();
        for (auto attempt = 0; attempt < 10'000
             && jogged.jogging
             && jogged.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(1ms);
            jogged = manager.snapshot();
        }
        require(jogged.status != ngc::SimulationStatus::Error,
                jogged.error.empty()
                    ? "configured IPC Machine post-home jog should not fail"
                    : jogged.error);
        require(jogged.lastJogStopReason
                    == ngc::JogStopReason::RequestedStop,
                "configured IPC Machine post-home jog should remain leased until stopped");
        require(jogged.machinePosition.x < homed.machinePosition.x,
                "configured IPC Machine post-home jog should move X");
    }

    auto waitForMachine(ngc::MachineSessionManager &manager, auto ready, const std::string_view operation) {
        const auto deadline = std::chrono::steady_clock::now() + 12s;
        for (;;) {
            auto snapshot = manager.snapshot();
            if (ready(snapshot)) {
                return snapshot;
            }
            if (snapshot.status == ngc::SimulationStatus::Error || std::chrono::steady_clock::now() >= deadline) {
                const auto &stats = snapshot.trajectoryPlanning.windows;
                throw std::runtime_error(std::format("{} failed, status {}, X {}, commits {}, supply rests {}, restarts {}, {} {}",
                    operation, static_cast<int>(snapshot.status), snapshot.machinePosition.x, stats.commits,
                    stats.supplyRests, stats.restartActivations, snapshot.trajectoryDriverActivity, snapshot.error));
            }
            std::this_thread::sleep_for(1ms);
        }
    }

    void testSharedMachineManager(const std::filesystem::path &peer) {
        using namespace ngc;
        const auto machine = loadMachineConfiguration(NGC_TEST_DIR "/machine.toml").value();
        std::atomic<bool> starve{true};
        MachineSessionManager manager(SharedMachinePeerForTesting{
            .executable = peer,
            .deferPlanningAfterCommit = [&] { return starve.load(); },
        }, machine);
        const auto authority = manager.selectControlTarget(MachineControlTarget::Machine).value();
        require(manager.powerOn(authority), "shared Machine power on");

        std::string program = "G20 G90 G64 P0.0001\nF60\n";
        for (int i = 1; i <= 1000; ++i) {
            program += std::format("G1 X{:.3f}\n", i * 0.002);
        }
        require(manager.start(authority, {{program, "supply.ngc"}}, {}), "start shared Machine program");
        const auto rest = waitForMachine(manager, [](const auto &s) {
            return s.supplyHeld && s.trajectoryBackendState == BackendState::Held;
        }, "Machine supply rest");
        require(rest.machineActivity == MachineActivity::Program && !rest.simulationDiagnostics && rest.machinePosition.x > 0
            && rest.machinePosition.x < 2 && rest.trajectoryPlanning.windows.supplyRests == 1, "expected partial Machine execution");
        require(manager.feedHold(authority), "queue Feed Hold at supply rest");
        starve = false;
        const auto held = waitForMachine(manager, [](const auto &s) {
            return s.status == SimulationStatus::Paused && s.trajectoryPlanning.windows.operatorHold;
        }, "Machine operator hold");
        require(held.supplyHeld && held.machinePosition.x == rest.machinePosition.x && !held.trajectoryPlanning.windows.restartCommits,
            "operator hold must inhibit restart");
        require(manager.resume(authority), "queue Resume at supply rest");

        const auto completed = [](const auto &s) { return s.status == SimulationStatus::Completed; };
        const auto done = waitForMachine(manager, completed, "Machine recovery");
        const auto &stats = done.trajectoryPlanning.windows;
        require(stats.restartActivations && stats.fence == EpochResult::Completed && !stats.liveTickets && !done.supplyHeld
            && std::abs(done.machinePosition.x - 2) < 1e-8 && done.realtimeTiming && done.realtimeTiming->sampleCount,
            "Machine restart must drain at the programmed endpoint");

        require(manager.start(authority, {{"G90 G64 P0.001\nG1 X2.2 F60\nG38.3 X3.2 F60\n", "<MDI>"}}, {}, true), "shared Machine MDI");
        waitForMachine(manager, [&](const auto &s) {
            return s.machineActivity == MachineActivity::Mdi && s.trajectoryBackendVelocity > 0.01
                && s.trajectoryBackendEpoch > stats.epoch && s.trajectoryBackendEpoch == s.trajectoryPlanning.windows.epoch;
        }, "MDI live snapshot");
        const auto probe = waitForMachine(manager, completed, "MDI probe");
        require(probe.machinePosition.x >= 2.7 && probe.machinePosition.x < 3.2 && probe.trajectoryPlanning.windows.activations
            && probe.trajectoryPlanning.windows.epoch > stats.epoch && probe.trajectoryPlanning.windows.fence == EpochResult::Completed,
            "MDI must hand off to the peer probe and drain its own epoch");
        require(manager.start(authority, {{"G90 G64 P0.001\nG1 X6 F60\n", "stop.ngc"}}, {}), "Machine program after probe");
        waitForMachine(manager, [&](const auto &s) {
            return s.trajectoryPlanning.windows.epoch > probe.trajectoryPlanning.windows.epoch && s.trajectoryBackendVelocity > 0.1;
        }, "shared motion after probe");
        require(manager.stop(authority), "queue Stop during shared motion");
        const auto stopped = waitForMachine(manager, [](const auto &s) { return s.status == SimulationStatus::Stopped; }, "shared Stop");
        require(stopped.trajectoryPlanning.windows.fence == EpochResult::Stopped && !stopped.trajectoryPlanning.windows.liveTickets
            && stopped.machinePosition.x > probe.machinePosition.x && stopped.machinePosition.x < 6 && !stopped.hasActiveMotion,
            "Stop must settle the partial window before power off");

        require(manager.powerOff(authority) && manager.snapshot().powerState == MachinePowerState::Off && manager.powerOn(authority),
            "cycle shared Machine power");
        homeAndJog(manager, authority, machine);
        require(manager.start(authority, {{"G90 G64 P0.001\nG1 X12 F60\n", "after-jog.ngc"}}, {}), "program after service motion");
        const auto after = waitForMachine(manager, completed, "Machine after power cycle");
        require(after.trajectoryPlanning.windows.activations && after.trajectoryPlanning.windows.fence == EpochResult::Completed
            && std::abs(after.machinePosition.x - 12) < 1e-8, "fresh shared connection after service motion");
        require(manager.powerOff(authority), "shared Machine shutdown");
    }

    void testSharedManagerLoss(const std::filesystem::path &peer, const bool pause) {
        using namespace ngc;
        const auto machine = loadMachineConfiguration(NGC_TEST_DIR "/machine.toml").value();
        MachineSessionManager manager(SharedMachinePeerForTesting{.executable = peer, .exitAfterHandshake = 1500ms}, machine);
        const auto authority = manager.selectControlTarget(MachineControlTarget::Machine).value();
        require(manager.powerOn(authority) && manager.start(authority, {{"G90 G64 P0.001\nG1 X5 F60\n", "loss.ngc"}}, {}),
            "start Machine before peer loss");
        waitForMachine(manager, [](const auto &s) {
            return s.trajectoryPlanning.windows.activations && s.trajectoryBackendVelocity > 0.01;
        }, "live Machine window");
        if (pause) {
            require(manager.feedHold(authority), "queue Feed Hold before loss");
            waitForMachine(manager, [](const auto &s) { return s.status == SimulationStatus::Paused; }, "paused Machine");
        }
        const auto lost = waitForMachine(manager, [](const auto &s) {
            return s.powerState == MachinePowerState::Unavailable && s.status == SimulationStatus::Error;
        }, "Machine peer loss");
        require(lost.machineActivity == MachineActivity::Unavailable && !lost.trajectoryPlanning.windows.fence
            && !manager.resume(authority) && !manager.resetBackendFault(authority) && !manager.powerOff(authority)
            && !manager.powerOn(authority) && manager.snapshot().powerState == MachinePowerState::Unavailable,
            "peer loss must be terminal without a successful fence");
        manager.join();
        const auto terminal = manager.snapshot();
        require(terminal.powerState == MachinePowerState::Unavailable && !terminal.hasActiveMotion
            && terminal.programOperation == ProgramOperationPresentation::Failed, "final snapshot must preserve peer loss after join");
    }

    void testWorkerPeerLoss(const std::filesystem::path &peer) {
        using namespace ngc;
        std::atomic<bool> cancelled{false};
        const auto machine = loadMachineConfiguration(NGC_TEST_DIR "/machine.toml").value();
        MachineSessionManager manager(SharedMachinePeerForTesting{
            .executable = peer,
            .exitAfterHandshake = 1500ms,
            .worker = {true, [&](WindowFailureScope, bool, const std::atomic<bool> &stop) {
                const auto deadline = std::chrono::steady_clock::now() + 5s;
                while (!stop.load() && std::chrono::steady_clock::now() < deadline) {
                    std::this_thread::sleep_for(1ms);
                }
                cancelled = stop.load();
            }}
        }, machine);
        const auto authority = manager.selectControlTarget(MachineControlTarget::Machine).value();
        require(manager.powerOn(authority) && manager.start(authority, {{"G90 G64 P0.001\nG1 X5 F60\n", "loss.ngc"}}, {}),
            "start worker before peer loss");
        const auto lost = waitForMachine(manager, [](const auto &s) {
            return s.powerState == MachinePowerState::Unavailable && s.status == SimulationStatus::Error;
        }, "worker peer loss");
        manager.join();
        require(cancelled && !lost.trajectoryPlanning.windows.fence && !lost.trajectoryPlanning.windows.liveTickets
            && !lost.trajectoryPlanning.windows.commits && !manager.powerOn(authority)
            && manager.snapshot().powerState == MachinePowerState::Unavailable, "peer loss cancels and joins private solve");
    }

    void testConfiguredMachineSessionRunsThroughIpcExecutor(
        const std::filesystem::path &peer,
        const bool realtime) {
        auto configuration = ngc::loadMachineConfiguration(NGC_TEST_DIR "/machine.toml");
        require(configuration.has_value(),
                configuration ? "" : configuration.error());
        require(configuration->machineExecutor.has_value(),
                "IPC test machine configuration should enable Machine");
        configuration->machineExecutor->executable =
            std::filesystem::absolute(peer).lexically_normal();
        auto ordinaryBackendConfiguration =
            std::optional<std::filesystem::path>{};
        if (!realtime) {
            ordinaryBackendConfiguration =
                std::filesystem::temp_directory_path()
                / "ngc-ipc-test-peer-ordinary.toml";
            std::ofstream file(
                *ordinaryBackendConfiguration,
                std::ios::binary | std::ios::trunc);
            file << "[runtime]\nlock_memory = false\n";
            require(
                static_cast<bool>(file),
                "could not write the ordinary IPC test-peer "
                "configuration");
            configuration->machineExecutor->backendConfiguration =
                *ordinaryBackendConfiguration;
        } else {
            configuration->machineExecutor->backendConfiguration =
                std::filesystem::absolute(
                    NGC_TEST_DIR "/ipc_test_peer.toml").lexically_normal();
        }

        ngc::MachineSessionManager manager(*configuration);
        const auto initial = manager.state();
        require(initial.simulationAvailable && initial.machineAvailable,
                "configured IPC test peer should expose Simulation and Machine");
        auto machineAuthority =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(machineAuthority.has_value(),
                machineAuthority ? "" : machineAuthority.error());
        const auto temporaryToolStore =
            std::filesystem::temp_directory_path()
            / "ngc_ipc_real_session_tools.txt";
        const auto temporaryParameterStore =
            std::filesystem::temp_directory_path()
            / "ngc_ipc_real_session_parameters.var";
        std::error_code cleanupError;
        std::filesystem::remove(temporaryToolStore, cleanupError);
        cleanupError.clear();
        std::filesystem::remove(temporaryParameterStore, cleanupError);
        require(manager.setToolTableStorePath(
                    *machineAuthority, temporaryToolStore).has_value()
                    && manager.setPersistentParameterStorePath(
                        *machineAuthority,
                        temporaryParameterStore).has_value(),
                "configured IPC Machine test should isolate persistent stores");
        require(manager.powerOn(*machineAuthority),
                "configured IPC Machine session should power on");
        const auto powered = manager.snapshot();
        require(powered.powerState == ngc::MachinePowerState::On
                    && !powered.simulationDiagnostics.has_value(),
                "IPC Machine session should be powered without mock diagnostics");

        homeAndJog(manager, *machineAuthority, *configuration);

        auto simulationAuthority =
            manager.simulateFromMachine(*machineAuthority);
        require(simulationAuthority.has_value(),
                simulationAuthority
                    ? ""
                    : std::format(
                        "configured IPC Machine homing checkpoint failed: {}",
                        simulationAuthority.error()));
        require(manager.powerOff(*simulationAuthority),
                "homing-derived Simulation should power off");
        auto simulationOff = manager.snapshot();
        for (auto attempt = 0; attempt < 10'000
             && simulationOff.powerState != ngc::MachinePowerState::Off
             && simulationOff.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(1ms);
            simulationOff = manager.snapshot();
        }
        require(simulationOff.powerState == ngc::MachinePowerState::Off,
                simulationOff.error.empty()
                    ? "homing-derived Simulation should finish powering off"
                    : simulationOff.error);
        machineAuthority =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(machineAuthority.has_value(),
                machineAuthority ? "" : machineAuthority.error());

        require(manager.start(
                    *machineAuthority,
                    {{"G1 F120 X10\n", "ipc-machine-feed-hold.ngc"}},
                    {}),
                "configured IPC Machine session should accept feed-hold motion");
        auto moving = manager.snapshot();
        for (auto attempt = 0; attempt < 10'000
             && moving.trajectoryBackendVelocity <= 0.01
             && moving.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(1ms);
            moving = manager.snapshot();
        }
        require(moving.status != ngc::SimulationStatus::Error
                    && moving.trajectoryBackendVelocity > 0.01,
                moving.error.empty()
                    ? "configured IPC Machine motion should begin before Feed Hold"
                    : moving.error);
        require(manager.feedHold(*machineAuthority),
                "configured IPC Machine motion should accept Feed Hold");
        auto feedHeld = manager.snapshot();
        for (auto attempt = 0; attempt < 10'000
             && feedHeld.status != ngc::SimulationStatus::Paused
             && feedHeld.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(1ms);
            feedHeld = manager.snapshot();
        }
        require(feedHeld.status == ngc::SimulationStatus::Paused,
                feedHeld.error.empty()
                    ? "configured IPC Machine Feed Hold should reach Paused"
                    : feedHeld.error);
        require(manager.stop(*machineAuthority),
                "configured IPC Machine Feed Hold should accept Stop");
        auto stopped = manager.snapshot();
        for (auto attempt = 0; attempt < 10'000
             && stopped.status != ngc::SimulationStatus::Stopped
             && stopped.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(1ms);
            stopped = manager.snapshot();
        }
        require(stopped.status == ngc::SimulationStatus::Stopped,
                stopped.error.empty()
                    ? "configured IPC Machine controlled Stop should complete"
                    : stopped.error);
        require(stopped.realtimeTiming.has_value()
                    && stopped.realtimeTiming->sampleCount != 0,
                "configured IPC Machine snapshot should expose executor timing");
        simulationAuthority = manager.simulateFromMachine(*machineAuthority);
        require(simulationAuthority.has_value(),
                simulationAuthority
                    ? ""
                    : std::format(
                        "configured IPC Machine stopped checkpoint failed: {}",
                        simulationAuthority.error()));
        require(manager.powerOff(*simulationAuthority),
                "stopped checkpoint Simulation should power off");
        simulationOff = manager.snapshot();
        for (auto attempt = 0; attempt < 10'000
             && simulationOff.powerState != ngc::MachinePowerState::Off
             && simulationOff.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(1ms);
            simulationOff = manager.snapshot();
        }
        require(simulationOff.powerState == ngc::MachinePowerState::Off,
                simulationOff.error.empty()
                    ? "stopped checkpoint Simulation should finish powering off"
                    : simulationOff.error);
        machineAuthority =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(machineAuthority.has_value(),
                machineAuthority ? "" : machineAuthority.error());

        require(manager.start(
                    *machineAuthority,
                    {{"G0 X0.01\n", "ipc-machine-session.ngc"}},
                    {}),
                "configured IPC Machine session should accept a program");
        auto completed = manager.snapshot();
        for (auto attempt = 0; attempt < 10'000
             && completed.status != ngc::SimulationStatus::Completed
             && completed.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(1ms);
            completed = manager.snapshot();
        }
        require(completed.status == ngc::SimulationStatus::Completed,
                completed.error.empty()
                    ? "configured IPC Machine program should complete"
                    : completed.error);
        require(std::abs(completed.machinePosition.x - 0.01) < 1e-9,
                std::format(
                    "configured IPC Machine program should report its executed "
                    "position, got {}", completed.machinePosition.x));

        require(manager.start(
                    *machineAuthority,
                    {{"G38.3 F60 X2\n", "ipc-machine-probe.ngc"}},
                    {}),
                "configured IPC Machine session should accept a probe");
        completed = manager.snapshot();
        for (auto attempt = 0; attempt < 10'000
             && completed.status != ngc::SimulationStatus::Completed
             && completed.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(1ms);
            completed = manager.snapshot();
        }
        require(completed.status == ngc::SimulationStatus::Completed,
                completed.error.empty()
                    ? "configured IPC Machine probe should complete"
                    : completed.error);
        require(completed.machinePosition.x >= 1.5
                    && completed.machinePosition.x < 2.0,
                std::format(
                    "temporary IPC probe input should trigger 0.5 inches "
                    "before the target and stop short of it, got {}",
                    completed.machinePosition.x));

        constexpr std::string_view toolChange = R"NGC(
sub _tool_change[#tool_number] {
    print["tool change: probing tool ", #tool_number]
    G90
    G49
    G20
    G53 G0 Z#5163
    alert["Install tool ", #tool_number, ", then press Resume"]
    M0
    return 1
}
)NGC";
        ngc::ToolTable tools;
        tools.set(2, {
            .number = 2,
            .x = 0.0,
            .y = 0.0,
            .z = 2.0,
            .a = 0.0,
            .b = 0.0,
            .c = 0.0,
            .diameter = 0.25,
            .comment = "IPC tool-change fixture",
        });
        require(manager.setToolTable(*machineAuthority, tools),
                "configured IPC Machine session should accept its tool table");
        require(manager.start(
                    *machineAuthority,
                    {
                        {std::string(toolChange), "autoload/tool_change.ngc"},
                        {"T2 M6\n", "ipc-machine-tool-change.ngc"},
                    },
                    tools, true),
                "configured IPC Machine session should accept a tool change");
        auto paused = manager.snapshot();
        for (auto attempt = 0; attempt < 10'000
             && paused.status != ngc::SimulationStatus::Paused
             && paused.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(1ms);
            paused = manager.snapshot();
        }
        require(paused.status == ngc::SimulationStatus::Paused,
                paused.error.empty()
                    ? std::format(
                        "configured IPC Machine tool change should reach M0; "
                        "operation {} driver '{}'",
                        static_cast<int>(paused.programOperation),
                        paused.trajectoryDriverActivity)
                    : paused.error);
        require(paused.operatorAlert
                    == "Install tool 2, then press Resume",
                "configured IPC Machine tool change should publish its operator alert");
        require(manager.resume(*machineAuthority),
                "configured IPC Machine tool change should accept Resume");
        completed = manager.snapshot();
        for (auto attempt = 0; attempt < 10'000
             && completed.status != ngc::SimulationStatus::Completed
             && completed.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(1ms);
            completed = manager.snapshot();
        }
        require(completed.status == ngc::SimulationStatus::Completed,
                completed.error.empty()
                    ? "resumed IPC Machine tool change should complete"
                    : completed.error);
        require(manager.powerOff(*machineAuthority),
                "configured IPC Machine session should power off");
        manager.join();
        cleanupError.clear();
        std::filesystem::remove(temporaryToolStore, cleanupError);
        cleanupError.clear();
        std::filesystem::remove(temporaryParameterStore, cleanupError);
        if (ordinaryBackendConfiguration.has_value()) {
            cleanupError.clear();
            std::filesystem::remove(
                *ordinaryBackendConfiguration, cleanupError);
        }
    }

    void testExternalRuntimeRejectsStaleHandshake(
        const std::filesystem::path &peer) {
        auto options = configuration(peer);
        ++options.peerExpectedIdentity.authorityGeneration;
        ngc::ExternalExecutorRuntime runtime(std::move(options));

        auto rejected = false;
        try {
            runtime.start();
        } catch (const std::runtime_error &) {
            rejected = true;
        }
        require(rejected, "stale authority handshake should fail startup");
        require(runtime.lastRejection()
                    == ngc::IpcRejection::AuthorityGeneration,
                "stale authority handshake should retain its rejection reason");
    }

    void testExternalRuntimeRejectsConfigurationMismatch(
        const std::filesystem::path &peer) {
        const auto alternateMachine =
            std::filesystem::temp_directory_path()
            / "ngc-ipc-alternate-machine.toml";
        std::error_code error;
        std::filesystem::copy_file(
            NGC_TEST_DIR "/machine.toml", alternateMachine,
            std::filesystem::copy_options::overwrite_existing,
            error);
        require(!error,
                "could not create alternate IPC machine configuration");
        {
            std::ofstream file(
                alternateMachine,
                std::ios::binary | std::ios::app);
            file << "\n# fingerprint mismatch\n";
            require(static_cast<bool>(file),
                    "could not modify alternate IPC machine configuration");
        }

        auto options = configuration(peer);
        options.peerArguments = {
            "--machine-configuration",
            alternateMachine.string(),
            "--non-realtime",
        };
        ngc::ExternalExecutorRuntime runtime(std::move(options));

        auto rejected = false;
        try {
            runtime.start();
        } catch (const std::runtime_error &) {
            rejected = true;
        }
        require(rejected,
                "different executor configuration should fail IPC startup");
        require(runtime.lastRejection()
                    == ngc::IpcRejection::ConfigurationFingerprint,
                "configuration mismatch should retain its rejection reason");

        error.clear();
        std::filesystem::remove(alternateMachine, error);
    }

    void testExternalRuntimeRejectsInvalidExecutorConfiguration(
        const std::filesystem::path &peer) {
        auto options = configuration(peer);
        options.peerArguments = {
            "--machine-configuration",
            std::filesystem::absolute(
                "missing_ipc_machine_configuration.toml").string(),
        };
        ngc::ExternalExecutorRuntime runtime(std::move(options));

        auto rejected = false;
        try {
            runtime.start();
        } catch (const std::runtime_error &) {
            rejected = true;
        }
        require(rejected,
                "invalid executor configuration should fail IPC startup");
        require(!runtime.connected(),
                "invalid executor configuration should not advertise readiness");
    }

    void testExternalRuntimeReportsBackpressure(
        const std::filesystem::path &peer) {
        auto options = configuration(peer);
        options.peerArguments.push_back("--no-consume");
        ngc::ExternalExecutorRuntime runtime(std::move(options));
        runtime.start();

        require(runtime.endpoint().tryPublish(ngc::PlanChunk{})
                    == ngc::PublishResult::Invalid,
                "external runtime accepted an invalid execution item");

        for (std::uint64_t index = 0;
             index < ngc::IPC_EXECUTION_CAPACITY; ++index) {
            const auto chunk = linearChunk(
                1, index + 1, 0.0, 0.01, 0.01);
            require(runtime.endpoint().tryPublish(chunk)
                        == ngc::PublishResult::Published,
                    "non-consuming IPC peer should expose every bounded slot");
        }
        const auto overflow =
            linearChunk(1, 100, 0.0, 0.01, 0.01);
        require(runtime.endpoint().tryPublish(overflow)
                    == ngc::PublishResult::Full,
                "full IPC execution ring should report backpressure");

        for (std::uint64_t index = 0;
             index < ngc::IPC_CONTROL_CAPACITY; ++index) {
            require(runtime.endpoint().trySubmit(ngc::EnableRequest{index + 1})
                        == ngc::SubmitResult::Submitted,
                    "non-consuming IPC peer should expose every control slot");
        }
        require(runtime.endpoint().trySubmit(ngc::EnableRequest{100})
                    == ngc::SubmitResult::Full,
                "full IPC control ring should report backpressure");
        static_cast<void>(runtime.stop());
    }

    void testPeerLossAndInterruptedEpochRefusal(
        const std::filesystem::path &peer) {
        auto options = configuration(peer);
        options.peerArguments.insert(
            options.peerArguments.end(),
            {"--exit-after-controls", "1"});
        ngc::ExternalExecutorRuntime runtime(std::move(options));
        runtime.start();
        require(runtime.endpoint().trySubmit(ngc::StartRequest{41, 9})
                    == ngc::SubmitResult::Submitted,
                "start request should reach the IPC peer");
        const auto completed = waitForEvent(runtime);
        require(std::get<ngc::RequestCompleted>(completed).request == 41,
                "peer should acknowledge start before exiting");

        const auto loss = waitForEvent(runtime);
        require(std::holds_alternative<ngc::BackendUnavailable>(loss),
                "peer death should become bounded backend unavailability");
        require(runtime.endpoint().tryPublish(ngc::PlanChunk{})
                    == ngc::PublishResult::Invalid,
                "peer death should reject later execution publication");

        static_cast<void>(runtime.stop());
        runtime.start();
        require(runtime.endpoint().trySubmit(ngc::ResumeRequest{42, 9})
                    == ngc::SubmitResult::Submitted,
                "interrupted resume refusal should be reported as a completion");
        const auto refused = waitForEvent(runtime);
        require(std::get<ngc::RequestCompleted>(refused).request == 42
                    && !std::get<ngc::RequestCompleted>(refused).succeeded,
                "an interrupted epoch must not resume after peer restart");
        static_cast<void>(runtime.stop());
    }

    void testPeerLossMakesMachineSessionTerminallyUnavailable(
        const std::filesystem::path &peer) {
        auto options = configuration(peer);
        options.peerArguments.insert(
            options.peerArguments.end(),
            {"--exit-after-controls", "1"});
        ngc::ExternalExecutorRuntime runtime(std::move(options));
        ngc::MachineSession session(
            ngc::Machine::Unit::Inch,
            ngc::InterpretationMode::MachineRun,
            runtime, {});
        require(session.powerOn(),
                "Machine session should power on before the peer-loss fixture exits");
        require(runtime.endpoint().trySubmit(ngc::EnableRequest{91})
                    == ngc::SubmitResult::Submitted,
                "peer-loss fixture should accept its exit-triggering control");

        ngc::ExecutionEvent event;
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        auto unavailable = false;
        while (!unavailable && std::chrono::steady_clock::now() < deadline) {
            if (runtime.endpoint().tryTakeEvent(event)) {
                unavailable = std::holds_alternative<ngc::BackendUnavailable>(event);
            } else {
                std::this_thread::sleep_for(1ms);
            }
        }
        require(unavailable,
                "external peer loss should publish backend unavailability");

        session.unavailable();
        require(session.coordinator().powerState()
                    == ngc::MachinePowerState::Unavailable
                    && session.coordinator().activity()
                        == ngc::MachineActivity::Unavailable,
                "peer loss should place the Machine session in terminal Unavailable state");
        require(!session.resetBackendFault().has_value(),
                "Unavailable Machine session must reject live-backend Reset");
        require(!session.powerOn() && !session.powerOff(),
                "Unavailable Machine session must reject further power transitions");
        require(!session.queueProgram(ngc::StartProgram{
                    .programs = {{"G0 X1\n", "unavailable.ngc"}},
                }),
                "Unavailable Machine session must reject motion admission");
    }

    void testInterruptedStaging(bool emergency) {
        using namespace ngc;
        using namespace ngc::window_transport;
        using Status = Pool::Status;
        auto region = std::make_unique<IpcSharedRegion>();
        initializeIpcSharedRegion(*region, identity(), 42, {{17, Mode::Shared, 0.001}});
        auto &wire = region->windows;
        HostedExecutorRuntimeConfiguration config{};
        config.windowSession = 17;
        HostedExecutorRuntime runtime(config);
        runtime.attachEmergencyStopControl(region->emergencyStop);
        auto &core = runtime.endpoint();
        PeerBridge windows(core, wire, region->offer, TrajectoryLimits{});
        IpcExecutorBridge bridge(*region, runtime, core, nullptr, &windows);
        SharedLatestValueProducer<ExecutorDemand> demand(region->demand);
        SharedLatestValueConsumer<ExecutionSnapshot> snapshots(region->snapshots);
        SharedLatestValueConsumer<WindowSnapshot> observations(wire.snapshots);
        const auto service = [&] {
            bridge.service(true);
            require(!bridge.failed(), "interrupted bridge failed");
        };
        Sequence request = 0;
        const auto post = [&](auto operation) {
            require(ipcTryPush(wire.requests, {17, ++request, 1, 0, 0, operation}), "hosted request");
            service();
        };
        const auto reply = [&](Status status) {
            Ordered<Reply> record;
            require(ipcTryPop(wire.replies, record) && record.value.request == request && record.value.status == status, "hosted reply");

            return record.value.handle;
        };

        post(Registration{0});
        reply(Status::Ok);
        demand.publish({1, 1, ExecutorDemandMode::Run});
        post(Enter{});
        require(runtime.advanceServiceMotionPeriod() == 1, "hosted tick");
        service();
        reply(Status::Ok);
        post(Reserve{{1, 1, Pool::Entry::Initial, 0, 0}, 8, 0, {}, {}, {}, 0});
        const auto handle = reply(Status::Ok);
        auto packet = std::make_unique<Upload>();
        packet->handle = handle;
        for (unsigned i = 0; i < 8; ++i) {
            packet->index = i;
            auto &chunk = packet->chunk;
            chunk = linearChunk(1, i + 1, 0, 0, 0.01);
            chunk.predecessorBranch = i;
            chunk.branch = chunk.id;
            chunk.normalMotion[0].degree = ExecutionPolynomialDegree::Quintic;
            chunk.stopTail[0].id += 8;
            chunk.stopTailPolicy = i == 7 ? StopTailPolicy::StopAllowed : StopTailPolicy::ContinuationRequired;
            require(ipcTryPush(wire.uploads, *packet), "hosted upload");
        }
        post(Finish{handle, 8, false});
        // Inject legacy output pressure after entry. No control transaction
        // is legal during window ownership.
        for (unsigned i = 0; i < IPC_EVENT_CAPACITY; ++i) {
            require(ipcTryPush(region->events, ExecutionEvent{ChunkRejected{9, i}}), "fill legacy outputs");
        }
        if (emergency) {
            EmergencyStopInterface(region->emergencyStop).request(EmergencyStopSource::Gui);
        } else {
            demand.publish({2, 1, ExecutorDemandMode::Disabled});
            service();
        }
        require(runtime.advanceServiceMotionPeriod() == 1, "hosted tick");
        service();
        ExecutionSnapshot snapshot;
        WindowSnapshot observation;
        const auto state = emergency ? BackendState::Faulted : BackendState::Disabled;
        require(ipcPending(wire.uploads) && !ipcPending(wire.replies) && snapshots.consumeLatest(snapshot)
            && observations.consumeLatest(observation) && snapshot.state == state && observation.execution.state == state
            && core.outputState().safeOutputsRequired, "protection or observation blocked behind Finish");
        Ordered<ExecutionEpochFence> seal;
        require(ipcTryPop(wire.fences, seal) && seal.value.result == (emergency ? EpochResult::Faulted : EpochResult::Disabled)
            && !seal.through.routes && !seal.through.dispositions, "interrupted transfer earned motion credit");
        for (unsigned i = 0; i < 8; ++i) {
            service();
        }
        require(reply(Status::Stale) == handle && !wire.returns.acquire(17, handle), "sealed writer released before cancel");
        post(Finish{handle, 8, true});
        require(reply(Status::Ok) == handle && wire.returns.acquire(17, handle) && !wire.returns.acquire(17, handle)
            && !ipcPending(wire.routes) && !ipcPending(wire.dispositions), "private return under pressure");
        ExecutionEvent event;
        for (unsigned i = 0; i < IPC_EVENT_CAPACITY; ++i) {
            require(ipcTryPop(region->events, event) && std::get<ChunkRejected>(event).chunk == i, "legacy event overwritten");
        }
        service();
        if (emergency) {
            require(seal.through.legacy == 1 && ipcTryPop(region->events, event)
                && std::get<BackendFault>(event).code == EMERGENCY_STOP_FAULT, "pending fault missing from fence");
        }
        windows.quiesce();
        require(windows.drained(), "interrupted writer leaked");
    }

    void testWindowHandshake(const std::filesystem::path &peer) {
        using namespace ngc;
        HostedExecutorRuntimeConfiguration host;
        host.realtime.realtimeEnabled = true;
        host.realtime.realtimePriority = 1;
        host.realtime.realtimeCpu = CPU_SETSIZE;
        HostedExecutorRuntime hosted(host);
        bool rejected = false;
        try {
            hosted.start();
        } catch (const std::runtime_error &) {
            rejected = true;
        }
        require(rejected && !hosted.stop() && !hosted.stop(), "failed host setup cannot verify shutdown");

        for (const bool stale : {false, true}) {
            auto options = configuration(peer);
            options.mode = window_transport::Mode::Shared;
            if (stale) {
                options.peerArguments.insert(options.peerArguments.end(), {"--connection", "99"});
            } else {
                options.servoPeriod *= 2;
            }
            ExternalExecutorRuntime runtime(std::move(options));
            try {
                runtime.start();
            } catch (const std::runtime_error &) {
                require(runtime.lastRejection() == IpcRejection::WindowContract && !runtime.connected(),
                    "peer must reject an incompatible connection before Running");
                require(!runtime.stop() && !runtime.stop(), "failed handshake cannot verify shutdown");
                continue;
            }
            throw std::runtime_error("peer accepted an incompatible window contract");
        }

        ExternalExecutorRuntime legacy(configuration(peer));
        legacy.start();
        require(!legacy.endpoint().planningWindows() && legacy.stop(), "legacy must remain the default");
    }

    void testWindowStopOvertakesLegacy(const std::filesystem::path &peer) {
        using namespace ngc;
        auto options = configuration(peer);
        options.mode = window_transport::Mode::Shared;
        ExternalExecutorRuntime runtime(std::move(options));
        auto &backend = runtime.endpoint();
        ExecutorDemandController demand(backend);
        BackendLifecycleController lifecycle(runtime, demand);
        require(lifecycle.startAndEnable(1).has_value(), "power for interrupted ingress");
        auto &windows = *backend.planningWindows();
        const auto serviceUntil = [&](auto done) {
            const auto deadline = std::chrono::steady_clock::now() + 2s;
            while (std::chrono::steady_clock::now() < deadline) {
                ExecutionEvent event;
                while (backend.tryTakeEvent(event)) {
                    require(!std::holds_alternative<ChunkRejected>(event) && !std::holds_alternative<BackendUnavailable>(event),
                        "abandoned ingress must not inject a rejection or invalidate the connection");
                }
                require(windows.serviceFrontend(), "service interrupted ingress");
                if (done()) {
                    return;
                }
                std::this_thread::sleep_for(200us);
            }
            throw std::runtime_error("interrupted legacy ingress blocked the next epoch");
        };
        for (EpochId epoch : {1, 2}) {
            require(windows.registerEpoch(epoch, demand.lastGeneration()), "register before Stop");
            serviceUntil([&] { return windows.registrationStatus() == PlanningWindowPool::Status::Ok; });
            require(backend.trySubmit(EnableRequest{epoch}) == SubmitResult::Full, "registered service control entered IPC");
            require(demand.request(epoch, ExecutorDemandMode::Run), "Run registered epoch");
            const auto waitForDemand = [&] {
                ExecutionSnapshot snapshot;
                const auto deadline = std::chrono::steady_clock::now() + 2s;
                while (std::chrono::steady_clock::now() < deadline) {
                    if (backend.tryTakeSnapshot(snapshot) && snapshot.acknowledgedDemandGeneration == demand.lastGeneration()) {
                        require(snapshot.demandAccepted, "demand rejected");
                        return;
                    }
                    std::this_thread::sleep_for(200us);
                }
                throw std::runtime_error("demand did not bypass window service");
            };
            waitForDemand();
            require(demand.request(epoch, ExecutorDemandMode::Stop), "Stop registered epoch");
            waitForDemand();
            if (epoch == 1) {
                // The frontend has not acquired the seal. Model a delayed
                // item reaching the host after independent protective demand.
                require(backend.tryPublish(linearChunk(epoch, 1, 0, 0.1, 0.1)) == PublishResult::Published,
                    "late legacy ingress must reach the wire");
            }
            ExecutionEpochFence fence;
            serviceUntil([&] { return windows.pollFence(fence); });
            require(fence.epoch == epoch && fence.result == EpochResult::Stopped && !fence.partial.chunk
                && windows.deliveryDrained(), "stopped epoch drain");
        }
        require(lifecycle.disableAndStop().has_value(), "shutdown after interrupted ingress");
    }

    // These direct Machine cases spawn exactly one child on the calling thread.
    // Inspect the running peer independently of the configuration handshake.
    void checkRealtimePeer(const std::filesystem::path &host) {
        const auto policy = ngc::loadBackendRuntimeHostConfiguration(host);
        require(policy && policy->realtimeEnabled && policy->lockMemory && policy->realtimeCpu < CPU_SETSIZE,
            "shared RT verification requires a valid FIFO CPU, priority and locked memory");
        std::ifstream children("/proc/thread-self/children");
        pid_t peer = 0;
        pid_t other = 0;
        require((children >> peer) && peer > 0 && !(children >> other), "expected one Machine peer");
        const auto root = std::filesystem::path("/proc") / std::to_string(peer);
        std::ifstream status(root / "status");
        std::string line;
        std::size_t locked = 0;
        while (std::getline(status, line)) {
            if (line.starts_with("VmLck:")) {
                locked = std::stoull(line.substr(6));
            }
        }
        require(locked >= sizeof(ngc::IpcSharedRegion) / 1024, "Machine peer memory is not locked");

        int servos = 0;
        for (const auto &entry : std::filesystem::directory_iterator(root / "task")) {
            const auto tid = std::stoi(entry.path().filename().string());
            cpu_set_t mask{};
            sched_param parameters{};
            const int scheduler = sched_getscheduler(tid);
            require(scheduler >= 0 && sched_getaffinity(tid, sizeof(mask), &mask) == 0, "cannot inspect peer scheduling");
            if (scheduler == SCHED_FIFO) {
                require(tid != peer && CPU_COUNT(&mask) == 1 && CPU_ISSET(policy->realtimeCpu, &mask)
                    && sched_getparam(tid, &parameters) == 0 && parameters.sched_priority == policy->realtimePriority,
                    "wrong servo affinity or FIFO priority");
                ++servos;
            } else {
                require(!CPU_ISSET(policy->realtimeCpu, &mask), "peer housekeeping shares the servo CPU");
            }
        }
        require(servos == 1, "expected one FIFO servo thread");
        std::cout << std::format("Peer {} locked {} KiB, FIFO {} on CPU {}\n", peer, locked, policy->realtimePriority, policy->realtimeCpu);
    }

    ngc::RealtimeTimingSummary readRealtimeTiming(ngc::ExternalExecutorRuntime &runtime) {
        ngc::RealtimeTimingSummary total;
        const auto consume = [&](const ngc::RealtimeTimingSummary &summary) {
            require(summary.sampleCount && summary.firstTick == total.lastTick + 1
                && summary.lastTick == total.lastTick + summary.sampleCount, "missing peer timing samples");
            ngc::mergeRealtimeTiming(total, summary);
        };
        ngc::RealtimeTimingSummary summary;
        while (runtime.tryTakeRealtimeTiming(summary)) {
            consume(summary);
        }
        // Include the reporting interval containing the last motion tick.
        consume(waitForRealtimeTiming(runtime));
        std::cout << std::format("{} ticks, max wake {} ns, max execution {} ns, min slack {} ns at tick {}, {} misses, {} skipped\n",
            total.sampleCount, total.maximumWakeLatenessNanoseconds, total.maximumExecutionNanoseconds,
            total.minimumDeadlineSlackNanoseconds, total.worstTick, total.missedDeadlines, total.skippedPeriods);
        require(!total.failedPublications && !total.ioFaultCode, "RT timing publication or I/O fault");

        return total;
    }

    void checkRealtimeTiming(ngc::ExternalExecutorRuntime &runtime) {
        const auto total = readRealtimeTiming(runtime);
        require(!total.missedDeadlines && !total.skippedPeriods && total.minimumDeadlineSlackNanoseconds >= 0, "unclean shared RT execution");
    }

    void testWindowSession(const std::filesystem::path &peer, const std::filesystem::path &host = {}) {
        using namespace ngc;
        const auto machine = loadMachineConfiguration(NGC_TEST_DIR "/machine.toml").value();
        auto options = configuration(peer, host);
        options.mode = window_transport::Mode::Shared;
        ExternalExecutorRuntime runtime(std::move(options));
        MachineSession session(machine.unit, InterpretationMode::MachineRun, runtime, machine.trajectory);
        auto &backend = runtime.endpoint();
        for (int cycle = 0; cycle < 2; ++cycle) {
            require(session.powerOn(), "power on shared Machine session");
            if (!host.empty()) {
                checkRealtimePeer(host);
            }
            auto *windows = backend.planningWindows();
            require(windows && windows->referencePeriod() == machine.machineExecutor->servoPeriod, "missing shared endpoint");
            ExecutionSnapshot snapshot;
            for (const auto activity : {MachineActivity::Program, MachineActivity::Mdi}) {
                session.presentationTracker().reset();
                const auto program = activity == MachineActivity::Program
                    ? "G20 G90 G64 P0.001\nG0 X0.1\nG1 X0.2 F60\nM0\nG0 X0.3\nM2\n"
                    : "G20 G90 G64 P0.001\nG1 X0.4 F60\nM2\n";
                const auto epoch = session.beginExecutionEpoch(StartProgram{.programs = {{program, "ipc.ngc"}}, .activity = activity},
                    snapshot.commanded.position);
                require(epoch && session.driver().registering(), "Machine registration must start pending");
                bool paused = false;
                bool done = false;
                const auto deadline = std::chrono::steady_clock::now() + 5s;
                while (!done && std::chrono::steady_clock::now() < deadline) {
                    backend.tryTakeSnapshot(snapshot);
                    const auto result = session.serviceProgramOperation(snapshot, false, 64, [] { return true; },
                        [](auto update) { update(); }, [](const auto &, const auto &, const auto &, auto) { });
                    if (result.update.error) {
                        throw std::runtime_error(*result.update.error);
                    }
                    if (result.update.state == ProgramOperationState::Paused && !paused) {
                        require(windows->ownership() == WindowOwnership::Legacy && session.coordinator().commands().tryPush(Resume{}),
                            "M0 waits for ordered return to legacy");
                        paused = true;
                    }
                    done = result.update.state == ProgramOperationState::Completed;
                    std::this_thread::sleep_for(200us);
                }
                const auto &stats = session.driver().planningDiagnostics().windows;
                require(done && stats.epoch == *epoch && stats.terminalRests && stats.fence == EpochResult::Completed
                    && windows->deliveryDrained() && paused == (activity == MachineActivity::Program)
                    && std::abs(snapshot.commanded.position.x - (paused ? 0.3 : 0.4)) < 1e-8, "Machine epoch did not finish and drain");
                (void)session.finishExecutionEpoch(ExecutionEpochOutcome::Completed);
            }
            if (!host.empty()) {
                checkRealtimeTiming(runtime);
            }
            require(session.powerOff() && !backend.planningWindows(), "shared Machine shutdown");
        }
    }

    class PeerTestPipe {
        int m_pipe[2]{};

    public:
        PeerTestPipe(ngc::ExternalExecutorRuntimeConfiguration &options, const char *option) {
            require(pipe2(m_pipe, O_NONBLOCK) == 0, "create window observer pipe");
            options.peerArguments.insert(options.peerArguments.end(), {option, std::to_string(m_pipe[1])});
        }

        PeerTestPipe(const PeerTestPipe &) = delete;
        PeerTestPipe &operator=(const PeerTestPipe &) = delete;

        ~PeerTestPipe() {
            close(m_pipe[0]);
            close(m_pipe[1]);
        }

        int reader() const { return m_pipe[0]; }
    };

    // Inspect atomic counters and stable published records. The runtime remains the sole
    // consumer of every ring, return cell and snapshot mailbox.
    class WindowObserver {
        PeerTestPipe m_pipe;
        ngc::ipc_detail::SharedMemory m_memory;

    public:
        explicit WindowObserver(ngc::ExternalExecutorRuntimeConfiguration &options) : m_pipe(options, "--window-observer-pipe") { }

        bool capture(char &kind) const {
            return read(m_pipe.reader(), &kind, 1) == 1;
        }

        const std::string &name() const { return m_memory.name(); }

        const ngc::IpcSharedRegion &afterHandshake() {
            char name[256];
            const auto size = read(m_pipe.reader(), name, sizeof(name));
            require(size > 0 && size < static_cast<ssize_t>(sizeof(name)), "missing peer mapping after handshake");
            m_memory = ngc::ipc_detail::SharedMemory::open(std::string(name, size), sizeof(ngc::IpcSharedRegion));
            auto &region = *static_cast<ngc::IpcSharedRegion *>(m_memory.data());
            require(region.frontendProcessId == ngc::ipc_detail::currentProcessId() && region.peerProcessId > 1
                && ngc::ipcConnectionState(region) == ngc::IpcConnectionState::Running, "expected live Machine mapping");

            return region;
        }
    };

    template<typename T>
    auto observed(const T &value) {
        return std::atomic_ref(value).load(std::memory_order_acquire);
    }

    // Read only while the sole producer cannot reuse this record. The frontend
    // controls request publication and leaves pending peer replies unconsumed.
    template<typename T, std::size_t N>
    T lastPublished(const ngc::IpcRingStorage<T, N> &ring) {
        const auto head = observed(ring.head);
        T record;
        std::memcpy(&record, ring.values[head ? head - 1 : N].data(), sizeof(record));

        return record;
    }

    void waitForWindow(auto ready, std::string_view message) {
        const auto deadline = std::chrono::steady_clock::now() + 8s;
        while (!ready()) {
            require(std::chrono::steady_clock::now() < deadline, message);
            std::this_thread::sleep_for(200us);
        }
    }

    enum class WindowCase {
        BeforeLatch, AfterLatch, ProtectedShutdown, FailedRest, CapturedFenceLoss,
        FrontendLoss, PrivateStop, SubmittedStop, Pressure, Recovery, Failure, Stop, MovingStop, DeadlineMiss, Loss,
        StopAckFirst, DrainFirst, LossBeforeStop, BlockedLoss, LossAfterSeal
    };

    void testWindowDriver(const std::filesystem::path &peer, WindowCase scenario,
            const std::filesystem::path &host = {}, int supervisor = -1) {
        using namespace ngc;
        auto options = configuration(peer, host);
        options.mode = window_transport::Mode::Shared;
        std::optional<PeerTestPipe> deadlinePipe;
        if (scenario == WindowCase::DeadlineMiss) {
            deadlinePipe.emplace(options, "--deadline-test-pipe");
        }
        std::optional<WindowObserver> observer;
        const bool partial = scenario == WindowCase::FrontendLoss || scenario == WindowCase::PrivateStop;
        const bool submitted = scenario == WindowCase::SubmittedStop;
        const bool protection = scenario == WindowCase::BeforeLatch || scenario == WindowCase::AfterLatch
            || scenario == WindowCase::ProtectedShutdown || scenario == WindowCase::FailedRest || scenario == WindowCase::CapturedFenceLoss;
        if (scenario == WindowCase::BeforeLatch) {
            options.peerArguments.push_back("--delay-latch-until-stop");
        } else if (scenario == WindowCase::CapturedFenceLoss) {
            options.peerArguments.push_back("--delay-failed-fence");
        }
        if (protection || partial || submitted || scenario == WindowCase::StopAckFirst || scenario == WindowCase::DrainFirst
                || scenario == WindowCase::LossBeforeStop || scenario == WindowCase::BlockedLoss || scenario == WindowCase::LossAfterSeal) {
            observer.emplace(options);
        }
        if (scenario == WindowCase::Loss) {
            options.peerArguments.insert(options.peerArguments.end(), {"--exit-after-handshake-ms", "150"});
        }
        ExternalExecutorRuntime runtime(std::move(options));
        auto &backend = runtime.endpoint();
        ExecutorDemandController demand(backend);
        BackendLifecycleController lifecycle(runtime, demand);
        const auto enabled = lifecycle.startAndEnable(1);
        require(enabled.has_value(), enabled ? "" : enabled.error());
        if (!host.empty()) {
            checkRealtimePeer(host);
        }
        PreparedGeometryForwardChannel forward;
        GeometryFeedbackChannel feedback;
        std::atomic<bool> cancelled{false};
        const auto limits = loadMachineConfiguration(NGC_TEST_DIR "/machine.toml")->trajectory;
        const auto *regionView = observer ? &observer->afterHandshake() : nullptr;
        const bool pressure = scenario == WindowCase::Pressure || observer.has_value();
        const unsigned lines = pressure ? 1100 : 8;
        const double distance = pressure ? 0.0005 : 0.15;
        PreparedTrajectoryExecutionDriver driver(backend, demand, forward, feedback, cancelled, limits, pressure ? lines : 2);
        SessionCommandQueue commands;
        ProgramExecutionController controller(demand, driver, commands);
        require(driver.begin() && driver.registering(), "pending IPC registration");
        controller.begin(1);
        GeometrySequence sequence = 0;
        const auto send = [&](auto message) {
            message.epoch = 1;
            message.sequence = ++sequence;
            require(forward.tryPush(std::make_unique<PreparedStreamMessage>(std::move(message))), "queue prepared Machine stream");
        };
        PreparedGeometrySlice slice{};
        slice.chain = 1;
        for (unsigned i = 1; i <= lines; ++i) {
            const position_t from{distance * (i - 1), 0, 0, 0, 0, 0};
            PreparedCommandRecord line;
            line.id = i;
            line.command = MoveLine{from, {distance * i, 0, 0, 0, 0, 0}, 60};
            line.metadata.pathMode = ExecutablePathMode::Continuous;
            line.metadata.pathTolerance = 0.001;
            auto geometry = prepareContinuousGeometry(std::array{line}, 0.001, from).value();
            geometry.pieces.front().id = i;
            slice.commands.push_back(line);
            slice.pieces.push_back(geometry.pieces.front());
            slice.nominalDuration += distance;
            if (!pressure || i == lines) {
                send(std::move(slice));
                slice = {};
                slice.chain = 1;
            }
        }
        send(PreparedContinuousEnd{.chain = 1});
        send(PreparedProgramEnd{});

        ExecutionSnapshot snapshot;
        PreparedCommandId activated = 0;
        PreparedCommandId completed = 0;
        ChunkId lastChunk = 0;
        bool lost = false;
        bool interrupted = false;
        unsigned deadlineFaults = 0;
        const auto &stats = driver.planningDiagnostics().windows;
        const auto deadline = std::chrono::steady_clock::now() + 12s;
        const auto serviceOrdered = [&] {
            driver.serviceBackend([&](const ExecutionEvent &event) {
                lost |= std::holds_alternative<BackendUnavailable>(event);
                if (deadlinePipe && std::holds_alternative<BackendFault>(event)) {
                    require(std::get<BackendFault>(event).code == PRODUCTION_EXECUTOR_DEADLINE_MISS_FAULT, "unexpected RT fault");
                    ++deadlineFaults;
                }
                controller.observeBackendEvent(event);
            }, [&](const SelectedExecutionEffect &effect) {
                if (effect.entered) {
                    require(lastChunk < effect.entered->id, "Machine physical ID reuse");
                    lastChunk = effect.entered->id;
                }
                if (effect.activated) {
                    require(effect.activated == ++activated, "Machine activation order");
                }
                if (effect.completed) {
                    require(effect.completed > completed && effect.completed <= activated, "Machine completion order");
                    completed = effect.completed;
                }
            }, controller.stopRequested());
            controller.observeDriverState();
        };

        const auto requestStop = [&] {
            require(commands.tryPush(Stop{}), "queue independent Stop");
            controller.service(snapshot, false);
            require(demand.mode() == ExecutorDemandMode::Stop, "Stop must bypass ordered delivery");
        };
        const auto acknowledgeStop = [&] {
            waitForWindow([&] {
                backend.tryTakeSnapshot(snapshot);
                controller.service(snapshot, false);

                return controller.stoppedPosition().has_value();
            }, "stationary Stop acknowledgement");
        };

        const auto interruptPrivate = [&] {
            const auto &wire = regionView->windows;
            waitForWindow([&] { return observed(wire.uploads.tail) == 1; }, "peer consumed first private packet");
            const auto request = lastPublished(wire.requests);
            const auto *reserve = std::get_if<window_transport::Reserve>(&request.operation);
            const auto handle = lastPublished(wire.replies).value.handle;
            require(reserve && reserve->normal > 1 && observed(wire.uploads.head) == 1 && stats.liveTickets == 1
                && wire.returns.valid(request.session, handle), "expected one partial private window");
            const auto &cell = wire.returns.cells[handle.slot];
            require(!observed(cell.released) && !stats.commits && !stats.cancellations, "private writer released early");
            if (scenario == WindowCase::FrontendLoss) {
                const auto &name = observer->name();
                require(write(supervisor, name.data(), name.size()) == static_cast<ssize_t>(name.size()), "notify supervisor");
                pause();
                _exit(2);
            }

            requestStop();
            acknowledgeStop();
            require(controller.active() && !driver.epochDrained() && stats.liveTickets == 1, "Stop cannot release pending publication");
            require(!observed(cell.released) && controller.stoppedPosition()->x == 0, "Stop cannot return private storage");
            serviceOrdered();
            const auto cancel = lastPublished(wire.requests);
            const auto *finish = std::get_if<window_transport::Finish>(&cancel.operation);
            require(finish && finish->cancel && finish->uploadedThrough == 1 && finish->handle == handle, "cancel exact private upload");
            waitForWindow([&] {
                return observed(cell.released) == handle.generation && observed(wire.replies.head) != observed(wire.replies.tail);
            }, "private return before cancellation delivery");
            const auto reply = lastPublished(wire.replies).value;
            require(reply.request == cancel.request && reply.status == PlanningWindowPool::Status::Ok && reply.handle == handle
                && !observed(cell.acquired) && stats.liveTickets == 1 && !stats.cancellations && controller.active(), "pending private acknowledgement");
            waitForWindow([&] {
                serviceOrdered();

                return !controller.active();
            }, "private cancellation drain");
            require(controller.state() == ProgramExecutionState::StopComplete && driver.epochDrained() && stats.fence == EpochResult::Stopped
                && stats.cancellations == 1 && !stats.commits && !stats.liveTickets && observed(cell.acquired) == handle.generation
                && !observed(wire.dispositions.head) && !observed(wire.routes.head) && !activated && !completed, "private Stop without execution credit");
            require(lifecycle.disableAndStop().has_value(), "shutdown after private Stop");
        };

        const auto losePeer = [&] {
            const auto pid = static_cast<pid_t>(regionView->peerProcessId);
            siginfo_t info{};
            require(pid > 1 && waitid(P_PID, pid, &info, WEXITED | WNOHANG | WNOWAIT) == 0 && !info.si_pid,
                "expected live test child");
            require(kill(pid, SIGKILL) == 0, "terminate blocked test peer");
            waitForWindow([&] { return !runtime.connected(); }, "blocked peer exit");
            serviceOrdered();
            require(scenario == WindowCase::CapturedFenceLoss ? completed == lines : completed < lines, "unexpected progress on peer loss");
            require(lost && controller.state() == ProgramExecutionState::Error && !driver.epochFence() && !driver.epochDrained()
                && !backend.planningWindows()->deliveryDrained() && !runtime.stop(),
                "lost peer cannot settle blocked delivery");
        };

        const auto interruptProtection = [&] {
            const auto &wire = regionView->windows;
            const bool early = scenario == WindowCase::BeforeLatch;
            const bool stop = early || scenario == WindowCase::AfterLatch;
            const bool blocked = scenario == WindowCase::CapturedFenceLoss;
            const auto awaitCapture = [&](char expected) {
                char kind{};
                waitForWindow([&] { return observer->capture(kind); }, "peer capture notification");
                require(kind == expected, "wrong peer capture point");
            };

            // Accumulate more effects than the wire can hold. Freeze a live
            // cursor so neither an unread latch nor a slow reader can lose it.
            waitForWindow([&] {
                backend.tryTakeSnapshot(snapshot);

                return snapshot.commanded.position.x >= 0.06 && snapshot.activeChunk && snapshot.commanded.velocity.x > 0;
            }, "moving terminal route");
            require(commands.tryPush(FeedHold{}), "hold entered route");
            waitForWindow([&] {
                backend.tryTakeSnapshot(snapshot);
                controller.service(snapshot, false);

                return controller.state() == ProgramExecutionState::Paused;
            }, "suspend selected route");
            const auto held = snapshot.commanded.position.x;
            waitForWindow([&] {
                return (observed(wire.routes.head) + 1) % wire.routes.values.size() == observed(wire.routes.tail);
            }, "route pressure before failure");
            const auto active = lastPublished(wire.dispositions).value;
            const auto &cell = wire.returns.cells.at(active.handle.slot);
            require(snapshot.activeChunk && held < lines * distance && active.status == PlanningWindowPool::Status::Activated
                && stats.liveTickets == 1 && !observed(cell.released) && !observed(wire.fences.head), "held route still owns storage");
            send(PreparedFailure{.error = "Machine preparation failed"});
            cancelled.store(true);
            serviceOrdered();
            require(observed(wire.failures.head) == 1 && !stats.latchedFailures, "independent failure submission");
            const auto request = lastPublished(wire.failures);
            require(request.request && request.target.epoch == 1 && request.target.scope == WindowFailureScope::Epoch, "stream failure identity");

            if (early) {
                awaitCapture('L');
                require(!observed(wire.failureReplies.head) && !driver.protectedFailure(), "latch must still be private");
                requestStop();
                acknowledgeStop();
            }
            waitForWindow([&] { return observed(wire.failureReplies.head) != 0; }, "wire latch");
            // Two replies fit without wrap and no frontend read has run.
            window_transport::Ordered<WindowFailureReply> latch;
            std::memcpy(&latch, wire.failureReplies.values[0].data(), sizeof(latch));
            require(latch.value.status == WindowFailureStatus::Latched && latch.value.request == request.request
                && latch.value.epoch == 1 && latch.value.window == active.id.window && latch.value.commanded.position.x == held
                && latch.through.routes > 64 && latch.through.dispositions == 2 && !latch.through.failures, "latch dependencies");
            if (!early) {
                serviceOrdered();
                require(!stats.latchedFailures && !driver.protectedFailure(), "latch overtook earlier route effects");
                waitForWindow([&] {
                    serviceOrdered();

                    return stats.latchedFailures == 1;
                }, "ordered failure acknowledgement");
                require(driver.protectedFailure() == "Machine preparation failed" && stats.liveTickets == 1
                    && !observed(cell.released) && !observed(wire.fences.head) && !stats.failedRests, "latch cannot finish a held route");
                require(commands.tryPush(Resume{}), "resume protected route");
                waitForWindow([&] {
                    backend.tryTakeSnapshot(snapshot);
                    controller.service(snapshot, false);

                    return snapshot.demandedMode == ExecutorDemandMode::Run && snapshot.demandAccepted
                        && snapshot.acknowledgedDemandGeneration == demand.lastGeneration() && snapshot.activeChunk
                        && snapshot.commanded.position.x > held + 0.05 && snapshot.commanded.velocity.x > 0;
                }, "protected motion after Resume");
                if (scenario == WindowCase::ProtectedShutdown) {
                    const auto result = runtime.stop();
                    require(result && result->state == BackendState::Disabled && !result->faultCode
                        && result->commanded.position.x >= snapshot.commanded.position.x && result->commanded.position.x < lines * distance
                        && !result->commanded.velocity.length() && !result->commanded.acceleration.length()
                        && static_cast<IpcConnectionState>(observed(regionView->connectionState)) == IpcConnectionState::PeerStopped, "checked shutdown during protection");
                    require(observed(cell.released) == active.handle.generation && !observed(cell.acquired)
                        && stats.liveTickets == 1 && !driver.epochFence() && !driver.epochDrained() && !driver.failedPosition()
                        && !stats.failedRests && completed < lines, "shutdown cannot settle protected execution");
                    return;
                }
                if (stop) {
                    requestStop();
                    acknowledgeStop();
                }
            }

            if (blocked) {
                awaitCapture('F');
            }
            waitForWindow([&] {
                return observed(wire.failureReplies.head) == 2 && observed(wire.dispositions.head) == 3
                    && observed(cell.released) == active.handle.generation && (blocked || observed(wire.fences.head));
            }, "terminal failure reply, retirement and return");
            const auto terminal = lastPublished(wire.failureReplies);
            const auto retired = lastPublished(wire.dispositions);
            require(terminal.value.status == (stop ? WindowFailureStatus::Interrupted : WindowFailureStatus::AtRest)
                && terminal.value.request == request.request && terminal.value.epoch == 1 && terminal.value.window == active.id.window
                && terminal.through.covers(latch.through) && terminal.through.failures == 1 && terminal.through.dispositions == (stop ? 2 : 3),
                "terminal failure dependencies");
            require(retired.value.handle == active.handle && retired.value.id == active.id && retired.value.status == PlanningWindowPool::Status::Retired
                && retired.through.dispositions == 2 && retired.through.failures == (stop ? 2 : 1)
                && retired.through.routes == terminal.through.routes && retired.through.covers(latch.through) && !observed(cell.acquired) && stats.liveTickets == 1
                && !driver.epochDrained() && controller.active(), "storage return cannot settle disposition");
            if (blocked) {
                // Drain even the verified rest and handoff. Only the captured
                // seal is missing when the child disappears.
                waitForWindow([&] {
                    serviceOrdered();

                    return driver.failedPosition().has_value();
                }, "failed rest while forwarding is blocked");
                require(!observed(wire.fences.head) && !backend.planningWindows()->sealed() && !driver.epochFence()
                    && !driver.epochDrained() && controller.active() && !controller.stoppedPosition() && !stats.liveTickets
                    && stats.failedRests == 1 && driver.failedRequest() == request.request && completed == lines
                    && observed(cell.acquired) == active.handle.generation, "failed rest cannot replace captured fence");
                losePeer();
                return;
            }
            const auto fence = lastPublished(wire.fences);
            require(fence.value.session == active.handle.session && fence.value.epoch == 1 && fence.value.generation == demand.lastGeneration()
                && fence.value.result == (stop ? EpochResult::Stopped : EpochResult::PlanningFailed)
                && fence.value.failureRequest == (stop ? 0 : request.request) && fence.through.covers(terminal.through)
                && fence.through.covers(retired.through) && fence.through.failures == 2 && fence.through.dispositions == 3,
                "epoch fence must cover both replies and retirement");
            serviceOrdered();
            require(observed(cell.acquired) == active.handle.generation && backend.planningWindows()->sealed() && !driver.epochFence()
                && stats.liveTickets == 1 && !stats.failedRests && !stats.interruptedFailures, "return and seal must precede failure delivery");
            waitForWindow([&] {
                serviceOrdered();
                if (driver.epochFence()) {
                    require(!stats.liveTickets && stats.interruptedFailures + stats.failedRests == 1, "fence overtook failure settlement");
                }

                return driver.epochDrained();
            }, "protected operation drain");
            require(stats.latchedFailures == 1 && !stats.staleFailures && !stats.liveTickets && stats.fence == fence.value.result
                && controller.stoppedPosition() && !controller.active() && backend.planningWindows()->ownership() == WindowOwnership::Legacy,
                "protected operation ownership release");
            if (stop) {
                require(stats.interruptedFailures == 1 && !stats.failedRests && !driver.failedPosition() && completed < lines
                    && controller.state() == ProgramExecutionState::StopComplete && controller.stoppedPosition()->x < lines * distance
                    && (early ? controller.stoppedPosition()->x == held : controller.stoppedPosition()->x > held), "Stop overrides protected completion");
            } else {
                require(!stats.interruptedFailures && stats.failedRests == 1 && driver.failedRequest() == request.request
                    && controller.error() == "Machine preparation failed" && completed == lines && activated == lines
                    && controller.stoppedPosition()->x == terminal.value.commanded.position.x
                    && std::abs(controller.stoppedPosition()->x - lines * distance) < 1e-8, "verified failed rest");
            }
            require(lifecycle.disableAndStop().has_value(), "shutdown after failure drain");
        };

        const auto interruptBlockedDelivery = [&] {
            const auto &region = *regionView;
            const auto &wire = region.windows;
            const auto full = [&] {
                return (observed(wire.routes.head) + 1) % wire.routes.values.size() == observed(wire.routes.tail);
            };
            const window_transport::ReturnCell *returned = nullptr;
            waitForWindow([&] {
                for (const auto &cell : wire.returns.cells) {
                    if (observed(cell.released)) {
                        returned = &cell;
                    }
                }

                return full() && returned;
            }, "route pressure and independent storage release");
            require(!observed(returned->acquired) && stats.liveTickets && !driver.epochFence(), "premature ticket settlement");

            require(observed(wire.fences.head) == observed(wire.fences.tail), "unexpected fence before Stop");
            if (scenario == WindowCase::LossBeforeStop) {
                losePeer();
                return;
            }

            if (submitted) {
                const auto request = lastPublished(wire.requests);
                const auto &finish = std::get<window_transport::Finish>(request.operation);
                waitForWindow([&] { return observed(wire.dispositions.head) == 3; }, "submitted retirement");
                const auto final = lastPublished(wire.dispositions);
                const auto reply = lastPublished(wire.replies).value;
                require(!finish.cancel && finish.uploadedThrough > 8 && reply.request == request.request && reply.handle == finish.handle
                    && reply.status == PlanningWindowPool::Status::Ok && observed(wire.replies.head) != observed(wire.replies.tail)
                    && returned == &wire.returns.cells.at(finish.handle.slot) && observed(returned->released) == finish.handle.generation
                    && final.value.handle == finish.handle && final.value.status == PlanningWindowPool::Status::Retired
                    && final.through.routes > 64 && !observed(wire.dispositions.tail) && !stats.commits && !activated && !completed,
                    "submitted Finish must still own all pending dispositions");
            }
            requestStop();
            waitForWindow([&] {
                return observed(wire.fences.head) != observed(wire.fences.tail);
            }, "peer must forward fence despite blocked route");
            require(full() && !driver.epochFence() && controller.active(), "wire fence cannot release operation");

            if (scenario == WindowCase::BlockedLoss) {
                losePeer();
                return;
            }

            if (scenario == WindowCase::StopAckFirst || submitted) {
                acknowledgeStop();
                require(controller.active() && full() && !driver.epochDrained(), "Stop acknowledgement cannot bypass delivery");
            }
            serviceOrdered();
            require(observed(returned->acquired) == observed(returned->released) && backend.planningWindows()->sealed()
                && !driver.epochFence() && stats.liveTickets && completed < lines, "return and seal must precede logical retirement");
            if (submitted) {
                require(stats.commits == 1 && !stats.cancellations && !stats.admissions && !activated && !completed,
                    "Finish must settle before admission and selected effects");
            }
            if (scenario == WindowCase::LossAfterSeal) {
                losePeer();
                return;
            }

            waitForWindow([&] {
                serviceOrdered();
                if (submitted && completed < lines) {
                    require(stats.liveTickets == 1 && !driver.epochFence() && controller.active(), "retirement overtook selected effects");
                }

                return driver.epochDrained();
            }, "ordered Stop drain");
            if (scenario == WindowCase::DrainFirst) {
                require(controller.active() && !controller.stoppedPosition(), "drain cannot replace stationary acknowledgement");
                acknowledgeStop();
                controller.observeDriverState();
            }
            require(controller.state() == ProgramExecutionState::StopComplete && controller.stoppedPosition() && stats.fence == EpochResult::Stopped
                && !stats.liveTickets && completed == lines && activated == lines && stats.commits == 1
                && stats.admissions == 1 && stats.activations == 1 && !stats.cancellations && !stats.revocations && !stats.rejections
                && std::abs(controller.stoppedPosition()->x - lines * distance) < 1e-8, "joined Stop under route pressure");
            require(lifecycle.disableAndStop().has_value(), "shutdown after pressured Stop");
        };

        while (controller.active() && !lost && std::chrono::steady_clock::now() < deadline) {
            backend.tryTakeSnapshot(snapshot);
            controller.service(snapshot, false);
            serviceOrdered();
            if (controller.active() && !controller.stopRequested() && !lost) {
                driver.pumpOne([](const MachineCommand &, const ExecutionItem &) { });
            }
            if (partial && observed(regionView->windows.uploads.head)) {
                interruptPrivate();
                return;
            }
            if (submitted && stats.reservations && std::holds_alternative<window_transport::Finish>(lastPublished(regionView->windows.requests).operation)) {
                interruptBlockedDelivery();
                return;
            }
            if (!interrupted && scenario == WindowCase::Stop && driver.hasPendingPublication()) {
                require(commands.tryPush(Stop{}), "Stop pending publication");
                interrupted = true;
            } else if (!interrupted && stats.enteredChunks) {
                if (!host.empty()) {
                    require(backend.planningWindows()->ownership() == WindowOwnership::Windows, "expected active shared ownership");
                }
                if (protection) {
                    interruptProtection();
                    return;
                }
                if (deadlinePipe) {
                    interrupted = snapshot.state == BackendState::Running && snapshot.commanded.velocity.x > 0
                        && snapshot.commanded.position.x > 0 && snapshot.commanded.position.x < ipc_test::DELAY_AT_X;
                    std::this_thread::sleep_for(200us);
                    continue;
                }
                if (scenario == WindowCase::MovingStop) {
                    if (snapshot.commanded.velocity.x <= 0.01) {
                        std::this_thread::sleep_for(200us);
                        continue;
                    }
                    require(commands.tryPush(Stop{}), "Stop moving shared window");
                } else if (pressure || scenario == WindowCase::Recovery) {
                    // Stop consuming every ordered channel. Only the ordinary
                    // snapshot mailbox remains active while the peer runs.
                    const auto until = std::chrono::steady_clock::now() + 8s;
                    while (std::chrono::steady_clock::now() < until) {
                        if (backend.tryTakeSnapshot(snapshot) && snapshot.commanded.position.x > 0
                                && snapshot.commanded.velocity.x == 0 && snapshot.commanded.acceleration.x == 0) {
                            break;
                        }
                        std::this_thread::sleep_for(1ms);
                    }
                    require(snapshot.commanded.position.x > 0 && snapshot.commanded.velocity.x == 0
                        && !driver.epochDrained() && completed < lines, std::format("withheld effects at x {}, v {}, state {}, fault {}, completed {}, chunks {}, duration {}", snapshot.commanded.position.x, snapshot.commanded.velocity.x, static_cast<int>(snapshot.state), snapshot.faultCode, completed, stats.enteredChunks, stats.normalSeconds));
                    if (observer) {
                        interruptBlockedDelivery();
                        return;
                    }
                } else if (scenario == WindowCase::Failure) {
                    send(PreparedFailure{.error = "Machine preparation failed"});
                    cancelled.store(true);
                }
                interrupted = true;
            }
            std::this_thread::sleep_for(200us);
        }
        require(!partial && !submitted, "missed publication interruption");
        if (scenario == WindowCase::Loss) {
            require(lost && stats.enteredChunks && !driver.epochDrained() && !backend.planningWindows()->deliveryDrained() && !runtime.stop(),
                "lost Machine peer cannot report drain or verified shutdown");
            return;
        }
        if (controller.active() || !interrupted || !driver.epochDrained() || stats.liveTickets) {
            throw std::runtime_error(std::format("Machine window case {} did not drain, {} / {} / {}", static_cast<int>(scenario),
                driver.activity(), driver.error().value_or(""), controller.error().value_or("")));
        }
        if (deadlinePipe) {
            require(!lost && deadlineFaults == 1 && controller.state() == ProgramExecutionState::Error
                && driver.state() == PreparedDriverState::Error && !controller.stoppedPosition() && !driver.failedPosition()
                && activated == 1 && !completed && stats.fence == EpochResult::Faulted && driver.epochFence()->epoch == 1,
                "deadline fault must abandon the interrupted command and drain a faulted epoch");
            require(stats.epoch == 1 && stats.activations == 1 && !stats.terminalRests && !stats.supplyRests && !stats.failedRests
                && backend.planningWindows()->ownership() == WindowOwnership::Legacy && backend.planningWindows()->deliveryDrained(),
                "deadline fault did not release window ownership");

            const auto timing = readRealtimeTiming(runtime);
            require(timing.missedDeadlines == 1 && timing.maximumConsecutiveMisses == 1
                && timing.maximumExecutionNanoseconds >= ipc_test::DELAY_NANOSECONDS && timing.minimumDeadlineSlackNanoseconds < 0
                && timing.skippedPeriods >= 3 && timing.skippedPeriods == 1 + static_cast<std::uint64_t>(-timing.minimumDeadlineSlackNanoseconds) / 1'000'000,
                "expected a single multi-period deadline miss");
            waitForWindow([&] { return backend.tryTakeSnapshot(snapshot); }, "missing post-fault snapshot");
            require(snapshot.state == BackendState::Faulted
                && snapshot.faultCode == PRODUCTION_EXECUTOR_DEADLINE_MISS_FAULT, "deadline fault did not remain latched");
            const auto stopped = runtime.stop();
            require(stopped && stopped->state == BackendState::Faulted && stopped->faultCode == PRODUCTION_EXECUTOR_DEADLINE_MISS_FAULT
                && stopped->commanded.position.x == snapshot.commanded.position.x && !backend.planningWindows(), "checked faulted shutdown");

            ipc_test::DeadlineObservation record;
            require(read(deadlinePipe->reader(), &record, sizeof(record)) == sizeof(record), "missing deadline test observations");
            require(!record.delayFailed && record.delayedTick == timing.worstTick && record.movingX >= ipc_test::DELAY_AT_X && record.movingX < distance
                && record.movingX == snapshot.commanded.position.x, "deadline miss did not match moving output");
            require(record.firstSafeTick == record.delayedTick && !record.unsafeOrMoved && record.samples > record.delayedTick
                && record.subsequentOutputs == record.samples - record.delayedTick + 1 && record.shutdownAcknowledged,
                "expected immediate safe outputs, no catch-up motion and separate shutdown acknowledgement");
            std::cout << std::format("Delayed tick {}, safe output tick {}, X {}, {} later ticks, fault {:#x}, faulted fence drained, shutdown acknowledged\n",
                record.delayedTick, record.firstSafeTick, record.movingX, record.samples - record.delayedTick, snapshot.faultCode);

            return;
        }
        if (pressure) {
            require(completed == lines && activated == lines && stats.markers > 64 && stats.enteredChunks > 8 && stats.commits == 1
                && stats.fence == EpochResult::Completed, std::format("Machine pressure, {} chunks, {} markers, {} commits", stats.enteredChunks, stats.markers, stats.commits));
        } else if (scenario == WindowCase::Recovery) {
            require(stats.supplyRests && stats.restartActivations && completed == 8 && activated == 8
                && stats.fence == EpochResult::Completed && std::abs(snapshot.commanded.position.x - 1.2) < 1e-8, "Machine supply recovery");
        } else if (scenario == WindowCase::Failure) {
            require(stats.failedRests == 1 && stats.fence == EpochResult::PlanningFailed && completed < 8
                && controller.error() == "Machine preparation failed" && controller.stoppedPosition()
                && controller.stoppedPosition()->x == snapshot.commanded.position.x, "Machine protected failure");
        } else if (scenario == WindowCase::MovingStop) {
            require(controller.state() == ProgramExecutionState::StopComplete && stats.fence == EpochResult::Stopped
                && controller.stoppedPosition() && controller.stoppedPosition()->x > 0 && controller.stoppedPosition()->x < 1.2
                && completed < lines && snapshot.commanded.velocity.x == 0, "moving Stop must fence at partial rest");
        } else {
            require(controller.state() == ProgramExecutionState::StopComplete && !activated && !completed, "Stop cannot credit pending publication");
        }
        if (!host.empty()) {
            require(stats.epoch == 1 && backend.planningWindows()->ownership() == WindowOwnership::Legacy
                && backend.planningWindows()->deliveryDrained(), "RT epoch did not return ownership and drain");
            checkRealtimeTiming(runtime);
        }
        require(lifecycle.disableAndStop().has_value(), "Machine window shutdown");
    }

    void testFrontendLoss(const std::filesystem::path &peer) {
        using namespace ngc;
        require(prctl(PR_SET_CHILD_SUBREAPER, 1) == 0, "adopt orphaned test peer");
        int ready[2];
        require(pipe2(ready, O_CLOEXEC) == 0, "create disposable frontend pipe");
        const auto frontend = fork();
        require(frontend >= 0, "fork disposable frontend");
        if (!frontend) {
            close(ready[0]);
            try {
                testWindowDriver(peer, WindowCase::FrontendLoss, {}, ready[1]);
            } catch (const std::exception &error) {
                std::cerr << error.what() << '\n';
            }
            _exit(1);
        }

        close(ready[1]);
        pollfd notice{ready[0], POLLIN, 0};
        char name[256]{};
        const auto size = poll(&notice, 1, 15000) == 1 ? read(ready[0], name, sizeof(name) - 1) : -1;
        close(ready[0]);
        const auto reap = [](pid_t pid) {
            int status = 0;
            waitForWindow([&] {
                const auto result = waitpid(pid, &status, WNOHANG);
                require(result >= 0, "expected supervised child");

                return result == pid;
            }, "supervised process did not exit");

            return status;
        };

        ipc_detail::SharedMemory memory;
        pid_t child = -1;
        bool reaped = false;
        try {
            require(size > 0, "frontend did not reach partial upload");
            memory = ipc_detail::SharedMemory::open(name, sizeof(IpcSharedRegion));
            auto &region = *static_cast<IpcSharedRegion *>(memory.data());
            require(ipcConnectionState(region) == IpcConnectionState::Running && region.frontendProcessId == static_cast<unsigned>(frontend)
                && region.peerProcessId > 1, "live supervised Machine connection");
            child = static_cast<pid_t>(region.peerProcessId);
            const auto &wire = region.windows;
            const auto handle = lastPublished(wire.replies).value.handle;
            const auto &cell = wire.returns.cells.at(handle.slot);
            require(handle.session == region.offer.connection.session && handle.generation && !observed(cell.released)
                && observed(wire.uploads.head) == 1 && observed(wire.uploads.tail) == 1
                && std::holds_alternative<window_transport::Reserve>(lastPublished(wire.requests).operation), "private upload before frontend loss");

            require(kill(frontend, SIGKILL) == 0, "terminate disposable frontend");
            const auto status = reap(frontend);
            reaped = true;
            require(WIFSIGNALED(status) && WTERMSIG(status) == SIGKILL, "unexpected frontend exit");
            const auto peerStatus = reap(child);
            child = -1;
            require(WIFEXITED(peerStatus) && WEXITSTATUS(peerStatus) == 3 && ipcConnectionState(region) == IpcConnectionState::PeerLost
                && ipcStopReport(region).status == static_cast<unsigned>(IpcStopStatus::None), "expected peer shutdown on parent loss");
            require(observed(cell.released) == handle.generation && !observed(cell.acquired) && !observed(wire.dispositions.head)
                && !observed(wire.routes.head) && !observed(wire.fences.head), "shutdown must return only private storage");
            const auto fd = shm_open(name, O_RDONLY, 0);
            if (fd >= 0) {
                close(fd);
            }
            require(fd < 0 && errno == ENOENT, "orphaned Machine mapping after frontend loss");
        } catch (...) {
            if (!reaped) {
                kill(frontend, SIGKILL);
                waitpid(frontend, nullptr, 0);
            }
            if (child > 1 && waitpid(child, nullptr, WNOHANG) == 0) {
                kill(child, SIGKILL);
                waitpid(child, nullptr, 0);
            }
            if (size > 0) {
                shm_unlink(name);
            }
            throw;
        }
    }

    void testExternalStartupFailureMakesSessionUnavailable() {
        ngc::ExternalExecutorRuntimeConfiguration options;
        options.peerExecutable =
            "/definitely/not/a/real/ngc-executor";
        options.identity = identity();
        options.peerExpectedIdentity = identity();
        options.handshakeTimeout = 100ms;
        ngc::ExternalExecutorRuntime runtime(std::move(options));
        ngc::MachineSession session(
            ngc::Machine::Unit::Inch,
            ngc::InterpretationMode::MachineRun,
            runtime, {});

        require(!session.powerOn()
                    && session.coordinator().powerState()
                        == ngc::MachinePowerState::Unavailable,
                "unverifiable external startup failure should be terminally unavailable");
        require(!session.resetBackendFault().has_value(),
                "startup unavailability must not enter the live fault-reset protocol");
    }
}

int main(const int argc, char **argv) {
    try {
        if ((argc == 3 || argc == 4) && std::string_view(argv[2]) == "--windows-deadline-fault") {
            const auto host = std::filesystem::absolute(argc == 4 ? argv[3] : NGC_TEST_DIR "/ipc_test_peer.toml");
            testWindowDriver(argv[1], WindowCase::DeadlineMiss, host);
            std::cout << "Machine IPC shared RT deliberate deadline fault passed\n";

            return 0;
        }
        if ((argc == 3 || argc == 4) && std::string_view(argv[2]) == "--windows-realtime") {
            const auto host = std::filesystem::absolute(argc == 4 ? argv[3] : NGC_TEST_DIR "/ipc_test_peer.toml");
            std::cout << "Shared RT Program and MDI power cycles\n";
            testWindowSession(argv[1], host);
            std::cout << "Shared RT ordered pressure\n";
            testWindowDriver(argv[1], WindowCase::Pressure, host);
            std::cout << "Shared RT supply recovery\n";
            testWindowDriver(argv[1], WindowCase::Recovery, host);
            std::cout << "Shared RT protected planning failure\n";
            testWindowDriver(argv[1], WindowCase::Failure, host);
            std::cout << "Shared RT moving Stop\n";
            testWindowDriver(argv[1], WindowCase::MovingStop, host);
            std::cout << "Machine IPC shared RT execution passed\n";

            return 0;
        }
        if (argc == 3 && std::string_view(argv[2]) == "--window-manager") {
            testSharedManagerLoss(argv[1], false);
            testSharedManagerLoss(argv[1], true);
            testWorkerPeerLoss(argv[1]);
            testSharedMachineManager(argv[1]);
            std::cout << "Machine IPC window manager passed\n";

            return 0;
        }
        if (argc == 3 && std::string_view(argv[2]) == "--windows-only") {
            testInterruptedStaging(false);
            testInterruptedStaging(true);
            testWindowHandshake(argv[1]);
            testWindowStopOvertakesLegacy(argv[1]);
            testWindowSession(argv[1]);
            for (const auto scenario : {WindowCase::BeforeLatch, WindowCase::AfterLatch, WindowCase::ProtectedShutdown, WindowCase::FailedRest, WindowCase::CapturedFenceLoss,
                    WindowCase::PrivateStop, WindowCase::SubmittedStop, WindowCase::Pressure, WindowCase::Recovery, WindowCase::Failure, WindowCase::Stop, WindowCase::Loss,
                    WindowCase::StopAckFirst, WindowCase::DrainFirst, WindowCase::LossBeforeStop, WindowCase::BlockedLoss, WindowCase::LossAfterSeal}) {
                testWindowDriver(argv[1], scenario);
            }
            testFrontendLoss(argv[1]);
            std::cout << "Machine IPC windows passed\n";

            return 0;
        }
        require(
            argc == 2
                || (argc == 3
                    && (std::string_view(argv[2]) == "--realtime"
                        || std::string_view(argv[2])
                            == "--simulated-udp-only")),
            "ngc_ipc_tests requires the peer executable path and optional --realtime, --windows-realtime [host.toml], --windows-deadline-fault [host.toml], --window-manager, --windows-only or --simulated-udp-only");
        const std::filesystem::path peer = argv[1];
        if (argc == 3
            && std::string_view(argv[2])
                == "--simulated-udp-only") {
            testExternalRuntimeSimulatesUdpExchange(peer);
            std::cout << "ngc_ipc_tests simulated UDP passed\n";

            return 0;
        }
        const auto realtime = argc == 3;
        testProtocolLayoutAndBoundedRings();
        testExternalRuntimeExecutesThroughProductionCore(peer);
        testExternalRuntimeReportsUnverifiedSafeShutdown(peer);
        testExternalRuntimeSimulatesUdpExchange(peer);
        testExternalRuntimeFeedHoldAndResume(peer);
        testFrontendLossShutdownStopsAndDisables(peer);
        testExternalRuntimeFakesTriggeredJointInput(peer);
        testConfiguredMachineSessionRunsThroughIpcExecutor(
            peer, realtime);
        testExternalRuntimeRejectsStaleHandshake(peer);
        testExternalRuntimeRejectsConfigurationMismatch(peer);
        testExternalRuntimeRejectsInvalidExecutorConfiguration(peer);
        testExternalRuntimeReportsBackpressure(peer);
        testPeerLossAndInterruptedEpochRefusal(peer);
        testPeerLossMakesMachineSessionTerminallyUnavailable(peer);
        testExternalStartupFailureMakesSessionUnavailable();
        std::cout << "ngc_ipc_tests passed\n";

        return 0;
    } catch (const std::exception &error) {
        std::cerr << "ngc_ipc_tests failed: " << error.what() << '\n';

        return 1;
    }
}
