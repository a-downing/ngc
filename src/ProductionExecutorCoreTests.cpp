#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "machine/ProductionExecutorCore.h"
#include "machine/LatestValueMailbox.h"

namespace {
    void require(const bool condition, const std::string_view message) {
        if (!condition) {
            throw std::runtime_error(std::string(message));
        }
    }

    void requireNear(const double actual, const double expected,
                     const std::string_view message) {
        if (std::abs(actual - expected) > 1e-9) {
            throw std::runtime_error(std::string(message));
        }
    }

    void testAxisJointStateProjection() {
        ngc::AxisJointMappings mappings;
        auto &x = mappings[static_cast<std::size_t>(ngc::AxisId::X)];
        x.joints = ngc::JointMask{1} | ngc::JointMask{1} << 1;
        x.coordinateScale[0] = 1.0;
        x.coordinateScale[1] = -2.0;

        ngc::MotionState axes;
        axes.position.x = 4.0;
        ngc::JointMotionState previousJoints;
        previousJoints.position[0] = 5.0;
        previousJoints.position[1] = -10.0;
        auto nextJoints = previousJoints;
        nextJoints.position[0] = 5.2;
        nextJoints.position[1] = -10.4;
        nextJoints.velocity[0] = 0.5;
        nextJoints.velocity[1] = -1.0;
        nextJoints.acceleration[0] = 0.25;
        nextJoints.acceleration[1] = -0.5;

        ngc::axis_joint_state_projection::advanceFromJoints(
            mappings, previousJoints, nextJoints, axes);
        requireNear(axes.position.x, 4.2,
                    "joint motion did not preserve the logical-axis offset");
        requireNear(axes.velocity.x, 0.5,
                    "joint motion did not normalize coupled velocity");
        requireNear(axes.acceleration.x, 0.25,
                    "joint motion did not normalize coupled acceleration");

        ngc::axis_joint_state_projection::assignFromJoints(
            mappings, nextJoints, axes);
        requireNear(axes.position.x, 5.2,
                    "joint coordinate assignment did not rebase the axis");
    }

    struct MailboxValue {
        std::uint64_t generation = 0;
        std::uint64_t epoch = 0;
        std::uint32_t mode = 0;
    };

    void testLatestValueMailboxPublishesCoherentValues() {
        ngc::LatestValueMailbox<MailboxValue> mailbox;
        MailboxValue value;
        require(!mailbox.consumeLatest(value),
                "new mailbox unexpectedly contained a publication");

        mailbox.publish({1, 10, 1});
        require(mailbox.consumeLatest(value),
                "mailbox did not expose its first publication");
        require(value.generation == 1 && value.epoch == 10
                    && value.mode == 1,
                "mailbox returned an incoherent first publication");
        require(!mailbox.consumeLatest(value),
                "mailbox replayed a consumed publication");

        mailbox.publish({2, 20, 2});
        mailbox.publish({3, 30, 3});
        require(mailbox.consumeLatest(value),
                "mailbox did not expose its latest publication");
        require(value.generation == 3 && value.epoch == 30
                    && value.mode == 3,
                "mailbox did not coalesce to one coherent latest value");
    }

    void testLatestValueMailboxIsCoherentUnderConcurrency() {
        constexpr auto publications = std::uint64_t{250'000};
        ngc::LatestValueMailbox<MailboxValue> mailbox;
        std::atomic<bool> producerDone{false};
        std::thread producer([&] {
            for (auto generation = std::uint64_t{1};
                 generation <= publications; ++generation) {
                mailbox.publish({
                    generation,
                    generation * 17,
                    static_cast<std::uint32_t>(generation % 7),
                });
            }
            producerDone.store(true, std::memory_order_release);
        });

        auto lastGeneration = std::uint64_t{0};
        while (!producerDone.load(std::memory_order_acquire)
               || lastGeneration != publications) {
            MailboxValue value;
            if (!mailbox.consumeLatest(value)) {
                std::this_thread::yield();
                continue;
            }
            require(value.generation > lastGeneration,
                    "concurrent mailbox consumption moved backward");
            require(value.epoch == value.generation * 17
                        && value.mode == value.generation % 7,
                    "concurrent mailbox consumption observed a torn value");
            lastGeneration = value.generation;
        }
        producer.join();
    }

    ngc::AxisPolynomialSpan linearSpan(const ngc::SpanId id,
                                       const double from, const double to,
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

    ngc::PlanChunk linearChunk(const ngc::EpochId epoch,
                               const ngc::ChunkId id,
                               const ngc::BranchSequence predecessor,
                               const ngc::BranchSequence branch,
                               const ngc::SpanId span, const double from,
                               const double to, const double duration) {
        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = epoch;
        chunk.id = id;
        chunk.predecessorBranch = predecessor;
        chunk.branch = branch;
        require(chunk.normalMotion.push(
                    linearSpan(span, from, to, duration)),
                "normal span did not fit");
        require(chunk.stopTail.push(
                    linearSpan(span + 1, to, to, 0.25)),
                "stop span did not fit");
        chunk.branchState = ngc::executionSpanEnd(chunk.normalMotion[0]);
        chunk.stopState.position.x = to;

        return chunk;
    }

    void appendLinearSpan(ngc::PlanChunk &chunk, const ngc::SpanId span,
                          const double from, const double to,
                          const double duration) {
        require(chunk.normalMotion.push(
                    linearSpan(span, from, to, duration)),
                "additional normal span did not fit");
        chunk.stopTail[0] =
            linearSpan(span + 1, to, to, 0.25);
        chunk.branchState =
            ngc::executionSpanEnd(chunk.normalMotion[
                chunk.normalMotion.size - 1]);
        chunk.stopState = chunk.branchState;
    }

    ngc::TriggeredMove triggeredMove(
        const ngc::EpochId epoch, const ngc::ChunkId id,
        const ngc::BranchSequence predecessor,
        const ngc::BranchSequence branch,
        const ngc::TriggeredMoveId moveId, const double target,
        const ngc::DigitalInputId input = 0,
        const ngc::InputCondition condition =
            ngc::InputCondition::RisingEdge) {
        ngc::TriggeredMove move;
        move.epoch = epoch;
        move.id = id;
        move.predecessorBranch = predecessor;
        move.branch = branch;
        move.moveId = moveId;
        move.target.x = target;
        move.limits.velocity.x = 0.5;
        move.limits.acceleration.x = 1.0;
        move.limits.jerk.x = 4.0;
        move.input = input;
        move.condition = condition;

        return move;
    }

    ngc::TriggeredJointMove triggeredJointMove(
        const ngc::EpochId epoch, const ngc::ChunkId id,
        const ngc::BranchSequence predecessor,
        const ngc::BranchSequence branch,
        const ngc::TriggeredMoveId moveId) {
        ngc::TriggeredJointMove move;
        move.epoch = epoch;
        move.id = id;
        move.predecessorBranch = predecessor;
        move.branch = branch;
        move.moveId = moveId;
        move.joints = ngc::JointMask{1} | ngc::JointMask{1} << 1;
        move.target[0] = 0.5;
        move.target[1] = 0.75;
        for (ngc::JointId joint = 0; joint < 2; ++joint) {
            move.limits.velocity[joint] = 0.5;
            move.limits.acceleration[joint] = 1.0;
            move.limits.jerk[joint] = 4.0;
        }

        return move;
    }

    std::vector<ngc::ExecutionEvent> takeEvents(
        ngc::ProductionExecutorCore &core) {
        std::vector<ngc::ExecutionEvent> events;
        ngc::ExecutionEvent event;
        while (core.tryTakeEvent(event)) {
            events.push_back(event);
        }

        return events;
    }

    ngc::ExecutionSnapshot latestSnapshot(
        ngc::ProductionExecutorCore &core) {
        ngc::ExecutionSnapshot snapshot;
        auto found = false;
        while (core.tryTakeSnapshot(snapshot)) {
            found = true;
        }
        require(found, "executor did not publish a snapshot");

        return snapshot;
    }

    void initialize(ngc::ProductionExecutorCore &core,
                    const ngc::EpochId epoch) {
        require(core.trySubmit(ngc::ResetRequest{1, epoch})
                    == ngc::SubmitResult::Submitted,
                "reset did not fit");
        core.servoTick();
        takeEvents(core);
        latestSnapshot(core);

        require(core.trySubmit(ngc::EnableRequest{2})
                    == ngc::SubmitResult::Submitted,
                "enable did not fit");
        core.servoTick();
        const auto events = takeEvents(core);
        require(std::ranges::any_of(events, [](const auto &event) {
            const auto *completed =
                std::get_if<ngc::RequestCompleted>(&event);
            return completed != nullptr && completed->succeeded;
        }), "enable was not acknowledged");
        require(latestSnapshot(core).state == ngc::BackendState::Held,
                "enable did not establish held state");
    }

    template<typename Event>
    std::vector<Event> selectEvents(
        const std::vector<ngc::ExecutionEvent> &events) {
        std::vector<Event> selected;
        for (const auto &event : events) {
            if (const auto *value = std::get_if<Event>(&event)) {
                selected.push_back(*value);
            }
        }

        return selected;
    }

    struct JointMoveRun {
        std::vector<ngc::ExecutionEvent> events;
        ngc::ExecutionSnapshot snapshot;
    };

    struct JogRun {
        std::vector<ngc::ExecutionEvent> events;
        std::vector<ngc::ExecutionSnapshot> samples;
        ngc::ExecutionSnapshot snapshot;
    };

    struct PlanContinuationRun {
        std::vector<ngc::ExecutionEvent> events;
        ngc::ExecutionSnapshot snapshot;
    };

    PlanContinuationRun runPlanContinuation(ngc::PlanChunk continuation) {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.25);
        initialize(*core, 31);

        const auto first =
            linearChunk(31, 311, 0, 411, 511, 0.0, 1.0, 0.5);
        require(core->tryPublish(first) == ngc::PublishResult::Published
                    && core->tryPublish(continuation)
                        == ngc::PublishResult::Published,
                "continuity-check fixture did not publish");
        require(core->trySubmit(ngc::StartRequest{3, first.epoch})
                    == ngc::SubmitResult::Submitted,
                "continuity-check start did not fit");

        PlanContinuationRun run;
        for (auto tick = 0; tick < 10; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            run.events.insert(
                run.events.end(), current.begin(), current.end());
            run.snapshot = latestSnapshot(*core);
            if (run.snapshot.state == ngc::BackendState::Held
                || run.snapshot.state == ngc::BackendState::Faulted) {
                break;
            }
        }

        return run;
    }

    void requireDiscontinuousContinuation(
        const PlanContinuationRun &run, const ngc::ChunkId continuation) {
        const auto rejected = selectEvents<ngc::ChunkRejected>(run.events);
        const auto branches = selectEvents<ngc::BranchSelected>(run.events);
        const auto faults = selectEvents<ngc::BackendFault>(run.events);
        require(rejected.size() == 1 && rejected[0].chunk == continuation,
                "discontinuous plan continuation was not rejected");
        require(branches.size() == 1
                    && branches[0].choice == ngc::BranchChoice::Stop,
                "discontinuous plan continuation did not use the stop tail");
        require(run.snapshot.state == ngc::BackendState::Faulted
                    && run.snapshot.faultCode
                        == ngc::PLAN_CONTINUATION_DISCONTINUITY_FAULT,
                "plan continuity fault was not latched after the stop tail");
        require(faults.size() == 1
                    && faults[0].code
                        == ngc::PLAN_CONTINUATION_DISCONTINUITY_FAULT,
                "plan continuity failure did not emit its dedicated fault");
    }

    ngc::JogMotionLimits jogLimits() {
        return {
            .velocity = 0.5,
            .acceleration = 1.0,
            .jerk = 4.0,
        };
    }

    ngc::ProductionExecutorConfiguration controlledStopConfiguration() {
        ngc::ProductionExecutorConfiguration configuration;
        configuration.controlledStopLimits.velocity.x = 2.0;
        configuration.controlledStopLimits.acceleration.x = 2.0;
        configuration.controlledStopLimits.jerk.x = 8.0;

        return configuration;
    }

    ngc::ProductionExecutorConfiguration feedHoldConfiguration(
        const double acceleration = 1.0,
        const double jerk = 4.0) {
        ngc::ProductionExecutorConfiguration configuration;
        configuration.feedHold.tangentialAcceleration = acceleration;
        configuration.feedHold.tangentialJerk = jerk;
        configuration.feedHold.pathAcceleration = acceleration;
        configuration.feedHold.axisAcceleration.x = acceleration;

        return configuration;
    }

    void testDemandStopPreventsQueuedPlanActivation() {
        ngc::ProductionExecutorCore core(
            0.001, controlledStopConfiguration());
        require(core.publishDemand({
                    .generation = 1,
                    .epoch = 71,
                    .mode = ngc::ExecutorDemandMode::Idle,
                }) == ngc::DemandPublishResult::Published,
                "idle demand was not published");
        core.serviceImmediate();
        takeEvents(core);
        auto snapshot = latestSnapshot(core);
        require(snapshot.state == ngc::BackendState::Held
                    && snapshot.epoch == 71
                    && snapshot.acknowledgedDemandGeneration == 1
                    && snapshot.demandAccepted,
                "idle demand did not establish its epoch at rest");

        const auto chunk = linearChunk(
            71, 711, 0, 1, 1, 0.0, 1.0, 1.0);
        require(core.tryPublish(chunk) == ngc::PublishResult::Published,
                "demand-stop fixture did not publish its plan");
        require(core.publishDemand({
                    .generation = 2,
                    .epoch = 71,
                    .mode = ngc::ExecutorDemandMode::Stop,
                }) == ngc::DemandPublishResult::Published,
                "stop demand was not published");

        core.servoTick();
        snapshot = latestSnapshot(core);
        require(snapshot.state == ngc::BackendState::Held,
                "stop demand did not retain held state");
        require(snapshot.commanded.position.x == 0.0,
                "acknowledged stop demand allowed a queued plan to move");
        require(snapshot.queuedExecutionItems == 0,
                "stop demand retained a queued plan");
        require(snapshot.acknowledgedDemandGeneration == 2
                    && snapshot.demandedMode
                        == ngc::ExecutorDemandMode::Stop
                    && snapshot.demandAccepted,
                "stop demand acknowledgement was incorrect");
    }

    void testExecutionReadinessBlocksOnlyMotionAdvancement() {
        ngc::ProductionExecutorCore core(0.25);
        require(core.publishDemand({
                    .generation = 1,
                    .epoch = 72,
                    .mode = ngc::ExecutorDemandMode::Idle,
                }) == ngc::DemandPublishResult::Published,
                "readiness fixture idle demand was not published");
        core.serviceImmediate();
        takeEvents(core);
        latestSnapshot(core);

        const auto chunk = linearChunk(
            72, 721, 0, 1, 1, 0.0, 1.0, 1.0);
        require(core.tryPublish(chunk) == ngc::PublishResult::Published,
                "readiness fixture plan was not published");
        require(core.publishDemand({
                    .generation = 2,
                    .epoch = 72,
                    .mode = ngc::ExecutorDemandMode::Run,
                }) == ngc::DemandPublishResult::Published,
                "readiness fixture run demand was not published");

        core.servoTick(true, false);
        const auto blockedEvents = takeEvents(core);
        const auto blocked = latestSnapshot(core);
        require(blocked.state == ngc::BackendState::Running
                    && blocked.acknowledgedDemandGeneration == 2
                    && blocked.demandAccepted,
                "blocked execution did not service its lifecycle demand");
        require(blocked.commanded.position.x == 0.0
                    && blocked.activeChunk == 0
                    && blocked.queuedExecutionItems == 1,
                "blocked execution activated or advanced queued motion");
        require(selectEvents<ngc::ChunkAccepted>(blockedEvents).empty(),
                "blocked execution accepted a queued plan");

        core.servoTick();
        const auto releasedEvents = takeEvents(core);
        const auto released = latestSnapshot(core);
        require(released.activeChunk == chunk.id
                    && released.commanded.position.x > 0.0,
                "ready execution did not activate and advance queued motion");
        require(selectEvents<ngc::ChunkAccepted>(releasedEvents).size() == 1,
                "ready execution did not accept its queued plan exactly once");
    }

    void testDemandStopCompletesActivePlan() {
        ngc::ProductionExecutorCore core(
            0.01, controlledStopConfiguration());
        require(core.publishDemand({
                    .generation = 1,
                    .epoch = 73,
                    .mode = ngc::ExecutorDemandMode::Idle,
                }) == ngc::DemandPublishResult::Published,
                "active demand-stop fixture did not publish its idle demand");
        core.serviceImmediate();
        takeEvents(core);
        require(latestSnapshot(core).state == ngc::BackendState::Held,
                "active demand-stop fixture did not establish its epoch");

        const auto chunk = linearChunk(
            73, 731, 0, 741, 751, 0.0, 1.0, 1.0);
        require(core.tryPublish(chunk) == ngc::PublishResult::Published,
                "active demand-stop fixture did not publish its plan");
        require(core.publishDemand({
                    .generation = 2,
                    .epoch = 73,
                    .mode = ngc::ExecutorDemandMode::Run,
                }) == ngc::DemandPublishResult::Published,
                "active demand-stop fixture did not publish its run demand");

        ngc::ExecutionSnapshot moving;
        for (auto tick = 0; tick < 100; ++tick) {
            core.servoTick();
            takeEvents(core);
            moving = latestSnapshot(core);
            if (moving.state == ngc::BackendState::Running
                && moving.commanded.velocity.x > 0.0) {
                break;
            }
        }
        require(moving.state == ngc::BackendState::Running
                    && moving.commanded.velocity.x > 0.0,
                "active demand-stop fixture did not establish motion");

        require(core.publishDemand({
                    .generation = 3,
                    .epoch = 73,
                    .mode = ngc::ExecutorDemandMode::Stop,
                }) == ngc::DemandPublishResult::Published,
                "active demand-stop fixture did not publish its stop demand");

        std::vector<ngc::ExecutionEvent> events;
        ngc::ExecutionSnapshot stopped;
        for (auto tick = 0; tick < 1'000; ++tick) {
            core.servoTick();
            auto current = takeEvents(core);
            events.insert(events.end(), current.begin(), current.end());
            stopped = latestSnapshot(core);
            if (stopped.state == ngc::BackendState::Held) {
                break;
            }
        }

        require(stopped.state == ngc::BackendState::Held,
                "repeated stop-demand convergence restarted the stop trajectory");
        require(stopped.commanded.position.x > moving.commanded.position.x,
                "active demand stop did not advance through its braking trajectory");
        requireNear(stopped.commanded.velocity.x, 0.0,
                    "active demand stop retained velocity");
        requireNear(stopped.commanded.acceleration.x, 0.0,
                    "active demand stop retained acceleration");
        require(stopped.queuedExecutionItems == 0,
                "active demand stop retained queued execution items");
        require(stopped.acknowledgedDemandGeneration == 3
                    && stopped.demandedMode
                        == ngc::ExecutorDemandMode::Stop
                    && stopped.demandAccepted,
                "active demand stop acknowledgement was incorrect");

        const auto held = selectEvents<ngc::BackendHeld>(events);
        require(held.size() == 1
                    && held[0].reason
                        == ngc::BackendHoldReason::ControlledStop,
                "active demand stop did not report one terminal hold");
    }

    void testDemandModeRejectsLegacyLifecycleControls() {
        ngc::ProductionExecutorCore core(0.001);
        require(core.publishDemand({
                    .generation = 1,
                    .epoch = 72,
                    .mode = ngc::ExecutorDemandMode::Idle,
                }) == ngc::DemandPublishResult::Published,
                "demand ownership fixture did not publish");
        core.serviceImmediate();
        takeEvents(core);

        require(core.trySubmit(ngc::StartRequest{9, 72})
                    == ngc::SubmitResult::Submitted,
                "legacy lifecycle misuse was not accepted for acknowledgement");
        core.serviceImmediate();
        const auto events = takeEvents(core);
        require(std::ranges::any_of(events, [](const auto &event) {
            const auto *completed =
                std::get_if<ngc::RequestCompleted>(&event);
            return completed != nullptr && completed->request == 9
                && !completed->succeeded;
        }), "demand-owned executor accepted a legacy lifecycle control");
    }

    void testPublishesFixedExecutorIoState() {
        ngc::ProductionExecutorCore core(0.001);
        auto commandedJoints = ngc::JointMotionState{};
        commandedJoints.position[0] = 1.25;
        commandedJoints.velocity[0] = 0.5;
        core.restoreStationaryState(
            {}, {}, commandedJoints, commandedJoints);

        auto outputs = core.outputState();
        require(!outputs.executorEnabled
                    && outputs.safeOutputsRequired
                    && outputs.commandedJoints.position[0] == 1.25
                    && outputs.commandedJoints.velocity[0] == 0.5,
                "disabled executor output omitted commanded joint state");

        require(core.trySubmit(ngc::EnableRequest{1})
                    == ngc::SubmitResult::Submitted,
                "executor I/O state fixture did not accept enable");
        core.serviceImmediate();
        outputs = core.outputState();
        require(outputs.executorEnabled && outputs.safeOutputsRequired,
                "held executor output did not retain its safe hardware state");

        require(core.trySubmit(ngc::ResetRequest{2, 1})
                    == ngc::SubmitResult::Submitted
                && core.trySubmit(ngc::StartRequest{3, 1})
                    == ngc::SubmitResult::Submitted,
                "executor I/O state fixture did not accept a start");
        core.serviceImmediate();
        require(!core.outputState().safeOutputsRequired,
                "running executor output retained the safe-output latch");

        core.reportHostFault(0x1020'3040);
        require(!core.outputState().executorEnabled
                    && core.outputState().safeOutputsRequired,
                "faulted executor output retained unsafe hardware state");
    }

    void testAxisMotionSoftLimitGuardFaultsBeforeCommit() {
        ngc::ProductionExecutorConfiguration configuration;
        auto &x = configuration.axes[
            static_cast<std::size_t>(ngc::AxisId::X)];
        x.joints = ngc::JointMask{1};
        x.coordinateScale[0] = 2.0;
        configuration.axisPosition.minimum.x = -1.0;
        configuration.axisPosition.maximum.x = 1.0;
        configuration.positionLimitedJoints = ngc::JointMask{1};
        configuration.jointMinimum[0] = -1.0;
        configuration.jointMaximum[0] = 0.75;
        ngc::ProductionExecutorCore core(0.5, configuration);
        initialize(core, 1);

        const auto chunk = linearChunk(
            1, 1, 0, 1, 1, 0.0, 0.5, 1.0);
        require(core.tryPublish(chunk) == ngc::PublishResult::Published,
                "soft-limit guard fixture did not publish");
        require(core.trySubmit(ngc::StartRequest{3, 1})
                    == ngc::SubmitResult::Submitted,
                "soft-limit guard fixture did not start");

        core.servoTick();
        takeEvents(core);
        auto snapshot = latestSnapshot(core);
        requireNear(snapshot.commanded.position.x, 0.25,
                    "soft-limit guard rejected an in-range command");
        requireNear(snapshot.commandedJoints.position[0], 0.5,
                    "soft-limit guard projected the in-range joint incorrectly");

        core.servoTick();
        const auto events = takeEvents(core);
        snapshot = latestSnapshot(core);
        const auto faults = selectEvents<ngc::BackendFault>(events);
        require(snapshot.state == ngc::BackendState::Faulted
                    && snapshot.faultCode == ngc::SOFT_LIMIT_INVARIANT_FAULT
                    && faults.size() == 1
                    && faults[0].code == ngc::SOFT_LIMIT_INVARIANT_FAULT,
                "an out-of-range projected joint did not latch a soft-limit fault");
        requireNear(snapshot.commanded.position.x, 0.25,
                    "soft-limit fault committed the invalid axis command");
        requireNear(snapshot.commandedJoints.position[0], 0.5,
                    "soft-limit fault committed the invalid joint command");
        require(!core.outputState().executorEnabled,
                "soft-limit fault left executor outputs enabled");
    }

    void testEmergencyStopFaultsSafelyAndResetsDisabled() {
        ngc::ProductionExecutorCore core(0.001);
        require(core.publishDemand({
                    .generation = 1,
                    .epoch = 1,
                    .mode = ngc::ExecutorDemandMode::Run,
                }) == ngc::DemandPublishResult::Published,
                "emergency-stop fixture did not accept run demand");
        core.serviceImmediate();
        static_cast<void>(takeEvents(core));

        core.latchEmergencyStop();
        const auto faulted = latestSnapshot(core);
        require(faulted.state == ngc::BackendState::Faulted
                    && faulted.faultCode == ngc::EMERGENCY_STOP_FAULT
                    && !core.outputState().executorEnabled,
                "emergency stop did not fault the executor with safe outputs");

        require(core.tryPublish(linearChunk(
                    1, 1, 0, 1, 1, 0.0, 1.0, 1.0))
                    == ngc::PublishResult::Published,
                "emergency-stop fixture did not accept late ingress");
        require(core.publishDemand({
                    .generation = 2,
                    .mode = ngc::ExecutorDemandMode::Disabled,
                }) == ngc::DemandPublishResult::Published,
                "emergency-stop fixture did not accept disabled demand");
        core.resetEmergencyStop();
        core.servoTick();
        const auto reset = latestSnapshot(core);
        require(reset.state == ngc::BackendState::Disabled
                    && reset.faultCode == 0
                    && reset.commanded.position.x == 0.0
                    && !core.outputState().executorEnabled,
                "disabled demand allowed late ingress to restart after emergency-stop reset");
    }

    void testDemandOwnedFaultResetRequiresDisabledDemand() {
        ngc::ProductionExecutorCore core(0.001);
        require(core.publishDemand({
                    .generation = 1,
                    .epoch = 1,
                    .mode = ngc::ExecutorDemandMode::Idle,
                }) == ngc::DemandPublishResult::Published,
                "fault-reset fixture did not publish idle demand");
        core.serviceImmediate();
        static_cast<void>(takeEvents(core));
        static_cast<void>(latestSnapshot(core));

        core.reportHostFault(0x1020'3040);
        static_cast<void>(takeEvents(core));
        static_cast<void>(latestSnapshot(core));
        require(core.trySubmit(ngc::FaultResetRequest{1})
                    == ngc::SubmitResult::Submitted,
                "fault reset did not fit before disabled demand");
        core.serviceImmediate();
        auto events = takeEvents(core);
        auto completed = selectEvents<ngc::RequestCompleted>(events);
        require(completed.size() == 1 && completed[0].request == 1
                    && !completed[0].succeeded,
                "fault reset succeeded without disabled demand");

        require(core.publishDemand({
                    .generation = 2,
                    .mode = ngc::ExecutorDemandMode::Disabled,
                }) == ngc::DemandPublishResult::Published,
                "fault-reset fixture did not publish disabled demand");
        require(core.trySubmit(ngc::FaultResetRequest{2})
                    == ngc::SubmitResult::Submitted,
                "fault reset did not fit after disabled demand");
        core.serviceImmediate();
        events = takeEvents(core);
        completed = selectEvents<ngc::RequestCompleted>(events);
        const auto snapshot = latestSnapshot(core);
        require(completed.size() == 1 && completed[0].request == 2
                    && completed[0].succeeded
                    && snapshot.state == ngc::BackendState::Disabled
                    && snapshot.faultCode == 0
                    && snapshot.demandedMode
                        == ngc::ExecutorDemandMode::Disabled
                    && snapshot.acknowledgedDemandGeneration == 2,
                "disabled demand did not permit a safe fault reset");
    }

    JogRun runJogUntilHeld(ngc::ProductionExecutorCore &core,
                           const std::size_t maximumTicks = 4'000) {
        JogRun result;
        for (std::size_t tick = 0; tick < maximumTicks; ++tick) {
            core.servoTick();
            auto current = takeEvents(core);
            result.events.insert(
                result.events.end(), current.begin(), current.end());
            result.snapshot = latestSnapshot(core);
            result.samples.push_back(result.snapshot);
            if (result.snapshot.state == ngc::BackendState::Held) {
                return result;
            }
        }

        throw std::runtime_error("jog did not return to held");
    }

    JointMoveRun runResumedJointMove(
        ngc::ProductionExecutorCore &core,
        const ngc::TriggeredJointMove &move,
        const ngc::RequestId request,
        const std::optional<std::pair<ngc::DigitalInputId, double>>
            trigger = std::nullopt) {
        if (trigger) {
            core.setDigitalInputSample(trigger->first, false);
        }
        require(core.tryPublish(ngc::ExecutionItem{move})
                    == ngc::PublishResult::Published,
                "homing phase was not published");
        require(core.trySubmit(ngc::ResumeRequest{request, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "homing phase resume did not fit");

        JointMoveRun result;
        auto triggerApplied = false;
        for (auto tick = 0; tick < 2'000; ++tick) {
            if (trigger && !triggerApplied
                && result.snapshot.commandedJoints.position[0]
                    >= trigger->second) {
                core.setDigitalInputSample(trigger->first, true);
                triggerApplied = true;
            }
            core.servoTick();
            auto current = takeEvents(core);
            result.events.insert(
                result.events.end(), current.begin(), current.end());
            result.snapshot = latestSnapshot(core);
            if (result.snapshot.state == ngc::BackendState::Held) {
                break;
            }
        }

        require(result.snapshot.state == ngc::BackendState::Held,
                "homing phase did not return to held");
        const auto requests =
            selectEvents<ngc::RequestCompleted>(result.events);
        require(std::ranges::any_of(
                    requests, [request](const auto &completed) {
                        return completed.request == request
                            && completed.succeeded;
                    }),
                "homing phase resume was not acknowledged");

        return result;
    }

    void testFixedTickExecutionAndAccounting() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.25);
        initialize(*core, 10);

        const auto chunk =
            linearChunk(10, 101, 0, 201, 301, 0.0, 1.0, 1.0);
        require(core->tryPublish(chunk) == ngc::PublishResult::Published,
                "valid chunk was not published");
        require(core->trySubmit(ngc::StartRequest{3, 10})
                    == ngc::SubmitResult::Submitted,
                "start did not fit");

        core->servoTick();
        const auto snapshot = latestSnapshot(*core);
        require(snapshot.state == ngc::BackendState::Running,
                "start did not establish running state");
        requireNear(snapshot.commanded.position.x, 0.25,
                    "one fixed tick did not evaluate the polynomial");
        requireNear(snapshot.activeNormalMotionRemainingSeconds, 0.75,
                    "active normal duration was not reported");
        requireNear(snapshot.stopBranchRemainingSeconds, 0.25,
                    "stop-tail duration was not reported separately");
        requireNear(snapshot.committedNormalMotionSeconds, 0.75,
                    "committed normal duration was not reported");
        require(snapshot.queuedExecutionItems == 0,
                "activated chunk remained in the queued count");
    }

    void testAxisSpacePlanUpdatesMappedJoints() {
        ngc::ProductionExecutorConfiguration configuration;
        auto &x = configuration.axes[
            static_cast<std::size_t>(ngc::AxisId::X)];
        x.joints = ngc::JointMask{1} | ngc::JointMask{1} << 1;
        x.coordinateScale[0] = 1.0;
        x.coordinateScale[1] = -2.0;
        auto core = std::make_unique<ngc::ProductionExecutorCore>(
            0.25, configuration);
        auto joints = ngc::JointMotionState{};
        joints.position[0] = 1.0;
        joints.position[1] = -1.0;
        core->restoreStationaryState({}, {}, joints, joints);
        initialize(*core, 11);

        const auto chunk =
            linearChunk(11, 111, 0, 211, 311, 0.0, 1.0, 1.0);
        require(core->tryPublish(chunk) == ngc::PublishResult::Published,
                "mapped axis-space plan was not published");
        require(core->trySubmit(ngc::StartRequest{3, 11})
                    == ngc::SubmitResult::Submitted,
                "mapped axis-space plan did not start");

        core->servoTick();
        auto snapshot = latestSnapshot(*core);
        requireNear(snapshot.commanded.position.x, 0.25,
                    "mapped axis-space plan did not advance its axis");
        requireNear(snapshot.commandedJoints.position[0], 1.25,
                    "mapped axis-space plan lost the first joint offset");
        requireNear(snapshot.commandedJoints.position[1], -1.5,
                    "mapped axis-space plan lost the second joint offset");
        requireNear(snapshot.commandedJoints.velocity[0], 1.0,
                    "mapped axis-space plan omitted first joint velocity");
        requireNear(snapshot.commandedJoints.velocity[1], -2.0,
                    "mapped axis-space plan omitted second joint velocity");
        requireNear(core->outputState().commandedJoints.position[0], 1.25,
                    "executor output omitted mapped plan joint motion");

        for (auto tick = 0; tick < 4; ++tick) {
            core->servoTick();
            takeEvents(*core);
            snapshot = latestSnapshot(*core);
        }
        require(snapshot.state == ngc::BackendState::Held,
                "mapped axis-space plan did not complete its stop tail");
        requireNear(snapshot.commandedJoints.position[0], 2.0,
                    "mapped plan stop lost the first joint offset");
        requireNear(snapshot.commandedJoints.position[1], -3.0,
                    "mapped plan stop lost the second joint offset");
        requireNear(snapshot.commandedJoints.velocity[0], 0.0,
                    "mapped plan stop retained joint velocity");
        requireNear(snapshot.commandedJoints.acceleration[1], 0.0,
                    "mapped plan stop retained joint acceleration");
    }

    void testEnabledResetRetainsPoweredHeldState() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 10);

        require(core->trySubmit(ngc::ResetRequest{3, 11})
                    == ngc::SubmitResult::Submitted,
                "enabled reset did not fit");
        core->servoTick();
        const auto events = takeEvents(*core);
        const auto snapshot = latestSnapshot(*core);
        const auto requests =
            selectEvents<ngc::RequestCompleted>(events);
        require(requests.size() == 1 && requests[0].request == 3
                    && requests[0].succeeded,
                "enabled reset was not acknowledged");
        require(snapshot.state == ngc::BackendState::Held
                    && snapshot.epoch == 11,
                "epoch reset should retain the executor's enabled held state");
    }

    void testFirstPlanMustStartAtRetainedPosition() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        ngc::MotionState stationary;
        stationary.position.x = 4.0;
        core->restoreStationaryState(stationary, stationary, {}, {});
        initialize(*core, 12);

        const auto chunk =
            linearChunk(12, 101, 0, 201, 301, 0.0, 1.0, 1.0);
        require(core->tryPublish(chunk) == ngc::PublishResult::Published,
                "discontinuous first plan should reach executor activation");
        require(core->trySubmit(ngc::StartRequest{3, 12})
                    == ngc::SubmitResult::Submitted,
                "discontinuous first plan start should fit");

        core->servoTick();
        const auto events = takeEvents(*core);
        const auto snapshot = latestSnapshot(*core);
        const auto rejected = selectEvents<ngc::ChunkRejected>(events);
        require(rejected.size() == 1 && rejected[0].chunk == chunk.id,
                "executor should reject a first plan with a stale origin");
        require(snapshot.state == ngc::BackendState::Faulted,
                "a discontinuous first plan should fault the executor");
        requireNear(snapshot.commanded.position.x, 4.0,
                    "first-plan rejection must retain commanded position");
    }

    void testContinuationMarkersAndTerminalStop() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.25);
        initialize(*core, 20);

        auto first =
            linearChunk(20, 201, 0, 301, 401, 0.0, 1.0, 0.5);
        auto second =
            linearChunk(20, 202, 301, 302, 403, 1.0, 2.0, 0.5);
        require(first.markers.push({501, 0, 0.0})
                    && first.markers.push({502, 0, 0.5})
                    && first.markers.push({503, 0, 1.0})
                    && second.markers.push({504, 0, 0.0})
                    && second.markers.push({505, 0, 1.0}),
                "marker fixtures did not fit");
        require(core->tryPublish(first) == ngc::PublishResult::Published
                    && core->tryPublish(second)
                        == ngc::PublishResult::Published,
                "dependent chunks were not published");
        require(core->trySubmit(ngc::StartRequest{3, 20})
                    == ngc::SubmitResult::Submitted,
                "start did not fit");

        std::vector<ngc::ExecutionEvent> events;
        for (auto tick = 0; tick < 7; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            latestSnapshot(*core);
        }

        const auto markers =
            selectEvents<ngc::ExecutionMarkerReached>(events);
        require(markers.size() == 5
                    && markers[0].marker == 501
                    && markers[1].marker == 502
                    && markers[2].marker == 503
                    && markers[3].marker == 504
                    && markers[4].marker == 505,
                "markers were not emitted exactly once in trajectory order");

        const auto branches = selectEvents<ngc::BranchSelected>(events);
        require(branches.size() == 2
                    && branches[0].choice == ngc::BranchChoice::Continue
                    && branches[0].continuation == second.id
                    && branches[1].choice == ngc::BranchChoice::Stop,
                "executor did not continue and then select the stop branch");

        const auto retired = selectEvents<ngc::ChunkRetired>(events);
        require(retired.size() == 2
                    && retired[0].chunk == first.id
                    && retired[1].chunk == second.id,
                "chunks were not retired exactly once in execution order");
        const auto held = selectEvents<ngc::BackendHeld>(events);
        require(held.size() == 1
                    && held[0].reason == ngc::BackendHoldReason::StopBranch,
                "executor did not report the terminal stop hold");

        core->servoTick();
        const auto completed = latestSnapshot(*core);
        require(completed.state == ngc::BackendState::Held,
                "terminal stop did not leave the executor held");
        requireNear(completed.commanded.position.x, 2.0,
                    "terminal stop did not reach its declared state");
    }

    ngc::PlanChunk legacyPacket(const std::size_t index, const std::size_t markerCount) {
        auto chunk = linearChunk(20, 201 + index, index == 0 ? 0 : 300 + index,
                                 301 + index, 401 + 2 * index, index, index + 1, 0.25);
        chunk.stopTailPolicy = ngc::StopTailPolicy::ContinuationRequired;
        for (std::size_t i = 0; i < markerCount; ++i) {
            require(chunk.markers.push({1 + index * markerCount + i, 0, 1.0}), "legacy packet marker did not fit");
        }

        return chunk;
    }

    void testLegacyNinthPacketDeadline() {
        constexpr auto slots = ngc::ProductionExecutorCore::PLAN_CAPACITY;
        for (const auto timely : {true, false}) {
            auto core = std::make_unique<ngc::ProductionExecutorCore>(0.25);
            initialize(*core, 20);
            for (std::size_t i = 0; i < slots; ++i) {
                require(core->tryPublish(legacyPacket(i, 1)) == ngc::PublishResult::Published, "initial packet did not fit");
            }

            auto last = legacyPacket(slots, 1);
            last.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
            require(core->tryPublish(last) == ngc::PublishResult::Full, "ninth packet unexpectedly resident");
            require(core->trySubmit(ngc::StartRequest{3, 20}) == ngc::SubmitResult::Submitted, "start did not fit");
            for (std::size_t i = 1; i < slots; ++i) {
                core->servoTick();
            }

            if (timely) {
                require(core->tryPublish(last) == ngc::PublishResult::Published, "decision tick publication failed");
            }
            core->servoTick();
            const auto decision = latestSnapshot(*core);
            require((decision.stopBranchRemainingSeconds > 0 && decision.activeNormalMotionRemainingSeconds == 0) == !timely,
                    "wrong decision at last resident packet");
            if (!timely) {
                require(core->tryPublish(last) == ngc::PublishResult::Published, "late ingress publication failed");
            } else {
                core->servoTick();
            }
            core->servoTick();

            const auto result = latestSnapshot(*core);
            const auto events = takeEvents(*core);
            const auto markers = selectEvents<ngc::ExecutionMarkerReached>(events);
            const auto branches = selectEvents<ngc::BranchSelected>(events);
            const auto executed = slots + (timely ? 1 : 0);
            require(markers.size() == executed && branches.size() == executed, "unexpected packet effects");
            for (std::size_t i = 0; i < executed; ++i) {
                require(markers[i].marker == i + 1, "legacy marker out of order");
                require(branches[i].choice == (i + 1 == executed ? ngc::BranchChoice::Stop : ngc::BranchChoice::Continue),
                        "legacy packet selected wrong branch");
            }
            requireNear(result.commanded.position.x, executed, "late packet changed stop endpoint");
            require(result.state == (timely ? ngc::BackendState::Held : ngc::BackendState::Faulted)
                        && result.faultCode == (timely ? 0 : ngc::PLAN_UNDERRUN_FAULT),
                    "late ingress must not rescue a selected underrun tail");
        }
    }

    void testLegacyRoundedEndpointMarker() {
        constexpr double duration = 1e-5;
        auto core = std::make_unique<ngc::ProductionExecutorCore>(duration);
        initialize(*core, 20);

        auto first = linearChunk(20, 201, 0, 301, 401, 0, duration, duration);
        auto second = linearChunk(20, 202, 301, 302, 403, duration, 2 * duration, duration);
        require(duration * first.normalMotion[0].inverseDuration < 1.0, "fixture lost endpoint rounding");
        require(first.markers.push({501, 0, 1.0}) && second.markers.push({502, 0, 0.0}), "seam markers did not fit");
        require(core->tryPublish(first) == ngc::PublishResult::Published && core->tryPublish(second) == ngc::PublishResult::Published,
                "rounded endpoint fixture did not fit");
        require(core->trySubmit(ngc::StartRequest{3, 20}) == ngc::SubmitResult::Submitted, "start did not fit");

        core->servoTick();
        const auto events = takeEvents(*core);
        const auto markers = selectEvents<ngc::ExecutionMarkerReached>(events);
        const auto branches = selectEvents<ngc::BranchSelected>(events);
        require(branches.size() == 1 && branches.front().choice == ngc::BranchChoice::Continue, "missed the exact tick seam");
        // Characterize the legacy loss. Replace this expectation when the cursor is corrected.
        require(markers.size() == 1 && markers.front().marker == 502, "review legacy endpoint marker loss");

        core->servoTick();
        require(selectEvents<ngc::ExecutionMarkerReached>(takeEvents(*core)).empty(), "endpoint marker was deferred");
    }

    void testLegacyBlockedEventDrain() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.25);
        initialize(*core, 20);
        require(core->tryPublish(legacyPacket(0, ngc::MAX_EXECUTION_MARKERS_PER_CHUNK)) == ngc::PublishResult::Published,
                "initial dense packet did not fit");
        require(core->trySubmit(ngc::StartRequest{3, 20}) == ngc::SubmitResult::Submitted, "start did not fit");

        constexpr std::uint32_t legacyEventOverflowFault = 1;
        // Refill one successor per tick while the event consumer is suspended.
        for (std::size_t i = 1; i <= 9; ++i) {
            require(core->tryPublish(legacyPacket(i, ngc::MAX_EXECUTION_MARKERS_PER_CHUNK)) == ngc::PublishResult::Published,
                    "dense successor did not fit");
            core->servoTick();
            const auto snapshot = latestSnapshot(*core);
            if (i < 9) {
                require(snapshot.state == ngc::BackendState::Running, "early event pressure fault");
            } else {
                require(snapshot.state == ngc::BackendState::Faulted && snapshot.faultCode == legacyEventOverflowFault,
                        "expected legacy event overflow on ninth dense packet");
            }
        }

        const auto events = takeEvents(*core);
        require(events.size() == ngc::ProductionExecutorCore::EVENT_CAPACITY, "event ring did not fill");
        require(selectEvents<ngc::BackendFault>(events).empty(), "full ring unexpectedly delivered fault event");
        require(!core->outputState().executorEnabled, "overflow left executor enabled");
    }

    void testRequiredContinuationUnderrunFaultsAfterStopTail() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.25);
        initialize(*core, 20);

        auto chunk =
            linearChunk(20, 201, 0, 301, 401, 0.0, 1.0, 0.5);
        chunk.stopTailPolicy = ngc::StopTailPolicy::ContinuationRequired;
        require(chunk.events.push({
                    0, ngc::SpindleEvent{
                        true, ngc::Direction::CW, 1'200.0,
                    },
                }),
                "underrun spindle event did not fit");
        require(core->tryPublish(chunk) == ngc::PublishResult::Published,
                "continuation-required chunk did not publish");
        require(core->trySubmit(ngc::StartRequest{3, chunk.epoch})
                    == ngc::SubmitResult::Submitted,
                "continuation-required chunk did not accept start");

        core->servoTick();
        takeEvents(*core);
        latestSnapshot(*core);
        core->servoTick();
        auto events = takeEvents(*core);
        const auto stopping = latestSnapshot(*core);
        require(stopping.state == ngc::BackendState::Running
                    && stopping.stopBranchRemainingSeconds > 0.0,
                "underrun did not enter its proved stop tail before faulting");
        require(core->outputState().spindle.enabled,
                "underrun cleared spindle output before completing its stop tail");

        core->servoTick();
        auto completedEvents = takeEvents(*core);
        events.insert(events.end(), completedEvents.begin(), completedEvents.end());
        const auto faulted = latestSnapshot(*core);
        const auto faults = selectEvents<ngc::BackendFault>(events);
        require(faulted.state == ngc::BackendState::Faulted
                    && faulted.faultCode == ngc::PLAN_UNDERRUN_FAULT,
                "stop-tail underrun did not latch its dedicated fault");
        require(faults.size() == 1
                    && faults[0].code == ngc::PLAN_UNDERRUN_FAULT,
                "stop-tail underrun did not emit its dedicated backend fault");
        require(selectEvents<ngc::BackendHeld>(events).empty(),
                "stop-tail underrun incorrectly emitted an ordinary held event");
        require(!core->outputState().executorEnabled
                    && !core->outputState().spindle.enabled,
                "stop-tail underrun did not establish safe executor outputs");
        requireNear(faulted.commanded.position.x, chunk.stopState.position.x,
                    "stop-tail underrun did not finish at its proved stop state");

        require(core->trySubmit(ngc::ResumeRequest{4, chunk.epoch})
                    == ngc::SubmitResult::Submitted,
                "faulted underrun Resume request did not fit for rejection");
        core->servoTick();
        const auto resumeEvents = takeEvents(*core);
        const auto resumes = selectEvents<ngc::RequestCompleted>(resumeEvents);
        require(resumes.size() == 1 && resumes[0].request == 4
                    && !resumes[0].succeeded,
                "faulted underrun accepted Resume");
        latestSnapshot(*core);
    }

    void testScheduledSpindleEventsFollowExecutionCursor() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.25);
        initialize(*core, 21);

        auto first =
            linearChunk(21, 211, 0, 311, 411, 0.0, 1.0, 0.5);
        appendLinearSpan(first, 412, 1.0, 2.0, 0.5);
        auto second =
            linearChunk(21, 212, first.branch, 312, 414, 2.0, 3.0, 0.5);
        require(first.events.push({
                    0, ngc::SpindleEvent{
                        true, ngc::Direction::CW, 1'200.0,
                    },
                })
                    && first.events.push({
                        1, ngc::SpindleEvent{
                            true, ngc::Direction::CCW, 800.0,
                        },
                    })
                    && second.events.push({
                        0, ngc::SpindleEvent{},
                    }),
                "scheduled spindle fixtures did not fit");
        require(core->tryPublish(first)
                    == ngc::PublishResult::Published
                    && core->tryPublish(second)
                        == ngc::PublishResult::Published,
                "scheduled spindle chunks were not published");
        require(core->trySubmit(ngc::StartRequest{3, first.epoch})
                    == ngc::SubmitResult::Submitted,
                "scheduled spindle start did not fit");

        core->servoTick();
        takeEvents(*core);
        latestSnapshot(*core);
        auto output = core->outputState().spindle;
        require(output.enabled && output.direction == ngc::Direction::CW
                    && output.speed == 1'200.0,
                "span-zero spindle event was not applied before motion");

        core->servoTick();
        takeEvents(*core);
        latestSnapshot(*core);
        output = core->outputState().spindle;
        require(output.enabled && output.direction == ngc::Direction::CCW
                    && output.speed == 800.0,
                "next-span spindle event was not applied at its boundary");

        core->servoTick();
        takeEvents(*core);
        latestSnapshot(*core);
        require(core->outputState().spindle.enabled,
                "future continuation event ran before its chunk");

        core->servoTick();
        takeEvents(*core);
        latestSnapshot(*core);
        require(!core->outputState().spindle.enabled,
                "continuation spindle event was not applied at activation");
    }

    void testAbortSuppressesFutureScheduledEvents() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.25);
        initialize(*core, 22);

        auto chunk =
            linearChunk(22, 221, 0, 321, 421, 0.0, 1.0, 0.5);
        appendLinearSpan(chunk, 422, 1.0, 2.0, 0.5);
        require(chunk.events.push({
                    0, ngc::SpindleEvent{
                        true, ngc::Direction::CW, 1'000.0,
                    },
                })
                    && chunk.events.push({
                        1, ngc::SpindleEvent{
                            true, ngc::Direction::CCW, 500.0,
                        },
                    }),
                "abort spindle fixtures did not fit");
        require(core->tryPublish(chunk)
                    == ngc::PublishResult::Published,
                "abort spindle chunk was not published");
        require(core->trySubmit(ngc::StartRequest{3, chunk.epoch})
                    == ngc::SubmitResult::Submitted,
                "abort spindle start did not fit");

        core->servoTick();
        takeEvents(*core);
        latestSnapshot(*core);
        require(core->outputState().spindle.enabled,
                "abort fixture did not apply its initial spindle event");
        require(core->trySubmit(ngc::AbortRequest{4})
                    == ngc::SubmitResult::Submitted,
                "scheduled-event abort did not fit");

        core->servoTick();
        const auto events = takeEvents(*core);
        const auto snapshot = latestSnapshot(*core);
        require(snapshot.state == ngc::BackendState::Held,
                "scheduled-event abort did not hold the executor");
        require(!core->outputState().spindle.enabled,
                "abort did not establish a safe spindle output");
        require(std::ranges::any_of(
                    selectEvents<ngc::RequestCompleted>(events),
                    [](const auto &completed) {
                        return completed.request == 4
                            && completed.succeeded;
                    }),
                "scheduled-event abort was not acknowledged");

        require(core->trySubmit(ngc::DisableRequest{5})
                    == ngc::SubmitResult::Submitted,
                "scheduled-event disable did not fit");
        core->servoTick();
        takeEvents(*core);
        latestSnapshot(*core);
        require(!core->outputState().spindle.enabled,
                "disable did not establish a safe spindle output");
    }

    void testIngressPreservesPlanControlOrdering() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 23);

        const auto abandoned =
            linearChunk(23, 231, 0, 331, 431, 0.0, 1.0, 0.5);
        const auto replacement =
            linearChunk(24, 241, 0, 341, 441, 0.0, 1.0, 0.5);
        require(core->tryPublish(abandoned)
                    == ngc::PublishResult::Published,
                "pre-reset plan did not fit in ordered ingress");
        require(core->trySubmit(ngc::ResetRequest{3, replacement.epoch})
                    == ngc::SubmitResult::Submitted,
                "ordered-ingress reset did not fit");
        require(core->tryPublish(replacement)
                    == ngc::PublishResult::Published,
                "post-reset plan did not fit in ordered ingress");
        require(core->trySubmit(ngc::StartRequest{4, replacement.epoch})
                    == ngc::SubmitResult::Submitted,
                "post-reset start did not fit in ordered ingress");

        core->servoTick();
        const auto events = takeEvents(*core);
        const auto snapshot = latestSnapshot(*core);
        const auto accepted = selectEvents<ngc::ChunkAccepted>(events);
        require(snapshot.state == ngc::BackendState::Running
                    && snapshot.activeChunk == replacement.id,
                "ordered ingress did not activate the post-reset plan");
        require(accepted.size() == 1
                    && accepted[0].chunk == replacement.id,
                "ordered ingress admitted a plan from before reset");
    }

    void testMismatchedContinuationStopsSafely() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.25);
        initialize(*core, 30);

        const auto first =
            linearChunk(30, 301, 0, 401, 501, 0.0, 1.0, 0.5);
        const auto stale =
            linearChunk(30, 302, 999, 402, 503, 1.0, 2.0, 0.5);
        require(core->tryPublish(first) == ngc::PublishResult::Published
                    && core->tryPublish(stale)
                        == ngc::PublishResult::Published,
                "mismatched-continuation fixture did not publish");
        require(core->trySubmit(ngc::StartRequest{3, 30})
                    == ngc::SubmitResult::Submitted,
                "start did not fit");

        std::vector<ngc::ExecutionEvent> events;
        ngc::ExecutionSnapshot completed;
        for (auto tick = 0; tick < 3; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            completed = latestSnapshot(*core);
        }

        const auto rejected = selectEvents<ngc::ChunkRejected>(events);
        const auto branches = selectEvents<ngc::BranchSelected>(events);
        require(rejected.size() == 1 && rejected[0].chunk == stale.id,
                "mismatched continuation was not rejected");
        require(branches.size() == 1
                    && branches[0].choice == ngc::BranchChoice::Stop,
                "mismatched continuation did not select the proved stop tail");
        const auto faults = selectEvents<ngc::BackendFault>(events);
        require(completed.state == ngc::BackendState::Faulted
                    && completed.faultCode
                        == ngc::PLAN_CONTINUATION_DISCONTINUITY_FAULT,
                "discontinuous continuation did not fault after its stop tail");
        require(faults.size() == 1
                    && faults[0].code
                        == ngc::PLAN_CONTINUATION_DISCONTINUITY_FAULT,
                "discontinuous continuation did not emit its dedicated fault");
    }

    void testPositionDiscontinuousContinuationStopsSafely() {
        auto continuation =
            linearChunk(31, 312, 411, 412, 513, 1.0, 2.0, 0.5);
        continuation.normalMotion[0].origin.x += 1e-4;

        const auto run = runPlanContinuation(continuation);

        requireDiscontinuousContinuation(run, continuation.id);
    }

    void testVelocityDiscontinuousContinuationStopsSafely() {
        auto continuation =
            linearChunk(31, 312, 411, 412, 513, 1.0, 2.0, 0.5);
        continuation.normalMotion[0].coefficients[0].x += 1e-4;

        const auto run = runPlanContinuation(continuation);

        requireDiscontinuousContinuation(run, continuation.id);
    }

    void testAccelerationDiscontinuousContinuationStopsSafely() {
        auto continuation =
            linearChunk(31, 312, 411, 412, 513, 1.0, 2.0, 0.5);
        continuation.normalMotion[0].coefficients[1].x += 1e-4;

        const auto run = runPlanContinuation(continuation);

        requireDiscontinuousContinuation(run, continuation.id);
    }

    void testContinuousPlanTransitionIsAccepted() {
        const auto continuation =
            linearChunk(31, 312, 411, 412, 513, 1.0, 2.0, 0.5);

        const auto run = runPlanContinuation(continuation);

        const auto rejected = selectEvents<ngc::ChunkRejected>(run.events);
        const auto branches = selectEvents<ngc::BranchSelected>(run.events);
        require(run.snapshot.state == ngc::BackendState::Held,
                "continuous plan transition did not finish held");
        require(rejected.empty(),
                "continuous plan transition was rejected");
        require(branches.size() == 2
                    && branches[0].choice == ngc::BranchChoice::Continue
                    && branches[0].continuation == continuation.id
                    && branches[1].choice == ngc::BranchChoice::Stop,
                "continuous plan transition did not select its continuation");
        require(selectEvents<ngc::BackendFault>(run.events).empty(),
                "continuous plan transition faulted");
    }

    void testTriggeredMoveReachesTargetAtRest() {
        ngc::ProductionExecutorConfiguration configuration;
        auto &x = configuration.axes[
            static_cast<std::size_t>(ngc::AxisId::X)];
        x.joints = ngc::JointMask{1};
        x.coordinateScale[0] = 1.0;
        auto core = std::make_unique<ngc::ProductionExecutorCore>(
            0.01, configuration);
        auto joints = ngc::JointMotionState{};
        joints.position[0] = 3.0;
        core->restoreStationaryState({}, {}, joints, joints);
        initialize(*core, 40);

        const auto move = triggeredMove(40, 401, 0, 501, 601, 0.2);
        require(core->tryPublish(ngc::ExecutionItem{move})
                    == ngc::PublishResult::Published,
                "triggered move was not published");
        require(core->trySubmit(ngc::StartRequest{3, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "triggered move did not accept start");

        std::vector<ngc::ExecutionEvent> events;
        ngc::ExecutionSnapshot completed;
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            completed = latestSnapshot(*core);
            if (completed.state == ngc::BackendState::Held) {
                break;
            }
        }

        const auto moves =
            selectEvents<ngc::TriggeredMoveCompleted>(events);
        require(moves.size() == 1 && moves[0].move == move.moveId
                    && moves[0].status
                        == ngc::TriggeredMoveStatus::ReachedTarget,
                "untriggered move did not report target completion");
        requireNear(moves[0].stoppedState.position.x, move.target.x,
                    "triggered move did not reach its target");
        requireNear(moves[0].stoppedState.velocity.x, 0.0,
                    "target completion retained velocity");
        requireNear(moves[0].stoppedState.acceleration.x, 0.0,
                    "target completion retained acceleration");
        require(completed.state == ngc::BackendState::Held
                    && completed.lastBranch == move.branch,
                "target completion did not establish the terminal hold");
        requireNear(completed.commandedJoints.position[0], 3.2,
                    "axis-space triggered move did not update its joint");
        requireNear(completed.commandedJoints.velocity[0], 0.0,
                    "axis-space triggered move retained joint velocity");
    }

    void testPublishesTriggeredMotionContext() {
        auto axisCore =
            std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*axisCore, 41);
        const auto axisMove =
            triggeredMove(41, 411, 0, 511, 611, 0.2);
        require(axisCore->tryPublish(ngc::ExecutionItem{axisMove})
                    == ngc::PublishResult::Published
                && axisCore->trySubmit(
                    ngc::StartRequest{3, axisMove.epoch})
                    == ngc::SubmitResult::Submitted,
                "axis motion-context fixture did not start");
        axisCore->servoTick();
        const auto axis = axisCore->motionContext();
        require(
            axis.flags == ngc::PRODUCTION_EXECUTOR_MOTION_IS_PROBE
                && axis.moveJoints == 0
                && axis.triggerJoints == 0,
            "axis motion context reported incorrect activity");
        requireNear(
            axis.axisStart.x, 0.0,
            "axis motion context omitted the move start");
        requireNear(
            axis.axisTarget.x, axisMove.target.x,
            "axis motion context omitted the move target");
        requireNear(
            axis.axisPosition.x,
            latestSnapshot(*axisCore).commanded.position.x,
            "axis motion context omitted the commanded position");

        auto jointCore =
            std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*jointCore, 42);
        auto jointMove =
            triggeredJointMove(42, 421, 0, 521, 621);
        jointMove.targetMode = ngc::JointTargetMode::Relative;
        jointMove.joints = ngc::JointMask{1} << 1;
        require(jointMove.triggers.push({
                    1, 7, ngc::InputCondition::Active,
                }),
                "joint motion-context trigger did not fit");
        jointMove.triggerRequired = true;
        require(jointCore->tryPublish(
                    ngc::ExecutionItem{jointMove})
                    == ngc::PublishResult::Published
                && jointCore->trySubmit(
                    ngc::StartRequest{3, jointMove.epoch})
                    == ngc::SubmitResult::Submitted,
                "joint motion-context fixture did not start");
        jointCore->servoTick();
        const auto joints = jointCore->motionContext();
        require(
            joints.flags
                    == ngc::PRODUCTION_EXECUTOR_MOTION_IS_HOMING
                && joints.moveJoints == jointMove.joints
                && joints.triggerJoints
                    == ngc::JointMask{1} << 1,
            "joint motion context reported incorrect activity");
        requireNear(
            joints.jointStart[1], 0.0,
            "joint motion context omitted the move start");
        requireNear(
            joints.jointTarget[1], jointMove.target[1],
            "joint motion context did not resolve the relative target");
        requireNear(
            joints.jointPosition[1],
            latestSnapshot(*jointCore)
                .commandedJoints.position[1],
            "joint motion context omitted the commanded position");
    }

    void testSampledTriggerGeneratesConstrainedStop() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 50);

        constexpr ngc::DigitalInputId input = 7;
        const auto move = triggeredMove(
            50, 501, 0, 601, 701, 1.0, input,
            ngc::InputCondition::RisingEdge);
        require(core->tryPublish(ngc::ExecutionItem{move})
                    == ngc::PublishResult::Published,
                "sampled-trigger move was not published");
        require(core->trySubmit(ngc::StartRequest{3, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "sampled-trigger move did not accept start");

        ngc::ExecutionSnapshot sampled;
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            takeEvents(*core);
            sampled = latestSnapshot(*core);
            if (sampled.commanded.position.x >= 0.1) {
                break;
            }
        }
        require(sampled.commanded.position.x >= 0.1
                    && sampled.commanded.velocity.x > 0.0,
                "trigger fixture did not establish moving approach state");

        core->setDigitalInputSample(input, true);
        std::vector<ngc::ExecutionEvent> events;
        ngc::ExecutionSnapshot completed;
        auto previousAcceleration = sampled.commanded.acceleration.x;
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            completed = latestSnapshot(*core);
            require(std::abs(completed.commanded.velocity.x)
                        <= move.limits.velocity.x + 1e-9,
                    "triggered stop exceeded its velocity limit");
            require(std::abs(completed.commanded.acceleration.x)
                        <= move.limits.acceleration.x + 1e-9,
                    "triggered stop exceeded its acceleration limit");
            require(std::abs(completed.commanded.acceleration.x
                             - previousAcceleration)
                        <= move.limits.jerk.x * core->servoPeriod() + 1e-9,
                    "triggered stop exceeded its per-tick jerk limit");
            previousAcceleration = completed.commanded.acceleration.x;
            if (completed.state == ngc::BackendState::Held) {
                break;
            }
        }

        const auto moves =
            selectEvents<ngc::TriggeredMoveCompleted>(events);
        require(moves.size() == 1
                    && moves[0].status == ngc::TriggeredMoveStatus::Triggered,
                "sampled input edge did not complete the move as triggered");
        requireNear(moves[0].triggerState.position.x,
                    sampled.commanded.position.x,
                    "trigger state did not match the servo-sampled position");
        require(moves[0].triggerState.velocity.x > 0.0
                    && moves[0].stoppedState.position.x
                        > moves[0].triggerState.position.x
                    && moves[0].stoppedState.position.x < move.target.x,
                "triggered move did not retain contact and stopping states");
        requireNear(moves[0].stoppedState.velocity.x, 0.0,
                    "triggered stop retained velocity");
        requireNear(moves[0].stoppedState.acceleration.x, 0.0,
                    "triggered stop retained acceleration");
    }

    void testPlanContinuesIntoTriggeredMove() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 60);

        const auto plan =
            linearChunk(60, 601, 0, 701, 801, 0.0, 0.1, 0.1);
        const auto move =
            triggeredMove(60, 602, plan.branch, 702, 802, 0.3);
        require(core->tryPublish(ngc::ExecutionItem{plan})
                    == ngc::PublishResult::Published
                    && core->tryPublish(ngc::ExecutionItem{move})
                        == ngc::PublishResult::Published,
                "plan-to-triggered horizon was not published");
        require(core->trySubmit(ngc::StartRequest{3, plan.epoch})
                    == ngc::SubmitResult::Submitted,
                "plan-to-triggered horizon did not accept start");

        std::vector<ngc::ExecutionEvent> events;
        ngc::ExecutionSnapshot completed;
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            completed = latestSnapshot(*core);
            if (completed.state == ngc::BackendState::Held) {
                break;
            }
        }

        const auto branches = selectEvents<ngc::BranchSelected>(events);
        require(branches.size() == 2
                    && branches[0].branch == plan.branch
                    && branches[0].choice == ngc::BranchChoice::Continue
                    && branches[0].continuation == move.id
                    && branches[1].branch == move.branch
                    && branches[1].choice == ngc::BranchChoice::Stop,
                "plan did not continue into the triggered item");
        const auto retired = selectEvents<ngc::ChunkRetired>(events);
        require(retired.size() == 2 && retired[0].chunk == plan.id
                    && retired[1].chunk == move.id,
                "plan-to-triggered items were not retired in order");
        const auto moves =
            selectEvents<ngc::TriggeredMoveCompleted>(events);
        require(moves.size() == 1
                    && moves[0].status
                        == ngc::TriggeredMoveStatus::ReachedTarget,
                "continued triggered move did not reach its target");
        requireNear(completed.commanded.position.x, move.target.x,
                    "continued triggered move stopped at the wrong position");
    }

    void testTriggeredJointsStopIndependentlyAndRetainState() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 70);

        constexpr ngc::DigitalInputId firstInput = 10;
        constexpr ngc::DigitalInputId secondInput = 11;
        auto move = triggeredJointMove(70, 701, 0, 801, 901);
        move.triggerRequired = true;
        require(move.triggers.push({
                    0, firstInput, ngc::InputCondition::Active,
                }) && move.triggers.push({
                    1, secondInput, ngc::InputCondition::RisingEdge,
                }),
                "joint-trigger fixtures did not fit");
        require(core->tryPublish(ngc::ExecutionItem{move})
                    == ngc::PublishResult::Published,
                "triggered joint move was not published");
        require(core->trySubmit(ngc::StartRequest{3, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "triggered joint move did not accept start");

        ngc::ExecutionSnapshot approaching;
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            takeEvents(*core);
            approaching = latestSnapshot(*core);
            if (approaching.commandedJoints.position[0] >= 0.05) {
                break;
            }
        }
        require(approaching.state == ngc::BackendState::Running
                    && approaching.activeJoints == move.joints
                    && approaching.commandedJoints.velocity[0] > 0.0
                    && approaching.commandedJoints.velocity[1] > 0.0,
                "joint trigger fixture did not establish moving joint state");

        core->setDigitalInputSample(secondInput, true);
        std::vector<ngc::ExecutionEvent> events;
        core->servoTick();
        auto firstEvents = takeEvents(*core);
        events.insert(events.end(), firstEvents.begin(), firstEvents.end());
        auto afterSecondTrigger = latestSnapshot(*core);
        core->setDigitalInputSample(firstInput, true);
        ngc::ExecutionSnapshot completed;
        auto previousAcceleration = std::array{
            afterSecondTrigger.commandedJoints.acceleration[0],
            afterSecondTrigger.commandedJoints.acceleration[1],
        };
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            completed = latestSnapshot(*core);
            for (ngc::JointId joint = 0; joint < 2; ++joint) {
                require(std::abs(completed.commandedJoints.velocity[joint])
                            <= move.limits.velocity[joint] + 1e-9,
                        "triggered joint exceeded its velocity limit");
                require(std::abs(completed.commandedJoints.acceleration[joint])
                            <= move.limits.acceleration[joint] + 1e-9,
                        "triggered joint exceeded its acceleration limit");
                require(std::abs(
                            completed.commandedJoints.acceleration[joint]
                            - previousAcceleration[joint])
                            <= move.limits.jerk[joint]
                                * core->servoPeriod() + 1e-9,
                        "triggered joint exceeded its per-tick jerk limit");
                previousAcceleration[joint] =
                    completed.commandedJoints.acceleration[joint];
            }
            if (completed.state == ngc::BackendState::Held) {
                break;
            }
        }

        const auto completions =
            selectEvents<ngc::TriggeredJointMoveCompleted>(events);
        require(completions.size() == 1
                    && completions[0].move == move.moveId
                    && completions[0].status
                        == ngc::TriggeredMoveStatus::Triggered
                    && completions[0].triggeredJoints == move.joints,
                "joint inputs did not complete every selected joint as triggered");
        require(completions[0].triggerState.position[0]
                    > completions[0].triggerState.position[1],
                "first joint did not continue independently after the second joint triggered");
        for (ngc::JointId joint = 0; joint < 2; ++joint) {
            requireNear(completions[0].stoppedState.velocity[joint], 0.0,
                        "triggered joint retained velocity");
            requireNear(completions[0].stoppedState.acceleration[joint], 0.0,
                        "triggered joint retained acceleration");
            require(completions[0].stoppedState.position[joint]
                        > completions[0].triggerState.position[joint],
                    "triggered joint did not execute its constrained stop");
        }
        require(completed.state == ngc::BackendState::Held
                    && completed.activeJoints == 0
                    && completed.lastBranch == move.branch,
                "triggered joint completion did not establish a terminal hold");

        const auto retainedPosition =
            completed.commandedJoints.position[0];
        initialize(*core, 71);
        auto relative = triggeredJointMove(71, 702, 0, 802, 902);
        relative.joints = ngc::JointMask{1};
        relative.targetMode = ngc::JointTargetMode::Relative;
        relative.target[0] = 0.1;
        require(core->tryPublish(ngc::ExecutionItem{relative})
                    == ngc::PublishResult::Published,
                "relative triggered joint move was not published");
        require(core->trySubmit(ngc::StartRequest{3, relative.epoch})
                    == ngc::SubmitResult::Submitted,
                "relative triggered joint move did not accept start");

        events.clear();
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            completed = latestSnapshot(*core);
            if (completed.state == ngc::BackendState::Held) {
                break;
            }
        }
        const auto relativeCompletions =
            selectEvents<ngc::TriggeredJointMoveCompleted>(events);
        require(relativeCompletions.size() == 1
                    && relativeCompletions[0].status
                        == ngc::TriggeredMoveStatus::ReachedTarget,
                "untriggered relative joint move did not reach its target");
        requireNear(completed.commandedJoints.position[0],
                    retainedPosition + relative.target[0],
                    "relative joint target did not use retained joint state");
    }

    void testRequiredJointTriggerFaultsAtTarget() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 75);

        auto move = triggeredJointMove(75, 751, 0, 851, 951);
        move.joints = ngc::JointMask{1};
        move.target[0] = 0.05;
        move.triggerRequired = true;
        require(move.triggers.push({
                    0, 15, ngc::InputCondition::Active,
                }),
                "required joint trigger fixture did not fit");
        ngc::assignJointPositionEnvelope(move, ngc::JointVector{});
        require(core->tryPublish(ngc::ExecutionItem{move})
                    == ngc::PublishResult::Published,
                "required joint trigger move was not published");
        require(core->trySubmit(ngc::StartRequest{3, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "required joint trigger move did not accept start");

        std::vector<ngc::ExecutionEvent> events;
        ngc::ExecutionSnapshot snapshot;
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            snapshot = latestSnapshot(*core);
            if (snapshot.state == ngc::BackendState::Faulted) {
                break;
            }
        }

        const auto faults = selectEvents<ngc::BackendFault>(events);
        require(snapshot.state == ngc::BackendState::Faulted
                    && snapshot.faultCode
                        == ngc::REQUIRED_JOINT_TRIGGER_NOT_REACHED_FAULT
                    && faults.size() == 1
                    && faults[0].code
                        == ngc::REQUIRED_JOINT_TRIGGER_NOT_REACHED_FAULT,
                "missing required joint trigger did not fault the executor");
        require(selectEvents<ngc::TriggeredJointMoveCompleted>(events).empty(),
                "missing required joint trigger reported normal completion");
        require(!core->outputState().executorEnabled,
                "missing required joint trigger did not establish safe outputs");
    }

    void testHomingControlSequence() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 80);

        ngc::JointVector initial;
        initial[0] = -0.1;
        initial[1] = 0.25;
        constexpr auto homingJoint = ngc::JointMask{1};
        require(core->trySubmit(
                    ngc::SetJointPositionRequest{
                        10, homingJoint | ngc::JointMask{1} << 1, initial,
                    }) == ngc::SubmitResult::Submitted,
                "initial homing coordinates did not fit");
        core->servoTick();
        auto events = takeEvents(*core);
        auto snapshot = latestSnapshot(*core);
        const auto coordinateRequests =
            selectEvents<ngc::RequestCompleted>(events);
        require(coordinateRequests.size() == 1
                    && coordinateRequests[0].request == 10
                    && coordinateRequests[0].succeeded,
                "stationary joint coordinate assignment was rejected");
        requireNear(snapshot.commandedJoints.position[0], initial[0],
                    "first joint coordinate was not assigned");
        requireNear(snapshot.commandedJoints.position[1], initial[1],
                    "second joint coordinate was not assigned");

        constexpr ngc::DigitalInputId input = 20;
        auto fast = triggeredJointMove(80, 801, 0, 901, 1'001);
        fast.joints = homingJoint;
        fast.targetMode = ngc::JointTargetMode::Relative;
        fast.target[0] = 0.5;
        fast.triggerRequired = true;
        require(fast.triggers.push({
                    0, input, ngc::InputCondition::Active,
                }),
                "fast-search trigger did not fit");
        const auto fastRun =
            runResumedJointMove(*core, fast, 11, {{input, 0.05}});
        const auto fastCompleted =
            selectEvents<ngc::TriggeredJointMoveCompleted>(
                fastRun.events);
        require(fastCompleted.size() == 1
                    && fastCompleted[0].status
                        == ngc::TriggeredMoveStatus::Triggered,
                "fast homing search did not stop on its input");

        auto backoff = triggeredJointMove(
            80, 802, fast.branch, 902, 1'002);
        backoff.joints = homingJoint;
        backoff.targetMode = ngc::JointTargetMode::Absolute;
        backoff.target[0] =
            fastCompleted[0].triggerState.position[0] - 0.05;
        const auto backoffRun =
            runResumedJointMove(*core, backoff, 12);
        const auto backoffCompleted =
            selectEvents<ngc::TriggeredJointMoveCompleted>(
                backoffRun.events);
        require(backoffCompleted.size() == 1
                    && backoffCompleted[0].status
                        == ngc::TriggeredMoveStatus::ReachedTarget,
                "fixed homing backoff did not reach its target");

        auto slow = triggeredJointMove(
            80, 803, backoff.branch, 903, 1'003);
        slow.joints = homingJoint;
        slow.targetMode = ngc::JointTargetMode::Relative;
        slow.target[0] = 0.15;
        slow.limits.velocity[0] = 0.1;
        slow.triggerRequired = true;
        require(slow.triggers.push({
                    0, input, ngc::InputCondition::Active,
                }),
                "slow-latch trigger did not fit");
        const auto slowTrigger =
            backoffCompleted[0].stoppedState.position[0] + 0.04;
        const auto slowRun =
            runResumedJointMove(*core, slow, 13, {{input, slowTrigger}});
        const auto slowCompleted =
            selectEvents<ngc::TriggeredJointMoveCompleted>(
                slowRun.events);
        require(slowCompleted.size() == 1
                    && slowCompleted[0].status
                        == ngc::TriggeredMoveStatus::Triggered,
                "slow homing latch did not stop on its input");

        auto calibrated = slowCompleted[0].stoppedState.position;
        calibrated[0] +=
            -0.25 - slowCompleted[0].triggerState.position[0];
        require(core->trySubmit(
                    ngc::SetJointPositionRequest{
                        14, homingJoint, calibrated,
                    }) == ngc::SubmitResult::Submitted,
                "latched coordinate assignment did not fit");
        core->servoTick();
        events = takeEvents(*core);
        snapshot = latestSnapshot(*core);
        const auto calibratedRequests =
            selectEvents<ngc::RequestCompleted>(events);
        require(calibratedRequests.size() == 1
                    && calibratedRequests[0].request == 14
                    && calibratedRequests[0].succeeded,
                "latched coordinate assignment was rejected");
        requireNear(snapshot.commandedJoints.position[0],
                    calibrated[0],
                    "latched coordinate assignment used the wrong position");
        requireNear(snapshot.commandedJoints.position[1], initial[1],
                    "masked coordinate assignment changed another joint");

        auto finalMove = triggeredJointMove(
            80, 804, slow.branch, 904, 1'004);
        finalMove.joints = homingJoint;
        finalMove.targetMode = ngc::JointTargetMode::Absolute;
        finalMove.target[0] = 0.1;
        const auto finalRun =
            runResumedJointMove(*core, finalMove, 15);
        const auto finalCompleted =
            selectEvents<ngc::TriggeredJointMoveCompleted>(
                finalRun.events);
        require(finalCompleted.size() == 1
                    && finalCompleted[0].status
                        == ngc::TriggeredMoveStatus::ReachedTarget,
                "final homing move did not reach its target");
        requireNear(finalRun.snapshot.commandedJoints.position[0],
                    finalMove.target[0],
                    "final homing move stopped at the wrong coordinate");
        requireNear(finalRun.snapshot.commandedJoints.position[1],
                    initial[1],
                    "homing sequence changed an unselected joint");
    }

    JointMoveRun runInitialJointInputCheck(
        const bool inputLevel) {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 81);

        auto move = triggeredJointMove(
            81, 811, 0, 911, 1'011);
        move.joints = ngc::JointMask{1};
        move.targetMode = ngc::JointTargetMode::Absolute;
        move.target[0] = 0.0;
        move.triggers = {};
        require(move.triggers.push({
                    0, 21, ngc::InputCondition::Inactive,
                }),
                "initial joint-input check trigger did not fit");
        move.triggerRequired = true;
        move.checkTriggersAtStart = true;
        ngc::assignJointPositionEnvelope(move, ngc::JointVector{});
        core->setDigitalInputSample(21, inputLevel);
        require(core->tryPublish(ngc::ExecutionItem{move})
                    == ngc::PublishResult::Published,
                "initial joint-input check was not published");
        require(core->trySubmit(ngc::StartRequest{3, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "initial joint-input check did not accept start");

        core->servoTick();

        return {
            .events = takeEvents(*core),
            .snapshot = latestSnapshot(*core),
        };
    }

    void testInitialJointInputCheckRequiresExpectedLevel() {
        const auto released = runInitialJointInputCheck(false);
        const auto releasedCompletions =
            selectEvents<ngc::TriggeredJointMoveCompleted>(
                released.events);
        require(released.snapshot.state == ngc::BackendState::Held
                    && releasedCompletions.size() == 1
                    && releasedCompletions[0].status
                        == ngc::TriggeredMoveStatus::Triggered,
                "released joint input was not accepted at move start");

        const auto active = runInitialJointInputCheck(true);
        const auto faults = selectEvents<ngc::BackendFault>(active.events);
        require(active.snapshot.state == ngc::BackendState::Faulted
                    && active.snapshot.faultCode
                        == ngc::REQUIRED_JOINT_TRIGGER_NOT_REACHED_FAULT
                    && faults.size() == 1,
                "active joint input did not fault the required release check");
    }

    void testControlledStopAbortsTriggeredJointMove() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 90);

        auto move = triggeredJointMove(90, 901, 0, 1'001, 1'101);
        require(core->tryPublish(ngc::ExecutionItem{move})
                    == ngc::PublishResult::Published,
                "controlled-stop fixture was not published");
        require(core->trySubmit(ngc::ResumeRequest{10, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "controlled-stop fixture resume did not fit");

        ngc::ExecutionSnapshot moving;
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            takeEvents(*core);
            moving = latestSnapshot(*core);
            if (moving.commandedJoints.position[0] >= 0.05) {
                break;
            }
        }
        require(moving.state == ngc::BackendState::Running
                    && moving.commandedJoints.velocity[0] > 0.0,
                "controlled-stop fixture did not establish motion");

        require(core->trySubmit(
                    ngc::SetJointPositionRequest{
                        11, ngc::JointMask{1}, {},
                    }) == ngc::SubmitResult::Submitted,
                "moving coordinate-assignment rejection did not fit");
        core->servoTick();
        auto events = takeEvents(*core);
        auto snapshot = latestSnapshot(*core);
        const auto rejectedAssignments =
            selectEvents<ngc::RequestCompleted>(events);
        require(std::ranges::any_of(
                    rejectedAssignments, [](const auto &completed) {
                        return completed.request == 11
                            && !completed.succeeded;
                    }),
                "moving joint coordinate assignment was not rejected");

        require(core->trySubmit(ngc::ControlledStopRequest{12})
                    == ngc::SubmitResult::Submitted,
                "controlled stop did not fit");
        auto sawHolding = false;
        auto previousAcceleration =
            snapshot.commandedJoints.acceleration[0];
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            snapshot = latestSnapshot(*core);
            sawHolding = sawHolding
                || snapshot.state == ngc::BackendState::Holding;
            require(std::abs(
                        snapshot.commandedJoints.acceleration[0]
                        - previousAcceleration)
                        <= move.limits.jerk[0]
                            * core->servoPeriod() + 1e-9,
                    "controlled joint stop exceeded its per-tick jerk limit");
            previousAcceleration =
                snapshot.commandedJoints.acceleration[0];
            if (snapshot.state == ngc::BackendState::Held) {
                break;
            }
        }

        const auto requests =
            selectEvents<ngc::RequestCompleted>(events);
        require(std::ranges::any_of(
                    requests, [](const auto &completed) {
                        return completed.request == 12
                            && completed.succeeded;
                    }),
                "controlled joint stop was not acknowledged");
        const auto completions =
            selectEvents<ngc::TriggeredJointMoveCompleted>(events);
        require(completions.size() == 1
                    && completions[0].status
                        == ngc::TriggeredMoveStatus::Aborted
                    && completions[0].triggeredJoints == 0,
                "controlled joint stop did not abort without fabricating triggers");
        const auto held = selectEvents<ngc::BackendHeld>(events);
        require(sawHolding
                    && std::ranges::any_of(
                        held, [](const auto &event) {
                            return event.reason
                                == ngc::BackendHoldReason::ControlledStop;
                        }),
                "controlled joint stop did not report its holding lifecycle");
        require(snapshot.state == ngc::BackendState::Held
                    && snapshot.commandedJoints.position[0]
                        > moving.commandedJoints.position[0]
                    && snapshot.commandedJoints.position[0]
                        < move.target[0],
                "controlled joint stop did not brake before the target");
        requireNear(snapshot.commandedJoints.velocity[0], 0.0,
                    "controlled joint stop retained velocity");
        requireNear(snapshot.commandedJoints.acceleration[0], 0.0,
                    "controlled joint stop retained acceleration");
    }

    void testControlledStopAbortsAxisTriggeredMove() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 91);

        const auto move =
            triggeredMove(91, 911, 0, 1'011, 1'111, 1.0);
        require(core->tryPublish(ngc::ExecutionItem{move})
                    == ngc::PublishResult::Published,
                "axis controlled-stop fixture was not published");
        require(core->trySubmit(ngc::ResumeRequest{10, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "axis controlled-stop fixture resume did not fit");

        ngc::ExecutionSnapshot moving;
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            takeEvents(*core);
            moving = latestSnapshot(*core);
            if (moving.commanded.position.x >= 0.05) {
                break;
            }
        }
        require(moving.state == ngc::BackendState::Running
                    && moving.commanded.velocity.x > 0.0,
                "axis controlled-stop fixture did not establish motion");
        require(core->trySubmit(ngc::ControlledStopRequest{11})
                    == ngc::SubmitResult::Submitted,
                "axis controlled stop did not fit");

        std::vector<ngc::ExecutionEvent> events;
        ngc::ExecutionSnapshot snapshot;
        auto sawHolding = false;
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            snapshot = latestSnapshot(*core);
            sawHolding = sawHolding
                || snapshot.state == ngc::BackendState::Holding;
            if (snapshot.state == ngc::BackendState::Held) {
                break;
            }
        }

        const auto completions =
            selectEvents<ngc::TriggeredMoveCompleted>(events);
        require(completions.size() == 1
                    && completions[0].status
                        == ngc::TriggeredMoveStatus::Aborted,
                "axis controlled stop did not abort the triggered move");
        const auto held = selectEvents<ngc::BackendHeld>(events);
        require(sawHolding
                    && std::ranges::any_of(
                        held, [](const auto &event) {
                            return event.reason
                                == ngc::BackendHoldReason::ControlledStop;
                        }),
                "axis controlled stop did not report its holding lifecycle");
        require(snapshot.commanded.position.x
                    > moving.commanded.position.x
                    && snapshot.commanded.position.x < move.target.x,
                "axis controlled stop did not brake before the target");
        requireNear(snapshot.commanded.velocity.x, 0.0,
                    "axis controlled stop retained velocity");
        requireNear(snapshot.commanded.acceleration.x, 0.0,
                    "axis controlled stop retained acceleration");
    }

    void testControlledStopCancelsOrdinaryPlan() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(
            0.01, controlledStopConfiguration());
        initialize(*core, 92);

        auto active =
            linearChunk(92, 921, 0, 1'021, 1'121, 0.0, 1.0, 1.0);
        auto queued =
            linearChunk(92, 922, active.branch, 1'022, 1'122, 1.0, 2.0, 1.0);
        require(active.markers.push({1'201, 0, 0.1})
                    && active.markers.push({1'202, 0, 0.9})
                    && queued.markers.push({1'203, 0, 0.0})
                    && active.events.push({
                        0, ngc::SpindleEvent{
                            true, ngc::Direction::CW, 1'000.0,
                        },
                    })
                    && queued.events.push({
                        0, ngc::SpindleEvent{},
                    }),
                "controlled-stop markers did not fit");
        require(core->tryPublish(active)
                    == ngc::PublishResult::Published
                    && core->tryPublish(queued)
                        == ngc::PublishResult::Published,
                "controlled-stop plan horizon was not published");
        require(core->trySubmit(ngc::StartRequest{10, active.epoch})
                    == ngc::SubmitResult::Submitted,
                "controlled-stop plan start did not fit");

        std::vector<ngc::ExecutionEvent> events;
        ngc::ExecutionSnapshot moving;
        for (auto tick = 0; tick < 25; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            moving = latestSnapshot(*core);
        }
        require(moving.state == ngc::BackendState::Running
                    && moving.commanded.position.x > 0.2
                    && moving.commanded.velocity.x > 0.0,
                "ordinary controlled-stop fixture did not establish motion");
        require(core->outputState().spindle.enabled,
                "active controlled-stop spindle event was not applied");
        require(core->trySubmit(ngc::ControlledStopRequest{11})
                    == ngc::SubmitResult::Submitted,
                "ordinary controlled stop did not fit");

        auto previousAcceleration = moving.commanded.acceleration.x;
        auto sawHolding = false;
        ngc::ExecutionSnapshot stopped;
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            stopped = latestSnapshot(*core);
            sawHolding = sawHolding
                || stopped.state == ngc::BackendState::Holding;
            require(std::abs(stopped.commanded.acceleration.x)
                        <= 2.0 + 1e-9,
                    "ordinary controlled stop exceeded its acceleration limit");
            require(std::abs(
                        stopped.commanded.acceleration.x
                        - previousAcceleration)
                        <= 8.0 * core->servoPeriod() + 1e-8,
                    "ordinary controlled stop exceeded its per-tick jerk limit");
            previousAcceleration = stopped.commanded.acceleration.x;
            if (stopped.state == ngc::BackendState::Held) {
                break;
            }
        }

        require(sawHolding && stopped.state == ngc::BackendState::Held,
                "ordinary controlled stop did not complete its holding lifecycle");
        require(stopped.commanded.position.x
                    > moving.commanded.position.x
                    && stopped.commanded.position.x < 1.0,
                "ordinary controlled stop did not brake before the plan endpoint");
        requireNear(stopped.commanded.velocity.x, 0.0,
                    "ordinary controlled stop retained velocity");
        requireNear(stopped.commanded.acceleration.x, 0.0,
                    "ordinary controlled stop retained acceleration");
        require(stopped.queuedExecutionItems == 0,
                "ordinary controlled stop retained its queued horizon");

        const auto requests =
            selectEvents<ngc::RequestCompleted>(events);
        require(std::ranges::any_of(
                    requests, [](const auto &completed) {
                        return completed.request == 11
                            && completed.succeeded;
                    }),
                "ordinary controlled stop was not acknowledged");
        const auto retired = selectEvents<ngc::ChunkRetired>(events);
        require(retired.size() == 2
                    && retired[0].chunk == active.id
                    && retired[1].chunk == queued.id,
                "ordinary controlled stop did not retire its horizon in order");
        const auto held = selectEvents<ngc::BackendHeld>(events);
        require(held.size() == 1
                    && held[0].reason
                        == ngc::BackendHoldReason::ControlledStop,
                "ordinary controlled stop did not report its terminal reason");
        const auto markers =
            selectEvents<ngc::ExecutionMarkerReached>(events);
        require(markers.size() == 1 && markers[0].marker == 1'201,
                "ordinary controlled stop emitted a marker beyond its cursor");
        require(core->outputState().spindle.enabled,
                "ordinary controlled stop applied an abandoned spindle event");

        require(core->tryPublish(
                    linearChunk(92, 923, 0, 1'023, 1'123, 0.0, 1.0, 1.0))
                    == ngc::PublishResult::Published,
                "same-epoch resume rejection fixture was not published");
        require(core->trySubmit(ngc::ResumeRequest{12, 92})
                    == ngc::SubmitResult::Submitted,
                "same-epoch resume rejection did not fit");
        core->servoTick();
        const auto resumeEvents = takeEvents(*core);
        latestSnapshot(*core);
        require(std::ranges::any_of(
                    selectEvents<ngc::RequestCompleted>(resumeEvents),
                    [](const auto &completed) {
                        return completed.request == 12
                            && !completed.succeeded;
                    }),
                "ordinary controlled stop allowed its abandoned epoch to resume");
    }

    void testFeedHoldPreservesAndResumesAxisTriggeredMove() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 93);

        const auto move =
            triggeredMove(93, 930, 0, 931, 932, 1.0);
        require(core->tryPublish(move)
                    == ngc::PublishResult::Published,
                "triggered feed-hold move was not published");
        require(core->trySubmit(ngc::StartRequest{3, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "triggered feed-hold move start did not fit");

        auto moving = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            takeEvents(*core);
            moving = latestSnapshot(*core);
            if (moving.commanded.position.x >= 0.1) {
                break;
            }
        }
        require(moving.state == ngc::BackendState::Running
                    && moving.commanded.velocity.x > 0.0,
                "triggered feed-hold fixture did not establish motion");
        require(core->trySubmit(ngc::FeedHoldRequest{4})
                    == ngc::SubmitResult::Submitted,
                "triggered feed hold did not fit");

        core->servoTick();
        auto events = takeEvents(*core);
        auto previous = latestSnapshot(*core);
        require(previous.state == ngc::BackendState::Holding,
                "triggered feed hold did not expose its braking state");
        require(core->trySubmit(ngc::FeedHoldRequest{5})
                    == ngc::SubmitResult::Submitted,
                "duplicate triggered feed hold did not fit");

        auto held = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto currentEvents = takeEvents(*core);
            events.insert(
                events.end(), currentEvents.begin(), currentEvents.end());
            const auto current = latestSnapshot(*core);
            require(current.commanded.position.x
                        + 1e-12 >= previous.commanded.position.x,
                    "triggered feed hold moved backward");
            require(std::abs(current.commanded.velocity.x)
                        <= move.limits.velocity.x + 1e-9,
                    "triggered feed hold exceeded its velocity limit");
            require(std::abs(current.commanded.acceleration.x)
                        <= move.limits.acceleration.x + 1e-9,
                    "triggered feed hold exceeded its acceleration limit");
            require(std::abs(
                        current.commanded.acceleration.x
                        - previous.commanded.acceleration.x)
                        <= move.limits.jerk.x * core->servoPeriod() + 1e-9,
                    "triggered feed hold exceeded its per-tick jerk limit");
            previous = current;
            if (current.state == ngc::BackendState::Held) {
                held = current;
                break;
            }
        }

        require(held.state == ngc::BackendState::Held
                    && held.commanded.position.x > moving.commanded.position.x
                    && held.commanded.position.x < move.target.x,
                "triggered feed hold did not retain an interior approach");
        requireNear(held.commanded.velocity.x, 0.0,
                    "triggered feed hold retained velocity");
        requireNear(held.commanded.acceleration.x, 0.0,
                    "triggered feed hold retained acceleration");
        require(selectEvents<ngc::TriggeredMoveCompleted>(events).empty()
                    && selectEvents<ngc::BranchSelected>(events).empty()
                    && selectEvents<ngc::ChunkRetired>(events).empty(),
                "triggered feed hold completed or retired the active move");
        require(std::ranges::any_of(
                    selectEvents<ngc::BackendHeld>(events),
                    [](const auto &event) {
                        return event.reason
                            == ngc::BackendHoldReason::FeedHold;
                    }),
                "triggered feed hold did not report its hold reason");
        const auto holdRequests =
            selectEvents<ngc::RequestCompleted>(events);
        require(std::ranges::any_of(
                    holdRequests, [](const auto &completed) {
                        return completed.request == 4
                            && completed.succeeded;
                    })
                    && std::ranges::any_of(
                        holdRequests, [](const auto &completed) {
                            return completed.request == 5
                                && !completed.succeeded;
                        }),
                "triggered feed hold request results were incorrect");

        for (auto tick = 0; tick < 5; ++tick) {
            core->servoTick();
            takeEvents(*core);
            const auto stationary = latestSnapshot(*core);
            requireNear(
                stationary.commanded.position.x,
                held.commanded.position.x,
                "held triggered move advanced without Resume");
        }

        require(core->trySubmit(ngc::ResumeRequest{6, move.epoch + 1})
                    == ngc::SubmitResult::Submitted,
                "stale triggered Resume did not fit");
        core->servoTick();
        const auto staleEvents = takeEvents(*core);
        latestSnapshot(*core);
        require(std::ranges::any_of(
                    selectEvents<ngc::RequestCompleted>(staleEvents),
                    [](const auto &completed) {
                        return completed.request == 6
                            && !completed.succeeded;
                    }),
                "triggered feed hold accepted a stale Resume");

        require(core->trySubmit(ngc::ResumeRequest{7, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "triggered feed-hold Resume did not fit");
        events.clear();
        auto completed = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto currentEvents = takeEvents(*core);
            events.insert(
                events.end(), currentEvents.begin(), currentEvents.end());
            completed = latestSnapshot(*core);
            if (completed.state == ngc::BackendState::Held) {
                break;
            }
        }

        const auto completions =
            selectEvents<ngc::TriggeredMoveCompleted>(events);
        require(completions.size() == 1
                    && completions[0].status
                        == ngc::TriggeredMoveStatus::ReachedTarget,
                "resumed triggered move did not reach its target");
        requireNear(completed.commanded.position.x, move.target.x,
                    "resumed triggered move lost its original target");
        require(std::ranges::any_of(
                    selectEvents<ngc::RequestCompleted>(events),
                    [](const auto &request) {
                        return request.request == 7
                            && request.succeeded;
                    }),
                "triggered feed-hold Resume was not acknowledged");
    }

    void testAxisTriggerDuringFeedHoldBrakingCompletesNormally() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 94);

        constexpr ngc::DigitalInputId input = 8;
        const auto move = triggeredMove(
            94, 940, 0, 941, 942, 1.0, input,
            ngc::InputCondition::RisingEdge);
        core->setDigitalInputSample(input, false);
        require(core->tryPublish(move)
                    == ngc::PublishResult::Published,
                "feed-hold trigger fixture was not published");
        require(core->trySubmit(ngc::StartRequest{3, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "feed-hold trigger fixture start did not fit");

        auto moving = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            takeEvents(*core);
            moving = latestSnapshot(*core);
            if (moving.commanded.position.x >= 0.1) {
                break;
            }
        }
        require(moving.commanded.velocity.x > 0.0,
                "feed-hold trigger fixture did not establish motion");
        require(core->trySubmit(ngc::FeedHoldRequest{4})
                    == ngc::SubmitResult::Submitted,
                "feed-hold trigger request did not fit");
        core->servoTick();
        auto events = takeEvents(*core);
        const auto braking = latestSnapshot(*core);
        require(braking.state == ngc::BackendState::Holding
                    && braking.commanded.velocity.x > 0.0,
                "feed-hold trigger fixture did not begin braking");

        core->setDigitalInputSample(input, true);
        const auto triggerPosition = braking.commanded.position.x;
        auto completed = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            auto currentEvents = takeEvents(*core);
            events.insert(
                events.end(), currentEvents.begin(), currentEvents.end());
            completed = latestSnapshot(*core);
            if (completed.state == ngc::BackendState::Held) {
                break;
            }
        }

        const auto completions =
            selectEvents<ngc::TriggeredMoveCompleted>(events);
        require(completions.size() == 1
                    && completions[0].status
                        == ngc::TriggeredMoveStatus::Triggered,
                "input sampled during feed-hold braking did not trigger");
        requireNear(completions[0].triggerState.position.x,
                    triggerPosition,
                    "feed-hold braking did not latch the sampled trigger state");
        require(completions[0].stoppedState.position.x
                    > completions[0].triggerState.position.x
                    && completions[0].stoppedState.position.x
                        < move.target.x,
                "trigger during feed-hold braking lost its constrained stop");
        require(std::ranges::none_of(
                    selectEvents<ngc::BackendHeld>(events),
                    [](const auto &event) {
                        return event.reason
                            == ngc::BackendHoldReason::FeedHold;
                    }),
                "trigger during braking entered a transient feed-held state");
        require(std::ranges::any_of(
                    selectEvents<ngc::BackendHeld>(events),
                    [](const auto &event) {
                        return event.reason
                            == ngc::BackendHoldReason::StopBranch;
                    }),
                "trigger during braking did not complete at the stop branch");
    }

    void testControlledStopAbortsFeedHeldAxisTriggeredMove() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 95);

        const auto move =
            triggeredMove(95, 950, 0, 951, 952, 1.0);
        require(core->tryPublish(move)
                    == ngc::PublishResult::Published,
                "feed-held controlled-stop fixture was not published");
        require(core->trySubmit(ngc::StartRequest{3, move.epoch})
                    == ngc::SubmitResult::Submitted,
                "feed-held controlled-stop fixture start did not fit");

        auto moving = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            takeEvents(*core);
            moving = latestSnapshot(*core);
            if (moving.commanded.position.x >= 0.1) {
                break;
            }
        }
        require(moving.commanded.velocity.x > 0.0,
                "feed-held controlled-stop fixture did not establish motion");
        require(core->trySubmit(ngc::FeedHoldRequest{4})
                    == ngc::SubmitResult::Submitted,
                "feed-held controlled-stop hold did not fit");

        auto held = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 1'000; ++tick) {
            core->servoTick();
            takeEvents(*core);
            held = latestSnapshot(*core);
            if (held.state == ngc::BackendState::Held) {
                break;
            }
        }
        require(held.state == ngc::BackendState::Held
                    && held.commanded.position.x < move.target.x,
                "controlled-stop fixture did not reach a feed-held state");

        require(core->trySubmit(ngc::ControlledStopRequest{5})
                    == ngc::SubmitResult::Submitted,
                "feed-held controlled stop did not fit");
        core->servoTick();
        const auto events = takeEvents(*core);
        const auto stopped = latestSnapshot(*core);

        const auto completions =
            selectEvents<ngc::TriggeredMoveCompleted>(events);
        require(completions.size() == 1
                    && completions[0].status
                        == ngc::TriggeredMoveStatus::Aborted,
                "controlled stop did not abort the feed-held move");
        requireNear(stopped.commanded.position.x,
                    held.commanded.position.x,
                    "controlled stop moved the feed-held position");
        require(std::ranges::any_of(
                    selectEvents<ngc::BackendHeld>(events),
                    [](const auto &event) {
                        return event.reason
                            == ngc::BackendHoldReason::ControlledStop;
                    }),
                "feed-held controlled stop did not report its hold reason");
        require(std::ranges::any_of(
                    selectEvents<ngc::RequestCompleted>(events),
                    [](const auto &completed) {
                        return completed.request == 5
                            && completed.succeeded;
                    }),
                "feed-held controlled stop was not acknowledged");
    }

    void testFeedHoldPreservesAndResumesOrdinaryPlan() {
        constexpr auto servoPeriod = 0.01;
        constexpr auto accelerationLimit = 1.0;
        constexpr auto jerkLimit = 4.0;
        auto core = std::make_unique<ngc::ProductionExecutorCore>(
            servoPeriod,
            feedHoldConfiguration(accelerationLimit, jerkLimit));
        initialize(*core, 93);

        auto chunk =
            linearChunk(93, 930, 0, 931, 932, 0.0, 10.0, 10.0);
        appendLinearSpan(chunk, 933, 10.0, 11.0, 1.0);
        require(chunk.markers.push({933, 0, 0.05})
                    && chunk.markers.push({934, 0, 0.2})
                    && chunk.events.push({
                        0, ngc::SpindleEvent{
                            true, ngc::Direction::CW, 1'500.0,
                        },
                    })
                    && chunk.events.push({
                        1, ngc::SpindleEvent{},
                    }),
                "feed-hold marker fixtures did not fit");
        require(core->tryPublish(chunk)
                    == ngc::PublishResult::Published,
                "feed-hold plan was not published");
        require(core->trySubmit(ngc::StartRequest{3, 93})
                    == ngc::SubmitResult::Submitted,
                "feed-hold plan start did not fit");

        auto previous = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 20; ++tick) {
            core->servoTick();
            takeEvents(*core);
            previous = latestSnapshot(*core);
        }
        require(core->trySubmit(ngc::FeedHoldRequest{4})
                    == ngc::SubmitResult::Submitted,
                "feed hold did not fit");
        require(core->outputState().spindle.enabled,
                "feed-hold fixture did not apply its initial spindle event");

        std::vector<ngc::ExecutionEvent> events;
        auto sawHolding = false;
        auto held = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 500; ++tick) {
            core->servoTick();
            auto currentEvents = takeEvents(*core);
            events.insert(
                events.end(), currentEvents.begin(), currentEvents.end());
            const auto current = latestSnapshot(*core);
            sawHolding = sawHolding
                || current.state == ngc::BackendState::Holding;
            require(current.commanded.position.x
                        + 1e-12 >= previous.commanded.position.x,
                    "feed hold moved backward on the retained path");
            require(current.commanded.velocity.x >= -1e-12
                        && current.commanded.velocity.x <= 1.0 + 1e-9,
                    "feed hold produced an invalid path velocity");
            require(std::abs(current.commanded.acceleration.x)
                        <= accelerationLimit * 1.01 + 1e-9,
                    "feed hold exceeded its acceleration limit");
            previous = current;
            if (current.state == ngc::BackendState::Held) {
                held = current;
                break;
            }
        }

        require(sawHolding,
                "feed hold did not expose its braking state");
        require(held.state == ngc::BackendState::Held,
                "feed hold did not reach a stationary held state");
        requireNear(held.executionRate, 0.0,
                    "feed hold retained a nonzero execution rate");
        requireNear(held.commanded.velocity.x, 0.0,
                    "feed hold retained commanded velocity");
        requireNear(held.commanded.acceleration.x, 0.0,
                    "feed hold retained commanded acceleration");
        require(held.spanProgress > 0.02 && held.spanProgress < 0.2,
                "feed hold did not preserve an interior plan cursor");
        require(core->outputState().spindle.enabled,
                "feed hold applied a future spindle event");

        const auto holdRequests =
            selectEvents<ngc::RequestCompleted>(events);
        require(std::ranges::any_of(
                    holdRequests, [](const auto &completed) {
                        return completed.request == 4
                            && completed.succeeded;
                    }),
                "feed hold was not acknowledged");
        const auto heldEvents =
            selectEvents<ngc::BackendHeld>(events);
        require(std::ranges::any_of(
                    heldEvents, [](const auto &event) {
                        return event.reason
                            == ngc::BackendHoldReason::FeedHold;
                    }),
                "feed hold did not report its hold reason");
        const auto markersBeforeResume =
            selectEvents<ngc::ExecutionMarkerReached>(events);
        require(std::ranges::none_of(
                    markersBeforeResume, [](const auto &marker) {
                        return marker.marker == 934;
                    }),
                "feed hold emitted a marker beyond its held cursor");

        for (auto tick = 0; tick < 5; ++tick) {
            core->servoTick();
            takeEvents(*core);
            const auto stationary = latestSnapshot(*core);
            requireNear(
                stationary.commanded.position.x,
                held.commanded.position.x,
                "held plan cursor advanced without Resume");
            requireNear(
                stationary.spanProgress, held.spanProgress,
                "held span progress advanced without Resume");
            require(core->outputState().spindle.enabled,
                    "held plan advanced its scheduled-event cursor");
        }

        require(core->trySubmit(ngc::ResumeRequest{5, 93})
                    == ngc::SubmitResult::Submitted,
                "feed resume did not fit");
        auto resumedRate = false;
        auto sawFutureMarker = false;
        auto markerCounts = std::array<int, 2>{};
        for (const auto &marker : markersBeforeResume) {
            if (marker.marker == 933) {
                ++markerCounts[0];
            }
        }
        previous = held;
        for (auto tick = 0; tick < 1'500; ++tick) {
            core->servoTick();
            auto currentEvents = takeEvents(*core);
            const auto currentMarkers =
                selectEvents<ngc::ExecutionMarkerReached>(
                    currentEvents);
            for (const auto &marker : currentMarkers) {
                if (marker.marker == 933) {
                    ++markerCounts[0];
                } else if (marker.marker == 934) {
                    ++markerCounts[1];
                    sawFutureMarker = true;
                }
            }
            events.insert(
                events.end(), currentEvents.begin(), currentEvents.end());
            const auto current = latestSnapshot(*core);
            require(current.commanded.position.x
                        + 1e-12 >= previous.commanded.position.x,
                    "feed resume moved backward on the retained path");
            require(std::abs(current.commanded.acceleration.x)
                        <= accelerationLimit * 1.01 + 1e-9,
                    "feed resume exceeded its acceleration limit");
            resumedRate = resumedRate
                || current.executionRate >= 1.0 - 1e-10;
            previous = current;
            if (resumedRate && sawFutureMarker
                && !core->outputState().spindle.enabled) {
                break;
            }
        }

        require(resumedRate,
                "feed resume did not restore the full execution rate");
        require(sawFutureMarker,
                "feed resume did not continue through a future marker");
        require(!core->outputState().spindle.enabled,
                "feed resume did not apply the future spindle event");
        require(markerCounts[0] == 1 && markerCounts[1] == 1,
                "feed hold/resume repeated or lost an execution marker");
        const auto resumeRequests =
            selectEvents<ngc::RequestCompleted>(events);
        require(std::ranges::any_of(
                    resumeRequests, [](const auto &completed) {
                        return completed.request == 5
                            && completed.succeeded;
                    }),
                "feed resume was not acknowledged");
    }

    void testFeedRetimingFaultsAtStopBranch() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(
            0.01, feedHoldConfiguration(0.2, 0.4));
        initialize(*core, 94);

        auto chunk =
            linearChunk(94, 940, 0, 941, 942, 0.0, 0.2, 0.2);
        require(chunk.events.push({
                    0, ngc::SpindleEvent{
                        true, ngc::Direction::CW, 900.0,
                    },
                }),
                "feed-retiming fault spindle fixture did not fit");
        require(core->tryPublish(chunk)
                    == ngc::PublishResult::Published,
                "short feed-hold plan was not published");
        require(core->trySubmit(ngc::StartRequest{3, 94})
                    == ngc::SubmitResult::Submitted,
                "short feed-hold plan start did not fit");
        core->servoTick();
        takeEvents(*core);
        latestSnapshot(*core);
        require(core->trySubmit(ngc::FeedHoldRequest{4})
                    == ngc::SubmitResult::Submitted,
                "short-plan feed hold did not fit");

        std::vector<ngc::ExecutionEvent> events;
        auto snapshot = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 100; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            snapshot = latestSnapshot(*core);
            if (snapshot.state == ngc::BackendState::Faulted) {
                break;
            }
        }

        require(snapshot.state == ngc::BackendState::Faulted,
                "feed retiming entered a stop branch");
        const auto faults = selectEvents<ngc::BackendFault>(events);
        require(faults.size() == 1 && faults[0].code == 5,
                "stop-branch feed-retiming fault was not reported");
        require(std::ranges::none_of(
                    selectEvents<ngc::BranchSelected>(events),
                    [](const auto &branch) {
                        return branch.choice == ngc::BranchChoice::Stop;
                    }),
                "feed retiming selected a stop branch before faulting");
        require(!core->outputState().spindle.enabled,
                "feed-retiming fault did not establish a safe spindle output");
    }

    void testFeedHoldContinuesAcrossDependentChunks() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(
            0.01, feedHoldConfiguration());
        initialize(*core, 95);

        const auto first =
            linearChunk(95, 950, 0, 951, 952, 0.0, 0.2, 0.2);
        const auto second =
            linearChunk(95, 953, 951, 954, 955, 0.2, 2.2, 2.0);
        require(core->tryPublish(first)
                    == ngc::PublishResult::Published
                    && core->tryPublish(second)
                        == ngc::PublishResult::Published,
                "dependent feed-hold chunks were not published");
        require(core->trySubmit(ngc::StartRequest{3, 95})
                    == ngc::SubmitResult::Submitted,
                "dependent feed-hold plan start did not fit");
        for (auto tick = 0; tick < 5; ++tick) {
            core->servoTick();
            takeEvents(*core);
            latestSnapshot(*core);
        }
        require(core->trySubmit(ngc::FeedHoldRequest{4})
                    == ngc::SubmitResult::Submitted,
                "dependent-plan feed hold did not fit");

        std::vector<ngc::ExecutionEvent> events;
        auto snapshot = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 500; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            snapshot = latestSnapshot(*core);
            if (snapshot.state == ngc::BackendState::Held
                || snapshot.state == ngc::BackendState::Faulted) {
                break;
            }
        }

        require(snapshot.state == ngc::BackendState::Held,
                "feed hold failed while crossing a dependent chunk");
        require(snapshot.activeChunk == second.id,
                "feed hold did not retain the continuation chunk");
        require(snapshot.commanded.position.x > first.branchState.position.x,
                "feed hold did not advance across the chunk boundary");
        const auto firstBranch = first.branch;
        const auto secondId = second.id;
        require(std::ranges::any_of(
                    selectEvents<ngc::BranchSelected>(events),
                    [firstBranch, secondId](const auto &branch) {
                        return branch.branch == firstBranch
                            && branch.choice
                                == ngc::BranchChoice::Continue
                            && branch.continuation == secondId;
                    }),
                "feed hold did not select the dependent continuation");
        require(selectEvents<ngc::BackendFault>(events).empty(),
                "feed hold faulted at a valid continuation boundary");
    }

    void testIncrementalJointGroupJogReachesTarget() {
        ngc::ProductionExecutorConfiguration configuration;
        auto &x = configuration.axes[
            static_cast<std::size_t>(ngc::AxisId::X)];
        x.joints = ngc::JointMask{1} | ngc::JointMask{1} << 1;
        x.coordinateScale[0] = 1.0;
        x.coordinateScale[1] = 1.0;
        auto core = std::make_unique<ngc::ProductionExecutorCore>(
            0.01, configuration);
        initialize(*core, 50);

        const ngc::StartIncrementalJogRequest request{
            .id = 10,
            .jog = 101,
            .target = {
                .type = ngc::JogTargetType::JointGroup,
                .joints = ngc::JointMask{1}
                    | ngc::JointMask{1} << 1,
            },
            .distance = 0.25,
            .velocity = 0.5,
            .limits = jogLimits(),
            .stopLimits = jogLimits(),
        };
        require(core->trySubmit(request) == ngc::SubmitResult::Submitted,
                "incremental joint-group jog did not fit");

        const auto run = runJogUntilHeld(*core);
        const auto requests =
            selectEvents<ngc::RequestCompleted>(run.events);
        require(std::ranges::any_of(
                    requests, [&](const auto &completed) {
                        return completed.request == request.id
                            && completed.succeeded;
                    }),
                "incremental joint-group jog was not acknowledged");
        const auto stopped = selectEvents<ngc::JogStopped>(run.events);
        require(stopped.size() == 1
                    && stopped[0].jog == request.jog
                    && stopped[0].reason
                        == ngc::JogStopReason::TargetReached,
                "incremental joint-group jog did not report target completion");
        requireNear(run.snapshot.commandedJoints.position[0], 0.25,
                    "incremental jog missed the first joint target");
        requireNear(run.snapshot.commandedJoints.position[1], 0.25,
                    "incremental jog missed the coupled joint target");
        requireNear(run.snapshot.commandedJoints.velocity[0], 0.0,
                    "incremental jog retained joint velocity");
        requireNear(run.snapshot.commandedJoints.acceleration[1], 0.0,
                    "incremental jog retained joint acceleration");
        requireNear(run.snapshot.commanded.position.x, 0.25,
                    "incremental joint-group jog left its logical axis stale");
        require(run.snapshot.activeJoints == 0,
                "completed incremental jog retained active joints");

        const auto chunk =
            linearChunk(50, 501, 0, 601, 701, 0.25, 0.35, 0.1);
        require(core->tryPublish(chunk) == ngc::PublishResult::Published,
                "post-jog axis plan was not published");
        require(core->trySubmit(ngc::StartRequest{11, chunk.epoch})
                    == ngc::SubmitResult::Submitted,
                "post-jog axis plan did not accept start");
        core->servoTick();
        const auto postJogEvents = takeEvents(*core);
        const auto postJogSnapshot = latestSnapshot(*core);
        require(postJogSnapshot.state != ngc::BackendState::Faulted
                    && selectEvents<ngc::BackendFault>(postJogEvents).empty(),
                "post-jog axis plan saw a stale executor origin");

        auto previousAcceleration = 0.0;
        for (const auto &sample : run.samples) {
            const auto velocity =
                sample.commandedJoints.velocity[0];
            const auto acceleration =
                sample.commandedJoints.acceleration[0];
            const auto jerk =
                (acceleration - previousAcceleration) / 0.01;
            require(std::abs(velocity) <= 0.5 + 1e-9,
                    "incremental jog exceeded its velocity limit");
            require(std::abs(acceleration) <= 1.0 + 1e-9,
                    "incremental jog exceeded its acceleration limit");
            require(std::abs(jerk) <= 4.0 + 1e-7,
                    "incremental jog exceeded its jerk limit");
            previousAcceleration = acceleration;
        }
    }

    void testContinuousJogLeaseRenewalAndExpiry() {
        ngc::ProductionExecutorConfiguration configuration;
        configuration.maximumJogLeaseTicks = 8;
        auto core = std::make_unique<ngc::ProductionExecutorCore>(
            0.01, configuration);
        initialize(*core, 51);

        const ngc::StartContinuousJogRequest request{
            .id = 20,
            .jog = 102,
            .target = {
                .type = ngc::JogTargetType::Joint,
                .joints = ngc::JointMask{1},
            },
            .signedVelocity = 0.5,
            .limits = jogLimits(),
            .stopLimits = jogLimits(),
            .leaseTicks = 100,
        };
        require(core->trySubmit(request) == ngc::SubmitResult::Submitted,
                "continuous jog did not fit");

        std::vector<ngc::ExecutionEvent> events;
        for (auto tick = 0; tick < 5; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            latestSnapshot(*core);
        }
        require(core->trySubmit(
                    ngc::RenewJogLeaseRequest{21, request.jog})
                    == ngc::SubmitResult::Submitted,
                "jog lease renewal did not fit");
        for (auto tick = 0; tick < 5; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            const auto snapshot = latestSnapshot(*core);
            require(snapshot.state == ngc::BackendState::Running,
                    "renewed jog lease expired at its original deadline");
        }

        auto run = runJogUntilHeld(*core);
        events.insert(
            events.end(), run.events.begin(), run.events.end());
        const auto requests =
            selectEvents<ngc::RequestCompleted>(events);
        require(std::ranges::any_of(
                    requests, [](const auto &completed) {
                        return completed.request == 21
                            && completed.succeeded;
                    }),
                "matching jog lease renewal was not acknowledged");
        const auto stopped = selectEvents<ngc::JogStopped>(events);
        require(stopped.size() == 1
                    && stopped[0].reason
                        == ngc::JogStopReason::LeaseExpired,
                "unrenewed continuous jog did not stop on lease expiry");
        require(run.snapshot.commandedJoints.position[0] > 0.0,
                "lease-expired jog did not advance the selected joint");
        requireNear(run.snapshot.commandedJoints.velocity[0], 0.0,
                    "lease-expired jog retained velocity");
        requireNear(run.snapshot.commandedJoints.acceleration[0], 0.0,
                    "lease-expired jog retained acceleration");
    }

    void testContinuousJogVelocityUpdateAndTokenMatchedStop() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 52);

        const ngc::StartContinuousJogRequest request{
            .id = 30,
            .jog = 103,
            .target = {
                .type = ngc::JogTargetType::Joint,
                .joints = ngc::JointMask{1},
            },
            .signedVelocity = 0.5,
            .limits = jogLimits(),
            .stopLimits = jogLimits(),
            .leaseTicks = 2'000,
        };
        require(core->trySubmit(request) == ngc::SubmitResult::Submitted,
                "velocity jog did not fit");

        std::vector<ngc::ExecutionEvent> events;
        auto snapshot = ngc::ExecutionSnapshot{};
        for (auto tick = 0; tick < 100; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            snapshot = latestSnapshot(*core);
        }
        require(snapshot.commandedJoints.velocity[0] > 0.0,
                "continuous jog did not establish positive motion");
        require(core->trySubmit(
                    ngc::SetContinuousJogVelocityRequest{
                        31, request.jog, -0.25})
                    == ngc::SubmitResult::Submitted,
                "continuous jog velocity update did not fit");

        auto reversed = false;
        for (auto tick = 0; tick < 300; ++tick) {
            core->servoTick();
            auto current = takeEvents(*core);
            events.insert(events.end(), current.begin(), current.end());
            snapshot = latestSnapshot(*core);
            if (snapshot.commandedJoints.velocity[0] < -0.1) {
                reversed = true;
                break;
            }
        }
        require(reversed,
                "continuous jog did not recompute through a reversal");
        require(core->trySubmit(
                    ngc::StopJogRequest{32, request.jog + 1})
                    == ngc::SubmitResult::Submitted,
                "stale jog stop did not fit");
        require(core->trySubmit(
                    ngc::StopJogRequest{33, request.jog})
                    == ngc::SubmitResult::Submitted,
                "matching jog stop did not fit");

        auto run = runJogUntilHeld(*core);
        events.insert(
            events.end(), run.events.begin(), run.events.end());
        const auto requests =
            selectEvents<ngc::RequestCompleted>(events);
        require(std::ranges::any_of(
                    requests, [](const auto &completed) {
                        return completed.request == 31
                            && completed.succeeded;
                    }),
                "velocity update was not acknowledged");
        require(std::ranges::any_of(
                    requests, [](const auto &completed) {
                        return completed.request == 32
                            && !completed.succeeded;
                    }),
                "stale jog token stopped the active jog");
        require(std::ranges::any_of(
                    requests, [](const auto &completed) {
                        return completed.request == 33
                            && completed.succeeded;
                    }),
                "matching jog stop was not acknowledged");
        const auto stopped = selectEvents<ngc::JogStopped>(events);
        require(stopped.size() == 1
                    && stopped[0].jog == request.jog
                    && stopped[0].reason
                        == ngc::JogStopReason::RequestedStop,
                "token-matched stop did not complete exactly one jog");
        requireNear(run.snapshot.commandedJoints.velocity[0], 0.0,
                    "requested jog stop retained velocity");
        requireNear(run.snapshot.commandedJoints.acceleration[0], 0.0,
                    "requested jog stop retained acceleration");
    }

    void testLogicalAxisJogUpdatesMappedJoints() {
        ngc::ProductionExecutorConfiguration configuration;
        auto &x = configuration.axes[
            static_cast<std::size_t>(ngc::AxisId::X)];
        x.joints = ngc::JointMask{1} | ngc::JointMask{1} << 1;
        x.coordinateScale[0] = 1.0;
        x.coordinateScale[1] = -1.0;
        auto core = std::make_unique<ngc::ProductionExecutorCore>(
            0.01, configuration);
        initialize(*core, 53);
        ngc::JointVector jointPosition;
        jointPosition[0] = 1.0;
        jointPosition[1] = -1.0;
        require(core->trySubmit(ngc::SetJointPositionRequest{
                    39, x.joints, jointPosition})
                    == ngc::SubmitResult::Submitted,
                "logical-axis joint origin assignment did not fit");
        core->servoTick();
        takeEvents(*core);
        latestSnapshot(*core);

        const ngc::StartIncrementalJogRequest request{
            .id = 40,
            .jog = 104,
            .target = {
                .type = ngc::JogTargetType::Axis,
                .axis = ngc::AxisId::X,
            },
            .distance = 0.2,
            .velocity = 0.5,
            .limits = jogLimits(),
            .stopLimits = jogLimits(),
        };
        require(core->trySubmit(request) == ngc::SubmitResult::Submitted,
                "logical-axis jog did not fit");

        const auto run = runJogUntilHeld(*core);
        const auto stopped =
            selectEvents<ngc::JogStopped>(run.events);
        require(stopped.size() == 1
                    && stopped[0].reason
                        == ngc::JogStopReason::TargetReached,
                "logical-axis jog did not complete");
        requireNear(run.snapshot.commanded.position.x, 1.2,
                    "logical-axis jog missed its coordinate target");
        requireNear(run.snapshot.commandedJoints.position[0], 1.2,
                    "logical-axis jog did not preserve the first joint offset");
        requireNear(run.snapshot.commandedJoints.position[1], -1.2,
                    "logical-axis jog did not preserve the second joint offset");
        requireNear(run.snapshot.commandedJoints.velocity[0], 0.0,
                    "logical-axis jog retained mapped joint velocity");
        requireNear(run.snapshot.commandedJoints.acceleration[1], 0.0,
                    "logical-axis jog retained mapped joint acceleration");
    }

    void testContinuousJogStopsAtTravelLimit() {
        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.01);
        initialize(*core, 54);

        const ngc::StartContinuousJogRequest request{
            .id = 50,
            .jog = 105,
            .target = {
                .type = ngc::JogTargetType::Joint,
                .joints = ngc::JointMask{1},
            },
            .signedVelocity = 0.5,
            .limits = jogLimits(),
            .stopLimits = jogLimits(),
            .travel = {
                .minimum = -0.1,
                .maximum = 0.1,
                .enabled = true,
            },
            .leaseTicks = 1'000,
        };
        require(core->trySubmit(request) == ngc::SubmitResult::Submitted,
                "travel-limited jog did not fit");

        const auto run = runJogUntilHeld(*core);
        const auto stopped =
            selectEvents<ngc::JogStopped>(run.events);
        require(stopped.size() == 1
                    && stopped[0].reason
                        == ngc::JogStopReason::LimitReached,
                "continuous jog did not report its travel limit");
        requireNear(run.snapshot.commandedJoints.position[0], 0.1,
                    "continuous jog crossed or missed its travel limit");
        requireNear(run.snapshot.commandedJoints.velocity[0], 0.0,
                    "travel-limited jog retained velocity");
        requireNear(run.snapshot.commandedJoints.acceleration[0], 0.0,
                    "travel-limited jog retained acceleration");
    }

    void testBoundedAndExplicitlyUnsupportedInputs() {
        auto rejectedPeriod = false;
        try {
            const auto invalid =
                std::make_unique<ngc::ProductionExecutorCore>(0.0);
            static_cast<void>(invalid);
        } catch (const std::invalid_argument &) {
            rejectedPeriod = true;
        }
        require(rejectedPeriod,
                "executor accepted a non-positive fixed servo period");

        auto rejectedMapping = false;
        try {
            ngc::ProductionExecutorConfiguration configuration;
            configuration.axes[0].joints = ngc::JointMask{1};
            const auto invalid =
                std::make_unique<ngc::ProductionExecutorCore>(
                    0.001, configuration);
            static_cast<void>(invalid);
        } catch (const std::invalid_argument &) {
            rejectedMapping = true;
        }
        require(rejectedMapping,
                "executor accepted an axis mapping with a zero joint scale");

        auto rejectedFeedHold = false;
        try {
            ngc::ProductionExecutorConfiguration configuration;
            configuration.feedHold.tangentialAcceleration = 1.0;
            const auto invalid =
                std::make_unique<ngc::ProductionExecutorCore>(
                    0.001, configuration);
            static_cast<void>(invalid);
        } catch (const std::invalid_argument &) {
            rejectedFeedHold = true;
        }
        require(rejectedFeedHold,
                "executor accepted an incomplete feed-hold configuration");

        auto core = std::make_unique<ngc::ProductionExecutorCore>(0.001);

        ngc::TriggeredMove triggered;
        triggered.epoch = 1;
        triggered.id = 1;
        triggered.moveId = 1;
        require(core->tryPublish(ngc::ExecutionItem{triggered})
                    == ngc::PublishResult::Invalid,
                "executor accepted a triggered move with invalid limits");

        auto triggeredJoint =
            triggeredJointMove(1, 1, 0, 1, 1);
        triggeredJoint.triggerRequired = true;
        require(triggeredJoint.triggers.push({
                    0, 1, ngc::InputCondition::Active,
                }),
                "required joint trigger fixture did not fit");
        require(core->tryPublish(ngc::ExecutionItem{triggeredJoint})
                    == ngc::PublishResult::Invalid,
                "executor accepted a required joint move with a missing trigger");

        triggeredJoint.triggerRequired = false;
        require(triggeredJoint.triggers.push({
                    0, 2, ngc::InputCondition::Active,
                }),
                "duplicate joint trigger fixture did not fit");
        require(core->tryPublish(ngc::ExecutionItem{triggeredJoint})
                    == ngc::PublishResult::Invalid,
                "executor accepted duplicate triggers for one joint");

        auto scheduled =
            linearChunk(1, 1, 0, 1, 1, 0.0, 1.0, 1.0);
        require(scheduled.events.push({1, ngc::SpindleEvent{}}),
                "scheduled event fixture did not fit");
        require(core->tryPublish(scheduled) == ngc::PublishResult::Invalid,
                "executor accepted a scheduled event outside normal motion");

        auto invalidSpindle =
            linearChunk(1, 1, 0, 1, 1, 0.0, 1.0, 1.0);
        require(invalidSpindle.events.push({
                    0, ngc::SpindleEvent{
                        true, ngc::Direction::CW,
                        std::numeric_limits<double>::quiet_NaN(),
                    },
                }),
                "invalid spindle event fixture did not fit");
        require(core->tryPublish(invalidSpindle)
                    == ngc::PublishResult::Invalid,
                "executor accepted a non-finite spindle command");

        auto unorderedEvents =
            linearChunk(1, 1, 0, 1, 1, 0.0, 1.0, 1.0);
        appendLinearSpan(unorderedEvents, 3, 1.0, 2.0, 1.0);
        require(unorderedEvents.events.push({
                    1, ngc::SpindleEvent{},
                })
                    && unorderedEvents.events.push({
                        0, ngc::SpindleEvent{},
                    }),
                "unordered scheduled-event fixture did not fit");
        require(core->tryPublish(unorderedEvents)
                    == ngc::PublishResult::Invalid,
                "executor accepted out-of-order scheduled events");

        auto invalidDirection =
            linearChunk(1, 1, 0, 1, 1, 0.0, 1.0, 1.0);
        require(invalidDirection.events.push({
                    0, ngc::SpindleEvent{
                        true, static_cast<ngc::Direction>(2), 1'000.0,
                    },
                }),
                "invalid spindle direction fixture did not fit");
        require(core->tryPublish(invalidDirection)
                    == ngc::PublishResult::Invalid,
                "executor accepted an invalid spindle direction");

        initialize(*core, 1);
        const ngc::StartIncrementalJogRequest unsupportedAxis{
            .id = 100,
            .jog = 1,
            .target = {
                .type = ngc::JogTargetType::Axis,
                .axis = ngc::AxisId::X,
            },
            .distance = 0.1,
            .velocity = 0.1,
            .limits = jogLimits(),
            .stopLimits = jogLimits(),
        };
        require(core->trySubmit(unsupportedAxis)
                    == ngc::SubmitResult::Submitted,
                "unconfigured axis jog did not fit for rejection");
        core->servoTick();
        const auto unsupportedEvents = takeEvents(*core);
        latestSnapshot(*core);
        const auto unsupportedRequests =
            selectEvents<ngc::RequestCompleted>(unsupportedEvents);
        require(unsupportedRequests.size() == 1
                    && unsupportedRequests[0].request
                        == unsupportedAxis.id
                    && !unsupportedRequests[0].succeeded,
                "executor accepted an unconfigured logical-axis jog");

        auto invalidCoefficient =
            linearChunk(1, 2, 0, 2, 3, 0.0, 1.0, 1.0);
        invalidCoefficient.normalMotion[0].coefficients[0].x =
            std::numeric_limits<double>::quiet_NaN();
        require(core->tryPublish(invalidCoefficient)
                    == ngc::PublishResult::Invalid,
                "executor accepted a non-finite polynomial coefficient");

        auto invalidInverse =
            linearChunk(1, 3, 0, 3, 5, 0.0, 1.0, 1.0);
        invalidInverse.normalMotion[0].inverseDuration = 2.0;
        require(core->tryPublish(invalidInverse)
                    == ngc::PublishResult::Invalid,
                "executor accepted inconsistent polynomial timing fields");

        auto sawPlanFull = false;
        for (std::size_t index = 0;
             index < ngc::ProductionExecutorCore::PLAN_CAPACITY + 1;
             ++index) {
            const auto chunk = linearChunk(
                1, index + 1, 0, index + 1,
                index * 2 + 1, 0.0, 1.0, 1.0);
            const auto result = core->tryPublish(chunk);
            if (result == ngc::PublishResult::Full) {
                sawPlanFull = true;
                break;
            }
        }
        require(sawPlanFull, "plan publication did not expose bounded capacity");

        auto sawControlFull = false;
        for (std::size_t index = 0;
             index < ngc::ProductionExecutorCore::CONTROL_CAPACITY + 1;
             ++index) {
            if (core->trySubmit(ngc::EnableRequest{index + 1})
                == ngc::SubmitResult::Full) {
                sawControlFull = true;
                break;
            }
        }
        require(sawControlFull,
                "control submission did not expose bounded capacity");
    }
}

int main() {
    static_assert(noexcept(
        std::declval<ngc::ProductionExecutorCore &>().servoTick()));

    try {
        testLatestValueMailboxPublishesCoherentValues();
        testLatestValueMailboxIsCoherentUnderConcurrency();
        testDemandStopPreventsQueuedPlanActivation();
        testExecutionReadinessBlocksOnlyMotionAdvancement();
        testDemandStopCompletesActivePlan();
        testDemandModeRejectsLegacyLifecycleControls();
        testAxisJointStateProjection();
        testPublishesFixedExecutorIoState();
        testAxisMotionSoftLimitGuardFaultsBeforeCommit();
        testEmergencyStopFaultsSafelyAndResetsDisabled();
        testDemandOwnedFaultResetRequiresDisabledDemand();
        testFixedTickExecutionAndAccounting();
        testAxisSpacePlanUpdatesMappedJoints();
        testEnabledResetRetainsPoweredHeldState();
        testFirstPlanMustStartAtRetainedPosition();
        testContinuationMarkersAndTerminalStop();
        testLegacyNinthPacketDeadline();
        testLegacyBlockedEventDrain();
        testLegacyRoundedEndpointMarker();
        testRequiredContinuationUnderrunFaultsAfterStopTail();
        testScheduledSpindleEventsFollowExecutionCursor();
        testAbortSuppressesFutureScheduledEvents();
        testIngressPreservesPlanControlOrdering();
        testMismatchedContinuationStopsSafely();
        testPositionDiscontinuousContinuationStopsSafely();
        testVelocityDiscontinuousContinuationStopsSafely();
        testAccelerationDiscontinuousContinuationStopsSafely();
        testContinuousPlanTransitionIsAccepted();
        testTriggeredMoveReachesTargetAtRest();
        testPublishesTriggeredMotionContext();
        testSampledTriggerGeneratesConstrainedStop();
        testPlanContinuesIntoTriggeredMove();
        testTriggeredJointsStopIndependentlyAndRetainState();
        testRequiredJointTriggerFaultsAtTarget();
        testHomingControlSequence();
        testInitialJointInputCheckRequiresExpectedLevel();
        testControlledStopAbortsTriggeredJointMove();
        testControlledStopAbortsAxisTriggeredMove();
        testControlledStopCancelsOrdinaryPlan();
        testFeedHoldPreservesAndResumesAxisTriggeredMove();
        testAxisTriggerDuringFeedHoldBrakingCompletesNormally();
        testControlledStopAbortsFeedHeldAxisTriggeredMove();
        testFeedHoldPreservesAndResumesOrdinaryPlan();
        testFeedRetimingFaultsAtStopBranch();
        testFeedHoldContinuesAcrossDependentChunks();
        testIncrementalJointGroupJogReachesTarget();
        testContinuousJogLeaseRenewalAndExpiry();
        testContinuousJogVelocityUpdateAndTokenMatchedStop();
        testLogicalAxisJogUpdatesMappedJoints();
        testContinuousJogStopsAtTravelLimit();
        testBoundedAndExplicitlyUnsupportedInputs();
    } catch (const std::exception &error) {
        std::cerr << "Production executor core test failure: "
                  << error.what() << '\n';

        return 1;
    }

    std::cout << "Production executor core tests passed\n";

    return 0;
}
