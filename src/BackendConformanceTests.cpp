#include "TestWindow.h"
#include "WindowTestProgram.h"
#include "test/BackendConformance.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace ngc::test {
    namespace {
        constexpr std::size_t MAX_SERVICE_STEPS = 10'000;

        [[noreturn]] void fail(const BackendConformanceTarget &target, const std::string_view message) {
            throw std::runtime_error(std::format("{} backend conformance: {}", target.name, message));
        }

        void require(const BackendConformanceTarget &target, const bool condition, const std::string_view message) {
            if (!condition) {
                fail(target, message);
            }
        }

        AxisPolynomialSpan linearSpan(const SpanId id, const double from, const double to, const double duration) {
            AxisPolynomialSpan span;
            span.id = id;
            span.duration = duration;
            span.inverseDuration = 1.0 / duration;
            span.inverseDurationSquared = span.inverseDuration * span.inverseDuration;
            span.inverseDurationCubed = span.inverseDurationSquared * span.inverseDuration;
            span.origin.x = from;
            span.coefficients[0].x = to - from;

            return span;
        }

        PlanChunk linearChunk(const EpochId epoch, const ChunkId id, const BranchSequence predecessor,
                              const BranchSequence branch, const SpanId span, const double from,
                              const double to, const double duration) {
            PlanChunk chunk;
            chunk.stopTailPolicy = StopTailPolicy::StopAllowed;
            chunk.epoch = epoch;
            chunk.id = id;
            chunk.predecessorBranch = predecessor;
            chunk.branch = branch;
            if (!chunk.normalMotion.push(linearSpan(span, from, to, duration))) {
                throw std::logic_error("backend conformance normal span did not fit");
            }
            if (!chunk.stopTail.push(linearSpan(span + 1, to, to, 0.001))) {
                throw std::logic_error("backend conformance stop span did not fit");
            }
            chunk.branchState = executionSpanEnd(chunk.normalMotion[0]);
            chunk.stopState.position.x = to;

            return chunk;
        }

        class RuntimeFixture {
        public:
            RuntimeFixture(const BackendConformanceTarget &target,
                           std::unique_ptr<BackendRuntime> runtime)
                : m_target(target), m_runtime(std::move(runtime)),
                  m_backend(endpoint(target, m_runtime)) { }

            BackendRuntime &runtime() noexcept {
                return *m_runtime;
            }

            MotionBackend &backend() noexcept {
                return m_backend;
            }

            void serviceImmediate() {
                m_runtime->serviceImmediate();
            }

            void servicePeriod() {
                static_cast<void>(m_runtime->advanceServiceMotionPeriod());
            }

            std::vector<ExecutionEvent> takeEvents() {
                std::vector<ExecutionEvent> events;
                ExecutionEvent event;
                while (m_backend.tryTakeEvent(event)) {
                    events.push_back(event);
                }

                return events;
            }

            ExecutionSnapshot latestSnapshot() {
                ExecutionSnapshot snapshot;
                auto found = false;
                while (m_backend.tryTakeSnapshot(snapshot)) {
                    found = true;
                }
                if (!found) {
                    serviceImmediate();
                    while (m_backend.tryTakeSnapshot(snapshot)) {
                        found = true;
                    }
                }
                require(m_target, found, "the runtime did not publish an execution snapshot");

                return snapshot;
            }

            void initialize(const EpochId epoch) {
                require(m_target,
                        m_backend.trySubmit(ResetRequest{nextRequest(), epoch})
                            == SubmitResult::Submitted,
                        "reset did not fit in the control channel");
                serviceImmediate();
                takeEvents();

                require(m_target,
                        m_backend.trySubmit(EnableRequest{nextRequest()})
                            == SubmitResult::Submitted,
                        "enable did not fit in the control channel");
                serviceImmediate();
                const auto events = takeEvents();
                require(m_target,
                        std::ranges::any_of(events, [](const ExecutionEvent &event) {
                            const auto *completed = std::get_if<RequestCompleted>(&event);
                            return completed && completed->succeeded;
                        }),
                        "enable was not acknowledged");
                require(m_target, latestSnapshot().state == BackendState::Held,
                        "enable did not establish the held state");
            }

            RequestId nextRequest() noexcept {
                return m_nextRequest++;
            }

        private:
            static MotionBackend &endpoint(const BackendConformanceTarget &target,
                                           const std::unique_ptr<BackendRuntime> &runtime) {
                require(target, static_cast<bool>(runtime),
                        "the target factory returned no runtime");

                return runtime->endpoint();
            }

            const BackendConformanceTarget &m_target;
            std::unique_ptr<BackendRuntime> m_runtime;
            MotionBackend &m_backend;
            RequestId m_nextRequest = 1;
        };

        template<typename Event>
        std::vector<Event> selectEvents(const std::vector<ExecutionEvent> &events) {
            std::vector<Event> selected;
            for (const auto &event : events) {
                if (const auto *value = std::get_if<Event>(&event)) {
                    selected.push_back(*value);
                }
            }

            return selected;
        }

        std::vector<ExecutionEvent> serviceUntilStationary(
            const BackendConformanceTarget &target, RuntimeFixture &fixture) {
            std::vector<ExecutionEvent> events;
            for (std::size_t step = 0; step < MAX_SERVICE_STEPS; ++step) {
                fixture.servicePeriod();
                auto current = fixture.takeEvents();
                events.insert(events.end(), current.begin(), current.end());
                const auto state = fixture.latestSnapshot().state;
                if (state == BackendState::Held || state == BackendState::Disabled
                    || state == BackendState::Faulted) {
                    return events;
                }
            }
            fail(target, "execution did not reach a stationary terminal state");
        }

        void verifyRuntimeLifecycle(const BackendConformanceTarget &target) {
            auto runtime = target.createRuntime();
            require(target, static_cast<bool>(runtime), "the target factory returned no runtime");

            StationaryBackendState restored;
            restored.commanded.position.x = 0.125;
            restored.feedback = restored.commanded;
            require(target, runtime->restoreStationaryState(restored),
                    "a stopped runtime rejected stationary-state restoration");

            runtime->start();
            runtime->start();
            require(target, !runtime->restoreStationaryState(restored),
                    "a started runtime accepted stationary-state restoration");
            static_cast<void>(runtime->stop());
            static_cast<void>(runtime->stop());
            require(target, runtime->restoreStationaryState(restored),
                    "a stopped runtime did not accept a second stationary-state restoration");

            RuntimeFixture fixture(target, std::move(runtime));
            fixture.initialize(1);
            require(target,
                    fixture.backend().trySubmit(DisableRequest{fixture.nextRequest()})
                        == SubmitResult::Submitted,
                    "disable did not fit in the control channel");
            fixture.serviceImmediate();
            require(target, fixture.latestSnapshot().state == BackendState::Disabled,
                    "disable did not establish the disabled state");
        }

        void verifyExecutionItemValidation(const BackendConformanceTarget &target) {
            RuntimeFixture fixture(target, target.createRuntime());

            auto missingBranch =
                linearChunk(1, 1, 0, 1, 1, 0.0, 0.1, 0.1);
            missingBranch.branch = 0;
            require(target,
                    fixture.backend().tryPublish(missingBranch)
                        == PublishResult::Invalid,
                    "an execution item without a branch was accepted");

            auto invalidEvent =
                linearChunk(1, 2, 0, 2, 3, 0.0, 0.1, 0.1);
            require(target,
                    invalidEvent.events.push({
                        1, SpindleEvent{},
                    }),
                    "the invalid scheduled-event fixture did not fit");
            require(target,
                    fixture.backend().tryPublish(invalidEvent)
                        == PublishResult::Invalid,
                    "a scheduled event outside normal motion was accepted");

            auto invalidTrigger = target.makeTriggeredJointMove();
            invalidTrigger.epoch = 1;
            invalidTrigger.branch = 1;
            invalidTrigger.triggerRequired = true;
            invalidTrigger.triggers.size = 0;
            require(target,
                    fixture.backend().tryPublish(invalidTrigger)
                        == PublishResult::Invalid,
                    "a required triggered-joint move without triggers was accepted");
        }

        void verifyInitialPlanContinuity(const BackendConformanceTarget &target) {
            RuntimeFixture fixture(target, target.createRuntime());
            const auto discontinuous = packet(2, 21, 0.1, 0.2, 1);
            publish(fixture.backend(), [&] { fixture.serviceImmediate(); }, {discontinuous});
            fixture.servicePeriod();
            const auto faults = selectEvents<BackendFault>(fixture.takeEvents());
            const auto snapshot = fixture.latestSnapshot();
            PlanningWindowPool::Disposition result;
            std::shared_ptr<const PlannedExecution> plan;
            require(target, fixture.backend().planningWindows()->poll(result, plan)
                    && result.status == PlanningWindowPool::Status::Discontinuity
                    && !snapshot.activeChunk && snapshot.commanded.position.x == 0
                    && snapshot.state == BackendState::Faulted
                    && snapshot.faultCode == PLAN_START_DISCONTINUITY_FAULT
                    && faults.size() == 1 && faults[0].code == PLAN_START_DISCONTINUITY_FAULT,
                    "a discontinuous initial plan did not fault consistently");
        }

        void verifyPublicationMarkersAndRepeatedEpochs(const BackendConformanceTarget &target) {
            RuntimeFixture fixture(target, target.createRuntime());
            auto &writer = *fixture.backend().planningWindows();
            auto first = packet(10, 101, 0, 0.05, 1);
            auto second = packet(10, 102, 0.05, 0.1, 1);
            first.stopTailPolicy = StopTailPolicy::ContinuationRequired;
            second.predecessorBranch = first.branch;
            require(target, first.markers.push({401, 0, 0.0}) && first.markers.push({402, 0, 0.5})
                    && second.markers.push({403, 0, 0.0}) && second.markers.push({404, 0, 1.0}),
                    "marker fixtures did not fit");
            auto repeated = packet(11, 103, 0.1, 0.125, 1);
            require(target, repeated.markers.push({405, 0, 0.5}), "repeated-epoch marker did not fit");
            for (const auto &route : {std::vector{first, second}, std::vector{repeated}}) {
                const auto epoch = route.front().epoch;
                publish(fixture.backend(), [&] { fixture.serviceImmediate(); }, route, {}, epoch);
                serviceUntilStationary(target, fixture);
                const auto snapshot = fixture.latestSnapshot();
                require(target, snapshot.state == BackendState::Held
                        && std::abs(snapshot.commanded.position.x - route.back().stopState.position.x) <= 1e-9,
                        "wrong terminal state");
                WindowEvent event;
                const auto next = [&]<typename T>() {
                    require(target, writer.tryTakeWindowEvent(event) && event.epoch == epoch
                            && std::holds_alternative<T>(event.effect), "missing or reordered route effect");

                    return std::get<T>(event.effect);
                };
                for (const auto &chunk : route) {
                    require(target, next.operator()<ChunkAccepted>().chunk == chunk.id, "wrong acceptance order");
                    for (const auto &marker : chunk.markers) {
                        require(target, next.operator()<ExecutionMarkerReached>().marker == marker.id, "wrong marker order");
                    }
                    const auto decision = next.operator()<WindowDecision>();
                    require(target, decision.branch == chunk.branch && decision.choice == (chunk.id == first.id
                            ? WindowChoice::Internal : WindowChoice::Complete), "wrong branch");
                    require(target, next.operator()<ChunkRetired>().chunk == chunk.id, "wrong retirement order");
                }
                require(target, !next.operator()<WindowRest>().supply && !writer.tryTakeWindowEvent(event), "extra effects");
                PlanningWindowPool::Disposition result;
                std::shared_ptr<const PlannedExecution> plan;
                require(target, writer.poll(result, plan) && result.status == PlanningWindowPool::Status::Ok
                        && writer.poll(result, plan) && result.status == PlanningWindowPool::Status::Activated
                        && writer.poll(result, plan) && result.status == PlanningWindowPool::Status::Retired
                        && writer.releaseWindows(epoch), "route was not released");
                fixture.serviceImmediate();
            }
        }

        void verifyTriggeredJointMotion(const BackendConformanceTarget &target) {
            RuntimeFixture fixture(target, target.createRuntime());
            fixture.initialize(20);

            auto move = target.makeTriggeredJointMove();
            move.epoch = 20;
            require(target, move.id != 0 && move.moveId != 0 && move.joints != 0
                    && move.triggers.size != 0,
                    "the target supplied an incomplete triggered-joint fixture");
            require(target, fixture.runtime().prepareTriggeredJointMove(move),
                    "the runtime could not prepare its triggered-joint test inputs");
            require(target,
                    fixture.backend().tryPublish(ExecutionItem{move})
                        == PublishResult::Published,
                    "the triggered-joint move was not published");
            require(target,
                    fixture.backend().trySubmit(StartRequest{
                        fixture.nextRequest(), move.epoch}) == SubmitResult::Submitted,
                    "the triggered-joint epoch did not accept start");

            const auto events = serviceUntilStationary(target, fixture);
            const auto completed =
                selectEvents<TriggeredJointMoveCompleted>(events);
            require(target, completed.size() == 1
                    && completed[0].move == move.moveId
                    && completed[0].status == TriggeredMoveStatus::Triggered
                    && completed[0].triggeredJoints == move.joints,
                    "the triggered-joint move did not report every configured trigger");
            for (JointId joint = 0; joint < MAX_JOINTS; ++joint) {
                if ((move.joints & (JointMask{1} << joint)) == 0) {
                    continue;
                }
                require(target,
                        std::abs(completed[0].stoppedState.velocity[joint]) <= 1e-9
                            && std::abs(completed[0].stoppedState.acceleration[joint])
                                <= 1e-9,
                        "triggered joint motion completed before reaching rest");
            }
        }

        void verifyJogLease(const BackendConformanceTarget &target) {
            RuntimeFixture fixture(target, target.createRuntime());
            fixture.initialize(30);

            const StartContinuousJogRequest request{
                .id = fixture.nextRequest(),
                .jog = 501,
                .target = {
                    .type = JogTargetType::Joint,
                    .joints = JointMask{1},
                },
                .signedVelocity = 0.5,
                .limits = {1.0, 2.0, 10.0},
                .stopLimits = {1.0, 2.0, 10.0},
                .leaseTicks = 20,
            };
            require(target,
                    fixture.backend().trySubmit(ControlRequest{request})
                        == SubmitResult::Submitted,
                    "continuous jog did not fit in the control channel");

            std::vector<ExecutionEvent> events;
            for (std::size_t step = 0; step < MAX_SERVICE_STEPS; ++step) {
                fixture.servicePeriod();
                auto current = fixture.takeEvents();
                events.insert(events.end(), current.begin(), current.end());
                if (!selectEvents<JogStopped>(events).empty()) {
                    break;
                }
            }
            const auto stopped = selectEvents<JogStopped>(events);
            require(target, stopped.size() == 1 && stopped[0].jog == request.jog
                    && stopped[0].reason == JogStopReason::LeaseExpired,
                    "an unrenewed continuous jog did not stop on lease expiry");
            require(target, stopped[0].jointState.position[0] > 0.0
                    && std::abs(stopped[0].jointState.velocity[0]) <= 1e-9
                    && std::abs(stopped[0].jointState.acceleration[0]) <= 1e-9,
                    "lease expiry did not return the moving joint to rest");
        }

        void verifyControlledStopAndAbort(const BackendConformanceTarget &target) {
            RuntimeFixture fixture(target, target.createRuntime());
            publish(fixture.backend(), [&] { fixture.serviceImmediate(); }, {packet(40, 601, 0, 1, 2)});
            fixture.servicePeriod();
            fixture.takeEvents();
            const auto stopBeginning = fixture.latestSnapshot().commanded.position.x;
            request(fixture.backend(), 2, 40, ExecutorDemandMode::Stop);
            const auto stoppedEvents = serviceUntilStationary(target, fixture);
            const auto held = selectEvents<BackendHeld>(stoppedEvents);
            const auto stopped = fixture.latestSnapshot();
            require(target, stopped.state == BackendState::Held
                    && stopped.commanded.position.x > stopBeginning
                    && stopped.commanded.position.x < 1.0
                    && std::abs(stopped.commanded.velocity.x) <= 1e-9
                    && std::abs(stopped.commanded.acceleration.x) <= 1e-9,
                    "controlled stop did not brake the active trajectory to rest");
            require(target,
                    std::ranges::any_of(held, [](const BackendHeld &event) {
                        return event.reason == BackendHoldReason::ControlledStop;
                    }),
                    "controlled stop did not identify its terminal hold reason");

            request(fixture.backend(), 3, 40, ExecutorDemandMode::Run);
            fixture.serviceImmediate();
            const auto rejected = fixture.latestSnapshot();
            require(target, rejected.acknowledgedDemandGeneration == 3 && !rejected.demandAccepted,
                    "controlled stop did not permanently reject epoch resume");

            RuntimeFixture abort(target, target.createRuntime());
            abort.initialize(41);
            require(target, abort.backend().tryPublish(serviceProbe(41, 602)) == PublishResult::Published
                    && abort.backend().trySubmit(StartRequest{abort.nextRequest(), 41}) == SubmitResult::Submitted,
                    "abort approach failed to start");
            abort.servicePeriod();
            require(target, abort.backend().trySubmit(AbortRequest{abort.nextRequest()}) == SubmitResult::Submitted,
                    "abort did not fit in the control channel");
            abort.serviceImmediate();
            const auto aborted = abort.latestSnapshot();
            require(target, aborted.state == BackendState::Held && !aborted.activeChunk && !aborted.queuedExecutionItems,
                    "abort did not abandon active and queued execution");
        }

        void verifyBoundedChannels(const BackendConformanceTarget &target) {
            RuntimeFixture planFixture(target, target.createRuntime());
            auto sawPlanFull = false;
            for (std::size_t index = 0; index < 1'024; ++index) {
                const auto chunk = serviceProbe(50, index + 1);
                const auto result = planFixture.backend().tryPublish(chunk);
                require(target, result != PublishResult::Invalid,
                        "a valid chunk was rejected while probing plan capacity");
                if (result == PublishResult::Full) {
                    sawPlanFull = true;
                    break;
                }
            }
            require(target, sawPlanFull,
                    "the execution publication channel did not expose bounded capacity");

            RuntimeFixture controlFixture(target, target.createRuntime());
            auto sawControlFull = false;
            for (std::size_t index = 0; index < 1'024; ++index) {
                const auto result = controlFixture.backend().trySubmit(
                    EnableRequest{index + 1});
                if (result == SubmitResult::Full) {
                    sawControlFull = true;
                    break;
                }
            }
            require(target, sawControlFull,
                    "the control channel did not expose bounded capacity");
        }

        void verifyFaultTransition(const BackendConformanceTarget &target) {
            RuntimeFixture fixture(target, target.createRuntime());
            publish(fixture.backend(), [&] { fixture.serviceImmediate(); }, {packet(60, 901, 0, 1, 1)});
            fixture.servicePeriod();
            require(target, fixture.latestSnapshot().activeChunk == 901, "fault fixture did not start");
            fixture.runtime().requestEmergencyStop(EmergencyStopSource::Gui);
            fixture.servicePeriod();
            const auto faults = selectEvents<BackendFault>(fixture.takeEvents());
            require(target, fixture.latestSnapshot().state == BackendState::Faulted && !faults.empty(),
                    "an emergency stop during execution did not report a fault");
        }

        void verifyRequiredContinuation(const BackendConformanceTarget &target) {
            RuntimeFixture fixture(target, target.createRuntime());
            auto chunk = packet(61, 902, 0, 1, 1);
            chunk.stopTailPolicy = StopTailPolicy::ContinuationRequired;
            publish(fixture.backend(), [&] { fixture.serviceImmediate(); }, {chunk}, {}, 1,
                PlanningWindowPool::Status::Invalid);
            fixture.servicePeriod();
            WindowEvent event;
            require(target, !fixture.backend().planningWindows()->tryTakeWindowEvent(event)
                    && fixture.latestSnapshot().commanded.position.x == 0,
                    "an incomplete horizon was allowed to execute");
        }
    }

    void runBackendConformanceSuite(const BackendConformanceTarget &target) {
        if (!target.createRuntime) {
            fail(target, "no runtime factory was supplied");
        }
        if (!target.makeTriggeredJointMove) {
            fail(target, "no triggered-joint fixture was supplied");
        }

        verifyRuntimeLifecycle(target);
        verifyExecutionItemValidation(target);
        verifyInitialPlanContinuity(target);
        verifyPublicationMarkersAndRepeatedEpochs(target);
        verifyTriggeredJointMotion(target);
        verifyJogLease(target);
        verifyControlledStopAndAbort(target);
        verifyBoundedChannels(target);
        verifyFaultTransition(target);
        verifyRequiredContinuation(target);
    }
}
