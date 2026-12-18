#pragma once

#include <stdexcept>
#include <vector>

#include "machine/PlanningWindowBackend.h"
#include "machine/TrajectoryPlanner.h"

namespace ngc::test {
    inline AxisPolynomialSpan smooth(SpanId id, double from, double to, double duration) {
        AxisPolynomialSpan span;
        span.id = id;
        span.degree = ExecutionPolynomialDegree::Quintic;
        span.duration = duration;
        span.inverseDuration = 1 / duration;
        span.inverseDurationSquared = span.inverseDuration * span.inverseDuration;
        span.inverseDurationCubed = span.inverseDurationSquared * span.inverseDuration;
        span.origin.x = from;
        span.coefficients[2].x = 10 * (to - from);
        span.coefficients[3].x = -15 * (to - from);
        span.coefficients[4].x = 6 * (to - from);

        return span;
    }

    inline PlanChunk packet(EpochId epoch, ChunkId id, double from, double to, double duration, double tail = 0.25) {
        PlanChunk chunk;
        chunk.epoch = epoch;
        chunk.branch = chunk.id = id;
        chunk.stopTailPolicy = StopTailPolicy::StopAllowed;
        auto stop = smooth(id * 2, to, to, tail);
        stop.degree = ExecutionPolynomialDegree::Cubic;
        if (!chunk.normalMotion.push(smooth(id * 2 - 1, from, to, duration)) || !chunk.stopTail.push(stop)) {
            throw std::runtime_error("packet capacity");
        }
        chunk.branchState.position.x = chunk.stopState.position.x = to;

        return chunk;
    }

    inline void request(MotionBackend &backend, DemandGeneration generation, EpochId epoch, ExecutorDemandMode mode) {
        if (backend.publishDemand({generation, epoch, mode}) != DemandPublishResult::Published) {
            throw std::runtime_error("test demand publication failed");
        }
    }

    // Use the production verifier and atomic reservation even with hand-built polynomials.
    inline void publish(MotionBackend &backend, auto service, const std::vector<PlanChunk> &chunks,
            TrajectoryLimits limits = {}, DemandGeneration generation = 1,
            PlanningWindowPool::Status expected = PlanningWindowPool::Status::Ok) {
        using Pool = PlanningWindowPool;
        const auto epoch = chunks.front().epoch;
        auto &writer = *backend.planningWindows();
        request(backend, generation, epoch, ExecutorDemandMode::Run);
        service();
        ExecutionEvent event;
        while (backend.tryTakeEvent(event)) { }
        if (!writer.requestWindows(epoch)) {
            throw std::runtime_error("test ownership request failed");
        }
        service();
        std::vector<TrajectoryPlannerInput> inputs;
        std::vector<TimedCommandActivation> activations;
        for (std::size_t i = 0; i < chunks.size(); ++i) {
            for (const auto &marker : chunks[i].markers) {
                activations.push_back({inputs.size(), chunks[i].normalMotion[marker.span].id, i, marker.id, marker.parameter});
                inputs.emplace_back(SpindleStop{});
            }
        }
        auto plan = std::make_shared<PlannedExecution>(SpindleStop{}, TrajectoryPlanningMetadata{},
            std::vector<ExecutionItem>(chunks.begin(), chunks.end()), std::move(inputs), std::move(activations),
            std::vector<PreparedCommandId>(chunks.size()));
        plan->window = ContinuousWindow{epoch, 1, {}, 1, 1, true, executionSpanStart(chunks.front().normalMotion[0]),
            chunks.back().branchState, {}, {}};
        const auto handle = writer.reserve(plan, {epoch, 1, Pool::Entry::Initial, 0, 0}).value();
        for (unsigned i = 0; i < chunks.size(); ++i) {
            if (writer.stage(handle, i) != Pool::Status::Ok) {
                throw std::runtime_error("test window stage failed");
            }
        }
        if (const auto result = writer.commit(handle, TrajectoryPlanner(limits)); result != expected) {
            throw std::runtime_error(std::format("epoch {} verification {} expected {}", epoch, int(result), int(expected)));
        }
    }

    inline void publishMock(auto &backend, const std::vector<PlanChunk> &chunks, TrajectoryLimits limits = {},
            PlanningWindowPool::Status expected = PlanningWindowPool::Status::Ok) {
        publish(backend, [&] { backend.advanceTick(0, true); }, chunks, limits, 1, expected);
    }
}
