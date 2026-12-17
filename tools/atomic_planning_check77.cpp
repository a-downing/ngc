// Standalone regression against the disposable input or proof tree.
#include <stdexcept>
#include "machine/GeometryStreamProducer.h"
#include "machine/TrajectoryCompiler.h"

#ifndef CHECK_INPUT
namespace ngc {
    extern thread_local bool residentProof;
}
#endif

namespace {
    using namespace ngc;

    void check(bool value) {
        if (!value) {
            throw std::runtime_error("supply experiment regression");
        }
    }

#ifdef CHECK_INPUT
    void testInput() {
        std::mutex mutex;
        std::condition_variable cv;
        GeometryRefillSignal signal(mutex, cv);
        PreparedGeometryForwardChannel forward;
        GeometryFeedbackChannel feedback;
        std::atomic<bool> cancelled{};
        InterpreterSession session(Machine::Unit::Inch, InterpretationMode::MachineRun);
        GeometryStreamProducer producer(session, forward, feedback, cancelled, {}, &signal);

        for (unsigned epoch = 1; epoch <= 8; ++epoch) {
            signal.arm();
            for (unsigned i = 1; i <= forward.capacity(); ++i) {
                check(producer.publish(PreparedBlockLifecycleMessage{epoch, i, {}, i}));
                check(signal.m_armed.load() == (i < forward.capacity() / 2));
            }

            check(forward.full());
            check(!forward.tryPush(nullptr));
            PreparedForwardMessage item;
            for (unsigned i = 1; i <= forward.capacity(); ++i) {
                check(forward.tryPop(item));
                const auto &block = std::get<PreparedBlockLifecycleMessage>(*item);
                check(block.epoch == epoch && block.sequence == i && block.throughCommand == i);
            }

            check(forward.empty());
            const auto barrier = [&](auto value) {
                signal.arm();
                check(producer.publish(value));
                check(!signal.m_armed.load());
                check(forward.tryPop(item) && std::holds_alternative<decltype(value)>(*item));
            };
            barrier(PreparedSynchronizationFence{epoch, 65, 1});
            barrier(PreparedProbeFence{epoch, 66, 1});
            barrier(PreparedProgramPause{epoch, 67});
            barrier(PreparedContinuousEnd{epoch, 68, 1});
            barrier(PreparedProgramEnd{epoch, 69});
            barrier(PreparedFailure{epoch, 70, "test"});
        }
    }
#else
    void testProof() {
        AxisPolynomialSpan span{};
        span.inverseDuration = 2;
        span.inverseDurationSquared = 4;
        span.inverseDurationCubed = 8;
        const auto evaluate = [&] {
            return std::array{
                trajectory_detail::maximumAxisVelocity(span, &position_t::x),
                trajectory_detail::maximumAxisAcceleration(span, &position_t::x),
                trajectory_detail::maximumAxisJerk(span, &position_t::x)};
        };

        constexpr double values[] = {-1, -1e-18, -0.0, 0.0, 1e-18, 1};
        for (unsigned i = 0; i < 7776; ++i) {
            auto code = i;
            for (auto &coefficient : span.coefficients) {
                coefficient.x = values[code % 6];
                code /= 6;
            }

            residentProof = false;
            const auto original = evaluate();
            residentProof = true;
            check(evaluate() == original);
        }
    }
#endif
}

int main() {
#ifdef CHECK_INPUT
    testInput();
#else
    testProof();
#endif
}
