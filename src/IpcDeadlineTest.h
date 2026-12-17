#pragma once

#include <cstdint>
#include <type_traits>

namespace ngc::ipc_test {
    inline constexpr double DELAY_AT_X = 0.05;
    inline constexpr long DELAY_NANOSECONDS = 3'500'000;

    // Private test pipe record. The servo owns it until shutdown joins the thread.
    struct DeadlineObservation {
        std::uint64_t samples = 0;
        std::uint64_t delayedTick = 0;
        std::uint64_t firstSafeTick = 0;
        std::uint64_t subsequentOutputs = 0;
        double movingX = 0;
        bool delayFailed = false;
        bool unsafeOrMoved = false;
        bool shutdownAcknowledged = false;
    };
    static_assert(std::is_trivially_copyable_v<DeadlineObservation>);
}
