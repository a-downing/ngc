// The zero-acceleration floor can reject a fixed speed that is reachable
// across several pieces. Keep the exact station caps and defer the two
// endpoint reachability tests to validated multi-piece transitions.
const bool groupedFloor = !floor && mode == 39 && (beginning.velocity > 0 || ending.velocity > 0) &&
                          beginning.acceleration == 0 && ending.acceleration == 0 &&
                          settings.boundaryAccelerationMode == BoundaryAccelerationMode::Optimized;
if (groupedFloor) {
    const auto error = floor.error();
    floor = conservativeVelocityFloor(reachabilityCache, seedPieces, stationCaps, {}, {});
    if (!floor) {
        return std::unexpected(error);
    }

    auto &boundaryStates = baselineBoundaryStates;
    for (std::size_t i = 0; i < stationCount; ++i) {
        boundaryStates[i].velocity = (*floor)[i];
    }

    auto &transitions = baselineTransitions;
    constexpr bool mesh = false;
#include "GroupTiming.inc"

    // Connect both fixed states to the interior, widening only on failure.
    const auto n = localPieces.size();
    const auto connect = [&](bool reverse, std::size_t available) {
        for (std::size_t width = 1; width < available; width *= 2) {
            if (improve(reverse ? n - width : 0, reverse ? n : width, 1., false, true)) {
                return width;
            }
        }

        return std::size_t{0};
    };

    const auto left = connect(false, n);
    const auto right = left ? connect(true, n - left) : 0;
    if (left && right) {
        groupedFirst = left;
        groupedEnd = n - right;
    } else if (!improve(0, n, 1., false, true)) {
        return std::unexpected(error);
    }
    if (coupledCheckFailure) {
        return std::unexpected(*coupledCheckFailure);
    }

    std::fill(baselineKeys.begin(), baselineKeys.end(), std::array<double, 7>{});
    std::fill(baselineCorrections.begin(), baselineCorrections.end(), 1.);
    for (std::size_t i = 1; i < n; ++i) {
        (*floor)[i] = boundaryStates[i].velocity;
    }
    std::printf("grouped floor\n");
}
