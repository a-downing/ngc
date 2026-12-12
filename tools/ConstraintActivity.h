#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace spatial {
struct ConstraintActivity {
    double acceleration{}, jerk{};
    double capA = std::numeric_limits<double>::infinity();
    double capJ = std::numeric_limits<double>::infinity();

    // At fixed geometry and drift, shorten the signed tangent component
    // by d. The squared norm changes by norm*d*d - 2*projection*d.
    // Use the cancellation-free smaller root. An impossible cut offers
    // no new cap. The caller can split the interval instead.
    template <class Tangent, class Drift>
    static void tighten(double &cap, double value, double squared, double limit,
                        const Tangent &tangent, Drift drift) {
        const double error = squared - limit * limit;
        if (!(error > 0) || value == 0) {
            return;
        }
        double norm = 0, dot = 0;
        for (std::size_t k = 0; k < tangent.size(); ++k) {
            const double t = tangent[k];
            norm += t * t;
            dot += t * (t * value + drift(k));
        }
        const double projection = value < 0 ? -dot : dot;
        const double disc = projection * projection - norm * error;
        if (projection > 0 && disc >= 0) {
            const double allowed = std::abs(value) - error / (projection + std::sqrt(disc));
            if (allowed > 0) {
                cap = std::min(cap, allowed);
            }
        }
    }
};
} // namespace spatial
