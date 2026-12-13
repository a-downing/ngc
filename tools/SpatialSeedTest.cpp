#include "ConstraintActivity.h"
#include "SpatialSeed.h"
#include <array>
#include <cstdio>
struct Node {
    std::array<double, 2> tangent, curvature, thirdDerivative;
};
struct Fixture {
    double length = 0.7, maximumVelocity = 2, maximumAcceleration = 3, maximumJerk = 9;
    bool requiresCoupledCheck = true;
    std::array<Node, 2> stations{Node{{1, 0}, {0, 0.8}, {-0.64, 1.2}},
                                 Node{{0.8, 0.6}, {-0.3, 0.4}, {-0.8, 0.65}}};
};
struct Limits {
    double pathAcceleration = 3, pathJerk = 9;
};
// Differentiate log(slacks) - 2h, including time-domain constraints.
bool evaluate(const Fixture &piece, const Limits &limits, const double *x, spatial::Row *rows,
              spatial::Model model, double &value) {
    spatial::Phase phase;
    const bool temporal = model == spatial::Model::Temporal;
    if (temporal && !spatial::timeTerm(x, piece.length, rows, 2, phase)) {
        return false;
    }
    value = -2 * phase.h;
    std::vector<spatial::JerkMetric> metrics;
    if (model == spatial::Model::MidpointJerk && piece.requiresCoupledCheck) {
        for (const auto &station : piece.stations) {
            metrics.emplace_back(station);
        }
    }
    const bool midpoint = model == spatial::Model::Midpoint || model == spatial::Model::MidpointJerk;
    const double curvature2 = midpoint ? spatial::maximumCurvatureSquared(piece) : 0;
    return spatial::spatialPiece(piece, limits, x, rows, model, &value, temporal ? &phase : nullptr,
                                 curvature2, metrics);
}

int main() {
    // A short first piece cannot absorb a 60% drop in squared speed.
    // Both fixed speeds must survive the spatial solve unchanged.
    struct State {
        double velocity = 0;
        double acceleration = 0;
    };
    const std::vector<Fixture> straight(32, Fixture{.length = 0.01, .requiresCoupledCheck = false});
    std::vector<State> states(33, State{1.});
    states.front().velocity = 1.01;
    states.back().velocity = 0.99;
    const auto seed = states;
    spatial::Progress progress;
    if (!spatial::optimize(straight, seed, states, Limits{}, spatial::Model::Selective, progress) ||
        states.front().velocity != 1.01 || states.back().velocity != 0.99 ||
        states.front().acceleration != 0 || states.back().acceleration != 0) {
        return 25;
    }
    states.front().acceleration = 0.1;
    if (spatial::optimize(straight, seed, states, Limits{}, spatial::Model::Selective, progress)) {
        return 26;
    }

    // The allowable tangent component is 4 when normal magnitude is 3
    // and the path bound is 5. Include drift along the tangent.
    for (double sign : {-1., 1.}) {
        const std::array tangent{1., 0.};
        double cap = 10;
        spatial::ConstraintActivity::tighten(cap, sign * 6, 58, 5, tangent,
                                             [&](std::size_t k) { return k ? 3. : sign; });
        if (std::abs(cap - 3) > 1e-12) {
            return 24;
        }
        // Normal motion alone exceeds the limit. No scalar cut can help.
        spatial::ConstraintActivity::tighten(cap, sign, 37, 5, tangent,
                                             [](std::size_t k) { return k ? 6. : 0.; });
        if (std::abs(cap - 3) > 1e-12) {
            return 25;
        }
    }
    Fixture piece;
    Limits limits;
    double worst = 0;
    for (auto model : {spatial::Model::Scalar, spatial::Model::Coupled, spatial::Model::Temporal,
                       spatial::Model::Midpoint, spatial::Model::MidpointJerk}) {
        for (int k = 0; k < 32; ++k) {
            std::array<double, 4> x{0.85 + k * 0.01, 0.12 - 0.01 * k, 0.96 + 0.006 * k, -0.15 + 0.009 * k};
            spatial::Row rows[4]{};
            double value;
            if (!evaluate(piece, limits, x.data(), rows, model, value)) {
                return 1;
            }
            for (int i = 0; i < 4; ++i) {
                double plus = 0, minus = 0;
                constexpr double h = 1e-5;
                auto shifted = x;
                shifted[i] += h;
                if (!evaluate(piece, limits, shifted.data(), nullptr, model, plus)) {
                    return 2;
                }
                shifted[i] = x[i] - h;
                if (!evaluate(piece, limits, shifted.data(), nullptr, model, minus)) {
                    return 3;
                }
                const auto error = std::abs((plus - minus) / (2 * h) - rows[i].rhs);
                if (!(error < 1e-7)) {
                    return 4;
                }
                worst = std::max(worst, error);
            }
        }
    }
    // Check the exact duration Hessian separately from the approximate
    // barrier Hessian. Differentiate the negative gradient column by column.
    std::array<double, 4> state{0.8, 0.1, 0.9, -0.2};
    spatial::Phase phase;
    spatial::Row base[4]{};
    if (!spatial::timeTerm(state.data(), piece.length, base, 2, phase)) {
        return 6;
    }
    for (int i = 0; i < 4; ++i) {
        constexpr double delta = 1e-5;
        spatial::Row plus[4]{}, minus[4]{};
        auto shifted = state;
        shifted[i] += delta;
        if (!spatial::timeTerm(shifted.data(), piece.length, plus, 2, phase)) {
            return 7;
        }
        shifted[i] -= 2 * delta;
        if (!spatial::timeTerm(shifted.data(), piece.length, minus, 2, phase)) {
            return 8;
        }
        for (int j = i; j < 4; ++j) {
            const double estimate = (minus[j].rhs - plus[j].rhs) / (2 * delta);
            if (!(std::abs(estimate - base[j].h[j - i]) < 1e-7)) {
                return 9;
            }
        }
    }
    // Differentiate both branches of the acceleration envelope away
    // from the cruise threshold, where the Hessian changes discontinuously.
    for (double cap : {1.2, 2.0}) {
        piece.maximumVelocity = cap;
        spatial::Row rows[4]{};
        spatial::envelopeTime(piece, state.data(), rows, 1);
        for (int i : {0, 2}) {
            constexpr double delta = 1e-5;
            spatial::Row plus[4]{}, minus[4]{};
            auto shifted = state;
            shifted[i] += delta;
            const double high = spatial::envelopeTime(piece, shifted.data(), plus, 1);
            shifted[i] -= 2 * delta;
            const double low = spatial::envelopeTime(piece, shifted.data(), minus, 1);
            if (!(std::abs((high - low) / (2 * delta) + rows[i].rhs) < 1e-7)) {
                return 12;
            }
            for (int j = i; j <= 2; j += 2) {
                const double estimate = (minus[j].rhs - plus[j].rhs) / (2 * delta);
                if (!(std::abs(estimate - rows[j].h[j - i]) < 1e-7)) {
                    return 13;
                }
            }
        }
    }
    // With A=3, J=9, V=2 the two ramps from 0 and 1.75 take 1 and 1/3 s.
    piece.maximumVelocity = 2;
    piece.length = 10;
    const double distance = 1 + 1.875 / 3 + 8.0 / 3;
    if (std::abs(spatial::rampWeight(piece, 0, 1.75) - distance) > 1e-12) {
        return 14;
    }
    piece.length = 0.7;
    if (spatial::rampWeight(piece, 0, 1.75) != piece.length) {
        return 15;
    }
    // Both endpoints are below the cap, but speed peaks at the join.
    std::array<double, 4> peak{1, 0.5, 1, -0.5};
    double value;
    piece.maximumVelocity = 1.01;
    if (evaluate(piece, limits, peak.data(), nullptr, spatial::Model::Temporal, value)) {
        return 10;
    }
    piece.maximumVelocity = 2;
    if (!evaluate(piece, limits, peak.data(), nullptr, spatial::Model::Temporal, value)) {
        return 11;
    }
    // Both endpoints fit 0.85, but midpoint normal acceleration at
    // the largest sampled curvature is 0.8 * 1.0875 = 0.87.
    std::array<double, 4> arch{1, 0.25, 1, -0.25};
    limits.pathAcceleration = 0.85;
    if (!evaluate(piece, limits, arch.data(), nullptr, spatial::Model::Ramp, value) ||
        evaluate(piece, limits, arch.data(), nullptr, spatial::Model::Midpoint, value)) {
        return 16;
    }
    limits.pathAcceleration = 0.88;
    if (!evaluate(piece, limits, arch.data(), nullptr, spatial::Model::Midpoint, value)) {
        return 17;
    }
    limits.pathAcceleration = 3;
    // Unit curvature and equal endpoint speeds. Endpoint jerk is about
    // 1.682, but the first half reaches 1.698 at the midpoint.
    Fixture circle;
    circle.stations.fill(Node{{1, 0}, {0, 1}, {-1, 0}});
    std::array<double, 4> bend{1, 0.2, 1, -0.2};
    limits.pathJerk = 1.69;
    if (!evaluate(circle, limits, bend.data(), nullptr, spatial::Model::Midpoint, value) ||
        evaluate(circle, limits, bend.data(), nullptr, spatial::Model::MidpointJerk, value)) {
        return 18;
    }
    limits.pathJerk = 1.71;
    if (!evaluate(circle, limits, bend.data(), nullptr, spatial::Model::Midpoint, value) ||
        !evaluate(circle, limits, bend.data(), nullptr, spatial::Model::MidpointJerk, value)) {
        return 19;
    }
    // At a generous limit both sides are inactive. A new trial must
    // still reject an excessive jerk, then refresh both flags on success.
    std::array metrics{spatial::JerkMetric(circle.stations.front()),
                       spatial::JerkMetric(circle.stations.back())};
    spatial::JerkActivity activity;
    const auto trial = [&](double limit) {
        limits.pathJerk = limit;
        return spatial::spatialPiece(circle, limits, bend.data(), nullptr, spatial::Model::Selective,
                                     nullptr, nullptr, 1, metrics, &activity);
    };
    if (!trial(3) || activity.active[0] || activity.active[1] || trial(1.69) ||
        !trial(1.71) || !activity.active[0] || !activity.active[1]) {
        return 20;
    }
    // Inactive sides omit only the midpoint jerk derivatives.
    if (!trial(3)) {
        return 21;
    }
    spatial::Row selected[4]{}, reference[4]{};
    if (!spatial::spatialPiece(circle, limits, bend.data(), selected, spatial::Model::Selective,
                               nullptr, nullptr, 1, metrics, &activity) ||
        !spatial::spatialPiece(circle, limits, bend.data(), reference, spatial::Model::Midpoint,
                               nullptr, nullptr, 1)) {
        return 22;
    }
    for (int i = 0; i < 4; ++i) {
        if (std::abs(selected[i].rhs - reference[i].rhs) > 1e-10) {
            return 23;
        }
    }
    // Constant speed with excessive geometric jerk must pass only scalar checks.
    std::array<double, 4> cruise{1, 0, 1, 0};
    limits.pathJerk = 1;
    if (!spatial::spatialPiece(piece, limits, cruise.data(), nullptr, spatial::Model::Scalar) ||
        spatial::spatialPiece(piece, limits, cruise.data(), nullptr, spatial::Model::Coupled)) {
        return 5;
    }
    std::printf("640 gradient checks. Worst absolute error %.3g\n", worst);
}
