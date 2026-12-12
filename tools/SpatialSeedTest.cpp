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
    const double curvature2 = model == spatial::Model::Midpoint ? spatial::maximumCurvatureSquared(piece) : 0;
    return spatial::spatialPiece(piece, limits, x, rows, model, &value, temporal ? &phase : nullptr, curvature2);
}

int main() {
    Fixture piece;
    Limits limits;
    double worst = 0;
    for (auto model : {spatial::Model::Scalar, spatial::Model::Coupled, spatial::Model::Temporal,
                       spatial::Model::Midpoint}) {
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
    // Constant speed with excessive geometric jerk must pass only scalar checks.
    std::array<double, 4> cruise{1, 0, 1, 0};
    limits.pathJerk = 1;
    if (!spatial::spatialPiece(piece, limits, cruise.data(), nullptr, spatial::Model::Scalar) ||
        spatial::spatialPiece(piece, limits, cruise.data(), nullptr, spatial::Model::Coupled)) {
        return 5;
    }
    std::printf("512 gradient checks. Worst absolute error %.3g\n", worst);
}
