#pragma once

// Standalone spatial proposal for path_tempo_experiment.py. All arithmetic
// here is outside the production library. z = [v0^2, a0, v1^2, a1, ...].
// Minimize a weighted sum of 1/sqrt(x) with
// logarithmic barriers. Endpoints at rest are fixed and excluded from
// quadrature. This surrogate supplies a starting point, not a time law.
#include <algorithm>
#include <cmath>
#include <vector>

namespace spatial {
// Store the lower triangle only. h[d] = H[row,row-d].
struct Row {
    double h[4]{}, rhs{};
};
enum class Model { Frozen, ShortFrozen, Scalar, Coupled };

// For linear acceleration in the two halves of a piece, integrating
// dx/ds = 2a determines the midpoint acceleration and both slopes.
template <class Piece, class Limits>
bool spatialPiece(const Piece &p, const Limits &limits, const double *x, Row *rows, Model model,
                  double *logSlacks = nullptr) {
    const double h = 1 / p.length;
    const double a = x[1], b = x[3], m = (x[2] - x[0]) * h / 2;
    // At the two ends and the midpoint, x means speed squared.
    const double mid = 2 * m - (a + b) / 2;
    auto barrier = [&](double slack, const double *gradient, const double *component, double w) {
        if (!(slack > 0)) {
            return false;
        }
        if (logSlacks) {
            *logSlacks += std::log(slack);
        }
        if (!rows) {
            return true;
        }
        // Accumulate the negative barrier gradient and a positive
        // semidefinite Hessian approximation using the dominant curvature.
        const double r = 1 / slack;
        for (int i = 0; i < 4; ++i) {
            const double d = gradient[i] * r;
            rows[i].rhs += d;
            for (int j = 0; j <= i; ++j) {
                rows[i].h[i - j] += (d * gradient[j] + w * component[i] * component[j]) * r;
            }
        }
        return true;
    };
    const double dm[] = {-h, -0.5, h, -0.5};
    double da[4];
    for (int i = 0; i < 4; ++i) {
        da[i] = -2 * mid * dm[i];
    }
    if (!barrier(p.maximumAcceleration * p.maximumAcceleration - mid * mid, da, dm, 2)) {
        return false;
    }

    const double center = (x[0] + x[2]) / 2 + p.length * (a - b) / 4;
    const double dx[] = {.5, p.length / 4, .5, -p.length / 4};
    if (!barrier(center, dx, dx, 0)) {
        return false;
    }
    for (int side : {0, 2}) {
        const double X = x[side], acc = x[side + 1];
        const double slope = (side == 0 ? 4 * m - 3 * a - b : a + 3 * b - 4 * m) * h;
        double ds[4];
        for (int i = 0; i < 4; ++i) {
            ds[i] = (side == 0 ? 2 : -2) * h * (dm[i] - (i == side + 1));
        }
        const double J = p.maximumJerk;
        double g[4]{};
        for (bool midPoint : {true, false}) {
            const double speed2 = midPoint ? center : X;
            if (rows) {
                for (int i = 0; i < 4; ++i) {
                    g[i] = -slope * (slope * (!midPoint ? double(i == side) : dx[i]) + 2 * speed2 * ds[i]);
                }
            }
            if (!barrier(J * J - speed2 * slope * slope, g, ds, 2 * speed2)) {
                return false;
            }
        }
        if (model == Model::Scalar || !p.requiresCoupledCheck || X == 0) {
            continue;
        }
        // At each endpoint, path acceleration is F and jerk is sqrt(X)*B.
        // Differentiate their squared norms. No division by speed is needed.
        const auto &st = side == 0 ? p.stations.front() : p.stations.back();
        double norm = 0, normA = 0, dS = 0, dX = 0, dA = 0, dAx = 0, dAa = 0;
        for (std::size_t t = 0; t < st.tangent.size(); ++t) {
            const double T = st.tangent[t], C = st.curvature[t], D = st.thirdDerivative[t];
            const double B = T * slope + 3 * C * acc + D * X, F = T * acc + C * X;
            norm += B * B;
            normA += F * F;
            dS += B * T;
            dX += B * D;
            dA += 3 * B * C;
            dAx += F * C;
            dAa += F * T;
        }
        for (int i = 0; i < 4; ++i) {
            g[i] = -2 * X * dS * ds[i];
        }
        g[side] -= norm + 2 * X * dX;
        g[side + 1] -= 2 * X * dA;
        if (!barrier(limits.pathJerk * limits.pathJerk - X * norm, g, ds, 2 * X)) {
            return false;
        }
        double ag[4]{}, unit[4]{};
        ag[side] = -2 * dAx;
        ag[side + 1] = -2 * dAa;
        unit[side + 1] = 1;
        if (!barrier(limits.pathAcceleration * limits.pathAcceleration - normA, ag, unit, 2)) {
            return false;
        }
    }
    return true;
}

template <class Pieces, class States, class Limits>
bool optimize(const Pieces &pieces, const States &seed, States &states, const Limits &limits, Model model) {
    const auto n = pieces.size();
    if (n < 2 || states.front().velocity || states.back().velocity || states.front().acceleration ||
        states.back().acceleration) {
        return false;
    }
    std::vector<double> z(2 * n + 2), dz(z.size()), trial(z.size()), ref(n + 1), k(n), weights(n + 1);
    std::vector<Row> rows(z.size());
    constexpr double reserve = 0.5;
    const int iterations = model == Model::Frozen ? 32 : 20;
    double total = 0;
    for (std::size_t i = 0; i <= n; ++i) {
        z[2 * i] = 0.4 * seed[i].velocity * seed[i].velocity;
        ref[i] = std::max(states[i].velocity, seed[i].velocity);
    }
    for (std::size_t i = 0; i < n; ++i) {
        const auto &p = pieces[i];
        if (!std::isfinite(p.maximumJerk + p.maximumAcceleration + p.maximumVelocity)) {
            return false;
        }
        const double v = std::max(1e-12, (ref[i] + ref[i + 1]) / 2);
        k[i] = reserve * p.maximumJerk * p.length / v;
        weights[i] += p.length;
        weights[i + 1] += p.length;
        total += 2 * p.length / v;
    }
    // Assemble the negative gradient and Hessian. For line search,
    // check the same slacks without touching the factored matrix.
    auto assemble = [&](const auto &x, double mu, bool derivatives) {
        if (derivatives) {
            std::fill(rows.begin(), rows.end(), Row{});
        }
        for (std::size_t i = 1; i < n; ++i) {
            auto j = 2 * i;
            double X = x[j], a = x[j + 1];
            const auto &l = pieces[i - 1], &r = pieces[i];
            double A = std::min(l.maximumAcceleration, r.maximumAcceleration);
            double V = std::min(l.maximumVelocity, r.maximumVelocity);
            // Leave speed headroom for acceleration to unwind. The sign
            // determines which adjacent jerk limit governs the ramp.
            const double H = (a > 0 ? r : l).maximumJerk;
            const double C = V / H;
            double gap = V * V - X - C * a * a;
            if (!(X > 0 && gap > 0 && std::abs(a) < A)) {
                return false;
            }
            if (derivatives) {
                double g = weights[i] * n / total / (2 * X * std::sqrt(X) * mu);
                rows[j].rhs = g + 1 / X - 1 / gap;
                rows[j].h[0] = 1.5 * g / X + 1 / (X * X) + 1 / (gap * gap);
                rows[j + 1].rhs = 1 / (A + a) - 1 / (A - a) - 2 * C * a / gap;
                rows[j + 1].h[0] = 1 / ((A + a) * (A + a)) + 1 / ((A - a) * (A - a)) + 2 * C / gap +
                                   4 * C * C * a * a / (gap * gap);
                rows[j + 1].h[1] = 2 * C * a / (gap * gap);
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            const auto &p = pieces[i];
            if (model == Model::Scalar || model == Model::Coupled) {
                if (!spatialPiece(p, limits, x.data() + 2 * i, derivatives ? rows.data() + 2 * i : nullptr,
                                  model)) {
                    return false;
                }
                continue;
            }
            const double K = k[i], inv = 1 / (2 * p.length);
            const std::size_t j = 2 * i;
            // a = x'/2, so mean acceleration is the slope m below.
            // Freeze speed in |da/ds| <= J/v. Integrate the upper
            // acceleration envelope, clipping its peak at A. Reflection
            // gives the lower bound. Each slack touches four unknowns.
            for (double sign : {-1., 1.}) {
                double a = sign * x[j + 1], b = sign * x[j + 3], m = sign * (x[j + 2] - x[j]) * inv;
                double extra = std::max(0., (K + a + b) / 2 - p.maximumAcceleration);
                double slack = (a + b) / 2 + K / 4 - ((a - b) * (a - b) / 4 + extra * extra) / K - m;
                if (!(slack > 0)) {
                    return false;
                }
                if (!derivatives) {
                    continue;
                }
                double g[4] = {inv, .5 - (a - b + 2 * extra) / (2 * K), -inv, .5 + (a - b - 2 * extra) / (2 * K)};
                for (int t = 0; t < 4; ++t) {
                    g[t] *= sign / slack;
                    rows[j + t].rhs += g[t];
                    for (int u = 0; u <= t; ++u) {
                        rows[j + t].h[t - u] += g[t] * g[u];
                    }
                }
                double q = 1 / (2 * K * slack);
                rows[j + 1].h[0] += extra > 0 ? 2 * q : q;
                rows[j + 3].h[0] += extra > 0 ? 2 * q : q;
                rows[j + 3].h[2] -= extra > 0 ? 0 : q;
            }
        }
        return true;
    };
    for (int t = 0; t < 40 && !assemble(z, 1, false); ++t) {
        for (double &v : z) {
            v *= 0.5;
        }
    }
    double mu = 0.04;
    for (int iter = 0; iter < iterations; ++iter) {

        if (!assemble(z, mu, true)) {
            return false;
        }
        // Eliminate the three subdiagonals, leaving the two fixed
        // variables at each end untouched. Linear cost per iteration.
        for (std::size_t i = 2; i < 2 * n; ++i) {
            auto &r = rows[i];
            if (!(r.h[0] > 0 && std::isfinite(r.h[0]))) {
                return false;
            }
            for (std::size_t j = i + 1; j < std::min(2 * n, i + 4); ++j) {
                double f = rows[j].h[j - i] / r.h[0];
                rows[j].rhs -= f * r.rhs;
                for (std::size_t m = i + 1; m <= j; ++m) {
                    rows[j].h[j - m] -= f * rows[m].h[m - i];
                }
            }
        }
        for (std::size_t i = 2 * n; i-- > 2;) {
            double b = rows[i].rhs;
            for (std::size_t j = i + 1; j < std::min(2 * n, i + 4); ++j) {
                b -= rows[j].h[j - i] * dz[j];
            }
            dz[i] = b / rows[i].h[0];
        }
        // Dampen until strictly feasible. Shrink the barrier weight only
        // after a substantial step. The iteration budget is fixed.
        double step = 1;
        for (;; step *= .6) {
            if (step < 1e-12) {
                return false;
            }
            for (size_t i = 0; i < z.size(); ++i) {
                trial[i] = z[i] + step * dz[i];
            }
            if (assemble(trial, mu, false)) {
                break;
            }
        }
        z.swap(trial);
        if (step >= 0.5) {
            mu = std::max(1e-8, mu * 0.5);
        }
    }
    // Restore exact cruise plateaus when very close to the cap.
    // Ruckig and the normal sampled checks still vet the proposal.
    constexpr double snap = 1e-4;
    for (std::size_t i = 1; i < n; ++i) {
        double v = std::sqrt(z[2 * i]);

        const auto V = std::min(pieces[i - 1].maximumVelocity, pieces[i].maximumVelocity);
        const auto A = std::min(pieces[i - 1].maximumAcceleration, pieces[i].maximumAcceleration);
        if (V - v <= snap * V && std::abs(z[2 * i + 1]) < std::sqrt(snap) * A) {
            states[i] = {.velocity = V};
        } else {
            states[i] = {.velocity = v, .acceleration = z[2 * i + 1]};
        }
    }
    return true;
}
} // namespace spatial
