#pragma once

// Standalone spatial proposal for path_tempo_experiment.py. All arithmetic
// here is outside the production library. z = [v0^2, a0, v1^2, a1, ...].
// Both station quadrature and two-phase duration use logarithmic barriers.
// The result is a proposal. Actual transitions still require validation.
#include <algorithm>
#include <cmath>
#include <vector>

namespace spatial {
// Store the lower triangle only. h[d] = H[row,row-d].
struct Row {
    double h[4]{}, rhs{};
};
enum class Model { Frozen, ShortFrozen, Scalar, Coupled, Duration, Adaptive, Temporal, Envelope, Ramp, Midpoint };

// Two constant jerks of equal duration h give L = 2*u*h + c*h^2.
// Use the smaller root and implicitly differentiate with respect to u,c.
// Only free states have nonzero speed. Rest endpoints stay fixed.
struct Phase {
    double h{}, dh[4]{}, mid{}, dm[4]{};
};
inline bool timeTerm(const double *x, double length, Row *rows, double scale, Phase &phase) {
    const double v = std::sqrt(x[0]), w = std::sqrt(x[2]), u = (v + w) / 2, c = (x[1] - x[3]) / 3;
    const double disc = u * u + c * length;
    if (!(disc > 0)) {
        return false;
    }
    const double s = std::sqrt(disc), h = length / (u + s);
    phase.h = h;
    phase.mid = (w - v) / h - (x[1] + x[3]) / 2;
    if (!rows) {
        return true;
    }
    const double U[] = {v > 0 ? .25 / v : 0, 0, w > 0 ? .25 / w : 0, 0};
    const double C[] = {0, 1. / 3, 0, -1. / 3};
    const double hu = -h / s, hc = hu * h / 2;
    const double huu = h * (1 + u / s) / disc;
    const double huc = h * h * (1 + u / (2 * s)) / disc;
    const double hcc = h * h * (h / 2 + length / (4 * s)) / disc;
    for (int i = 0; i < 4; ++i) {
        phase.dh[i] = hu * U[i] + hc * C[i];
        phase.dm[i] = ((i == 0 ? -2 : 2) * U[i] - (w - v) * phase.dh[i] / h) / h - (i % 2) * .5;
        rows[i].rhs -= scale * phase.dh[i];
        for (int j = 0; j <= i; ++j) {
            rows[i].h[i - j] +=
                scale * (huu * U[i] * U[j] + huc * (U[i] * C[j] + U[j] * C[i]) + hcc * C[i] * C[j]);
        }
        if (U[i] != 0) {
            rows[i].h[0] -= scale * hu * U[i] / (2 * x[i]);
        }
    }
    return true;
}

// Integrate 1/v under the two acceleration cones and the speed cap.
// The uncapped cones meet at P^2 = (X+Y)/2 + A*L. A capped peak
// inserts a cruise. Both branches have the same first derivative.
template <class Piece>
double envelopeTime(const Piece &p, const double *x, Row *rows, double scale) {
    const double A = p.maximumAcceleration, V = p.maximumVelocity;
    const double peak2 = (x[0] + x[2]) / 2 + A * p.length;
    const bool cruise = peak2 >= V * V;
    const double peak = cruise ? V : std::sqrt(peak2);
    double time = p.length / peak;
    const double cross = cruise ? 0 : scale / (8 * A * peak * peak * peak);
    for (int i : {0, 2}) {
        const double v = std::sqrt(x[i]);
        time += (peak - v) * (peak - v) / (2 * A * peak);
        if (rows && v > 0) {
            rows[i].rhs += scale * (1 / v - 1 / peak) / (2 * A);
            rows[i].h[0] += scale / (4 * A * v * v * v) - cross;
        }
    }
    if (rows) {
        rows[2].h[2] -= cross;
    }
    return time;
}

// Estimate the non-cruising distance once from the zero-acceleration seed.
// Each symmetric jerk-limited ramp travels at its mean endpoint speed.
// Retain a margin of four jerk phases so near-cruise states still carry weight.
template <class Piece>
double rampWeight(const Piece &p, double left, double right) {
    const double V = p.maximumVelocity, A = p.maximumAcceleration, J = p.maximumJerk;
    double distance = 0;
    for (double v : {left, right}) {
        const double dv = std::max(0., V - v);
        const double time = dv * J > A * A ? dv / A + A / J : 2 * std::sqrt(dv / J);
        distance += time * (V + v) / 2;
    }
    return std::min(p.length, distance + 4 * V * A / J);
}

struct Progress {
    int steps{};
    double seconds{};
};

template <class Piece>
double maximumCurvatureSquared(const Piece &piece) {
    double maximum = 0;
    if (piece.requiresCoupledCheck) {
        for (const auto &station : piece.stations) {
            double norm = 0;
            for (double component : station.curvature) {
                norm += component * component;
            }
            maximum = std::max(maximum, norm);
        }
    }
    return maximum;
}

// For linear acceleration in the two halves of a piece, integrating
// dx/ds = 2a determines the midpoint acceleration and both slopes.
template <class Piece, class Limits>
bool spatialPiece(const Piece &p, const Limits &limits, const double *x, Row *rows, Model model,
                  double *logSlacks = nullptr, const Phase *phase = nullptr, double curvature2 = 0) {
    const double h = 1 / p.length;
    const double a = x[1], b = x[3], m = (x[2] - x[0]) * h / 2;
    // At the two ends and the midpoint, x means speed squared.
    const double mid = phase ? phase->mid : 2 * m - (a + b) / 2;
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
    const double spatialDm[] = {-h, -0.5, h, -0.5};
    const double *dm = phase ? phase->dm : spatialDm;
    double da[4];
    for (int i = 0; i < 4; ++i) {
        da[i] = -2 * mid * dm[i];
    }
    if (!barrier(p.maximumAcceleration * p.maximumAcceleration - mid * mid, da, dm, 2)) {
        return false;
    }

    const double center = (x[0] + x[2]) / 2 + p.length * (a - b) / 4;
    const double dx[] = {.5, p.length / 4, .5, -p.length / 4};
    if (!phase && !barrier(center, dx, dx, 0)) {
        return false;
    }
    if (curvature2 > 0) {
        // Tangential and normal acceleration are orthogonal in arc length.
        // Use the largest sampled curvature to cover bracketing geometry.
        double gradient[4];
        for (int i = 0; i < 4; ++i) {
            gradient[i] = da[i] - 2 * curvature2 * center * dx[i];
        }
        const double slack = limits.pathAcceleration * limits.pathAcceleration - mid * mid -
                             curvature2 * center * center;
        if (!barrier(slack, gradient, dm, 2)) {
            return false;
        }
    }
    for (int side : {0, 2}) {
        const double X = x[side], acc = x[side + 1];
        double slope = (side == 0 ? 4 * m - 3 * a - b : a + 3 * b - 4 * m) * h;
        double ds[4];
        for (int i = 0; i < 4; ++i) {
            ds[i] = (side == 0 ? 2 : -2) * h * (dm[i] - (i == side + 1));
        }
        const double J = p.maximumJerk;
        double g[4]{};
        if (phase) {
            // Time-linear acceleration makes each half's jerk constant.
            const double sign = side == 0 ? 1 : -1;
            const double jerk = sign * (mid - acc) / phase->h;
            for (int i = 0; i < 4; ++i) {
                ds[i] = (sign * (dm[i] - (i == side + 1)) - jerk * phase->dh[i]) / phase->h;
                g[i] = -2 * jerk * ds[i];
            }
            if (!barrier(J * J - jerk * jerk, g, ds, 2)) {
                return false;
            }
            // Quadratic velocity has control values v, v+a*h/2, vm on
            // the left, and vm, w-b*h/2, w on the right. vm is the mean
            // of the two inner controls. Bound those to enclose both curves.
            if (X > 0) {
                const double v = std::sqrt(X);
                const double control = v + sign * acc * phase->h / 2;
                double dc[4];
                for (int i = 0; i < 4; ++i) {
                    dc[i] = sign * (acc * phase->dh[i] + (i == side + 1) * phase->h) / 2;
                }
                dc[side] += 0.5 / v;
                if (!barrier(control, dc, dc, 0)) {
                    return false;
                }
                for (double &d : dc) {
                    d = -d;
                }
                if (!barrier(p.maximumVelocity - control, dc, dc, 0)) {
                    return false;
                }
            }
            if (X > 0 && p.requiresCoupledCheck) {
                // The shared coupled calculation below uses da/ds = jerk/v.
                const double v = std::sqrt(X);
                slope = jerk / v;
                for (double &d : ds) {
                    d /= v;
                }
                ds[side] -= slope / (2 * X);
            }
        } else {
            for (bool midPoint : {true, false}) {
                const double speed2 = midPoint ? center : X;
                if (rows) {
                    for (int i = 0; i < 4; ++i) {
                        g[i] =
                            -slope * (slope * (!midPoint ? double(i == side) : dx[i]) + 2 * speed2 * ds[i]);
                    }
                }
                if (!barrier(J * J - speed2 * slope * slope, g, ds, 2 * speed2)) {
                    return false;
                }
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
bool optimize(const Pieces &pieces, const States &seed, States &states, const Limits &limits, Model model,
              Progress &progress) {
    const auto n = pieces.size();
    if (n < 2 || states.front().velocity || states.back().velocity || states.front().acceleration ||
        states.back().acceleration) {
        return false;
    }
    std::vector<double> z(2 * n + 2), dz(z.size()), trial(z.size()), ref(n + 1), weights(n + 1);
    std::vector<double> k(model < Model::Scalar ? n : 0);
    std::vector<double> curvature2(model == Model::Midpoint ? n : 0);
    std::vector<Row> rows(z.size());
    constexpr double reserve = 0.5;
    const bool timed = model >= Model::Duration && model <= Model::Envelope;
    const bool adaptive = model == Model::Adaptive || model == Model::Temporal;
    const int iterations = model == Model::Frozen ? 32 : adaptive ? 28 : 20;
    int smallSteps = 0;
    double seconds = 0;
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
        if (!k.empty()) {
            k[i] = reserve * p.maximumJerk * p.length / v;
        }
        if (!curvature2.empty()) {
            curvature2[i] = maximumCurvatureSquared(p);
        }
        const bool weighted = model == Model::Ramp || model == Model::Midpoint;
        const double weight = weighted ? rampWeight(p, seed[i].velocity, seed[i + 1].velocity) : p.length;
        weights[i] += weight;
        weights[i + 1] += weight;
        total += 2 * p.length / v;
    }
    // Assemble the negative gradient and Hessian. For line search,
    // check the same slacks without touching the factored matrix.
    auto assemble = [&](const auto &x, double mu, bool derivatives) {
        seconds = 0;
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
                double g = timed ? 0 : weights[i] * n / total / (2 * X * std::sqrt(X) * mu);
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
            if (model >= Model::Scalar) {
                auto *block = derivatives ? rows.data() + 2 * i : nullptr;
                const auto *state = x.data() + 2 * i;
                Phase phase;
                if (model == Model::Envelope) {
                    seconds += envelopeTime(p, state, block, 2 * n / total / mu);
                } else if (timed) {
                    if (!timeTerm(state, p.length, block, 4 * n / total / mu, phase)) {
                        return false;
                    }
                    seconds += 2 * phase.h;
                }
                if (!spatialPiece(p, limits, state, block, model, nullptr,
                                  model == Model::Temporal ? &phase : nullptr,
                                  curvature2.empty() ? 0 : curvature2[i])) {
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
                double g[4] = {inv, .5 - (a - b + 2 * extra) / (2 * K), -inv,
                               .5 + (a - b - 2 * extra) / (2 * K)};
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
        // after a substantial step.
        const double previous = seconds;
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
        progress = {iter + 1, seconds};
        if (adaptive) {
            smallSteps = std::abs(previous - seconds) < 0.02 * previous && step >= 0.1 ? smallSteps + 1 : 0;
            if (smallSteps >= 2) {
                break;
            }
        }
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
