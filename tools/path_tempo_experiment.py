"""Standalone Windows Release experiment. Run after building the PathTempo example.
Generates and compiles a private instrumented copy. No change to the library.
Build path_tempo_tests and path_tempo_continuous_path_example first.
Run with python tools/path_tempo_experiment.py. Requires clang++ and the
existing Ninja Release build. All generated files stay under build/.

For fixed duration T, acceleration is bounded above pointwise by
min(A, a+J*t, b+J*(T-t)). Integrating gives gain() below. Its inverse
minimumTime() first chooses the upper or reflected lower envelope by
comparing dv to the single-ramp change. It then solves for peak
acceleration squared and adds a plateau when the peak exceeds A.
This is an exact minimum for the velocity/acceleration subproblem
without distance, velocity ceilings or geometric constraints.

If T_min = 2h, every monotone feasible motion contains disjoint initial
and final h-second windows. Integrate v+a*t-J*t^2/2 from the left and
w-b*t-J*t^2/2 from the right, or use the independent acceleration bound.
The larger lower bound can rule out a piece. Slack is experimental,
not a floating-point proof for the production solver's tolerances.

The earlier optional fast search (modes 3 and 4) freezes the traversal times at 2L/(v+w).
For those times the cap on junction speed rises with shared acceleration
on the left and falls on the right. Maximizing the smaller cap gives
balance(). This is a heuristic. Each selected trial still has to pass
the original scalar and sampled feasibility checks.

Mode 5 uses the incumbent durations and the derivatives of gain() to
predict both a joint weight and a velocity step. Mode 6 uses midpoints
with the same budget. Both first reduce dynamic limits on a violation,
reserving velocity reduction for the third and later violations per piece.
Modes 8 and 10 use integrated ramp lengths, an earlier stop on an accepted
first trial, and more conservative seed, repair and jerk correction settings.
Mode 10 disables the rejection filter to check mode 8. Mode 9 applies the
tuning alone to mode 5. These are experimental choices for the sample path.
Mode 11 shortens both local refinements to one sweep and then retimes
overlapping groups. Mode 12 applies the same group pass to the full ramp
search. Modes 13 and 14 replay these with the analytical filter disabled.
Ruckig solves one scalar move across each group. Cuts at the original
distances recover the per-piece cubics. A private build-only header
allows PathPlanner to assemble the cut transitions. The real library
sources and public headers stay untouched. Use --extra for three additional
parameter sets. Run with --trace for per-pass diagnostics and --extended
for prior modes. --nonlinear compares frozen-speed spatial proposals with
updated scalar and coupled endpoint constraints, including gradient checks.
"""
from pathlib import Path
import subprocess
import os
import sys
from statistics import median

# --spatial compares the one-sweep group reference with a 2x2 experiment
# without local refinement. Independently enable the global spatial seed
# and the two-phase fallback. Mode 19 replays mode 18 without pruning.
selective = "--selective" in sys.argv
midpoint_jerk = selective or "--midpoint-jerk" in sys.argv
feasibility = midpoint_jerk or "--feasibility" in sys.argv
timing = feasibility or "--timing" in sys.argv
duration_mode = timing or "--duration" in sys.argv
nonlinear = duration_mode or "--nonlinear" in sys.argv
spatial = nonlinear or "--spatial" in sys.argv
root = Path(__file__).resolve().parents[1]
pt = root / "path_tempo"
build = root / "build" / "path_tempo"
work = build / ("timing" if timing else "duration" if duration_mode else "spatial" if spatial else "experiment")
work.mkdir(exist_ok=True)
source = (pt / "src/Planner.cpp").read_text()
example = (pt / "examples/continuous_path.cpp").read_text()

probe = r"""
#include <cstdio>
#include <cstdlib>
namespace {
    const int mode = std::getenv("PROBE_MODE") ? std::atoi(std::getenv("PROBE_MODE")) : 0;
    struct Counters {
        long total{}, skip{}, wrong{}, groups{}, wins{};
        ~Counters() {
            std::fprintf(stderr, "%ld %ld %ld %ld %ld", total, skip, wrong, groups, wins);
        }
    } countTrials;

    // Integral of min(A, a + J*t, b + J*(T-t)) gives the maximum
    // velocity gain at fixed T. Reflect acceleration for the lower envelope.
    double minimumTime(double dv, double a, double b, double A, double J) {
        if (dv < (a + b) * std::abs(b - a) / (2 * J)) {
            dv = -dv;
            a = -a;
            b = -b;
        }
        const auto q = J * dv + (a * a + b * b) / 2;
        const auto peak = std::min(A, std::sqrt(std::max(0., q)));
        return (2 * peak - a - b + std::max(0., q - A * A) / A) / J;
    }

    // Max integral of acceleration, with both endpoint accelerations fixed.
    double gain(double t, double a, double b, double A, double J) {
        const auto peak = (a + b + J * t) / 2;
        const auto excess = std::max(0., peak - A);
        return (a + b) * t / 2 + J * t * t / 4
            - ((b - a) * (b - a) / 4 + excess * excess) / J;
    }

    // Largest acceleration envelope between (v,a) and an unknown exit
    // speed w with acceleration b. For a fixed time T its peak is p.
    // The two ramps take r=(p-a)/J and d=(p-b)/J. Integrating gives
    // w = v+p*T-J*(r^2+d^2)/2 and L below. At fixed b,
    // dL/dT=w+J*d^2/2 and dw/dT=p. Holding L fixed therefore gives
    // dw/db=d-p*d^2/(2*w+J*d^2). Use this tangent to predict a trial,
    // never to declare feasibility. Reverse time on the departing piece.
    template<class Piece>
    double rampStep(const Piece &piece, double time, double v, double u,
                    double a, double b, double du, double db) {
        const double A = piece.maximumAcceleration, J = piece.maximumJerk;
        const double rise = (A-a)/J, fall = (A-b)/J;
        const double entry = v + (A+a)*rise/2;
        const double first = v*rise + (2*a+A)*rise*rise/6;
        const double last = entry*fall + (2*A+b)*fall*fall/6;
        double w, d, p;
        if (piece.length >= first + last) {
            // Adding h seconds at A increases distance by
            // (entry + A*fall)*h + A*h^2/2, including the final ramp.
            const double c = entry + A*fall;
            w = std::sqrt(c*c + 2*A*(piece.length-first-last)) - J*fall*fall/2;
            d = fall;
            p = A;
        } else {
            // No plateau. Use the incumbent duration and three Newton
            // updates within the triangular range, then evaluate once more.
            for (int i = 0; i <= 3; ++i) {
                time = std::clamp(time, std::abs(a-b)/J, std::max(std::abs(a-b)/J, rise+fall));
                p = (a+b+J*time)/2;
                const double r = (p-a)/J;
                d = (p-b)/J;
                w = v + p*time - J*(r*r+d*d)/2;
                const double length = v*time + p*time*time/2 - J*(r*r*(3*time-r)+d*d*d)/6;
                const double derivative = w + J*d*d/2;
                if (i == 3 || derivative <= 0) {
                    break;
                }
                time += (piece.length-length)/derivative;
            }
        }
        if (!(w > u) || !std::isfinite(w)) {
            return 0;
        }
        const auto slope = d * (1 - p*d/(2*w+J*d*d));
        const auto rate = du - slope*db;
        return rate > 0 ? (w-u)/rate : INFINITY;
    }

    // Linearize u - v <= gain(T,a,b). For a fixed length, estimate
    // dT/du = -T/(v+u) from a trapezoidal velocity integral. The exact
    // envelope derivatives are dGain/dT = peak, dGain/db = (peak-b)/J.
    // du and db parameterize either the repair weight or velocity alone.
    template<class Piece>
    double step(const Piece &piece, double time, double v, double u,
                double a, double b, double du, double db) {
        const double A = piece.maximumAcceleration, J = piece.maximumJerk;
        if ((mode == 8 || mode >= 10) && std::isfinite(A) && std::isfinite(J)) {
            return rampStep(piece, time, v, u, a, b, du, db);
        }
        const double peak = std::min(A, (a + b + J * time) / 2);
        const double slope = du * (1 + peak * time / (v + u)) - (peak - b) * db / J;
        const double residual = v - u + gain(time, a, b, A, J);
        return slope > 0 && residual >= 0 ? residual / slope : INFINITY;
    }

    template<class P, class S>
    double balance(const P &l, const P &r, const S &x, const S &y, double u) {
        const auto A = std::min(l.maximumAcceleration, r.maximumAcceleration);
        if (x.velocity + u <= 0 || y.velocity + u <= 0 || !std::isfinite(A)) {
            return 0;
        }
        const auto tl = 2 * l.length / (x.velocity + u);
        const auto tr = 2 * r.length / (y.velocity + u);
        const auto jl = l.maximumJerk, jr = r.maximumJerk;
        auto lo = std::max({-A, x.acceleration - jl*tl, y.acceleration - jr*tr});
        auto hi = std::min({ A, x.acceleration + jl*tl, y.acceleration + jr*tr});
        if (lo > hi) {
            return std::clamp((lo + hi) / 2, -A, A);
        }
        // Left cap increases with c, right cap decreases. Compare cheap
        // analytical bounds only. No trajectory solves inside this loop.
        for (int i = 0; i < 10; ++i) {
            const double c = (lo + hi) / 2;
            if (x.velocity + gain(tl,x.acceleration,c,l.maximumAcceleration,jl)
                < y.velocity + gain(tr,-y.acceleration,-c,r.maximumAcceleration,jr)) {
                lo = c;
            } else {
                hi = c;
            }
        }
        return (lo + hi) / 2;
    }

    template<class P, class S>
    bool impossible(const P &p, const S &x, const S &y) {
        const auto A = p.maximumAcceleration, J = p.maximumJerk;
        const auto v = x.velocity, w = y.velocity, a = x.acceleration, b = y.acceleration;
        if (!(A > 0 && J > 0 && std::isfinite(A) && std::isfinite(J))) {
            return false;
        }
        // Avoid the discontinuity between the two envelopes when a
        // one-ramp velocity change is indistinguishable within tolerance.
        const auto ramp = (a + b) * std::abs(b - a) / (2 * J);
        if (std::abs(w - v - ramp) < 1e-9 * (1 + p.maximumVelocity)) {
            return false;
        }
        const auto t = minimumTime(w - v, a, b, A, J) / 2;
        // First and last t seconds cannot overlap. Integrate speed bounds
        // from each end. Any extra time contributes nonnegative distance.
        const auto distance = (v + w) * t + std::max(-A, (a - b) / 2 - J * t / 3) * t * t;
        return distance > p.length * 1.000001 + 1e-10;
    }
}
"""
before = "const auto transition = m_implementation->transitionPlanner.solveSpeculative({"
assert source.count(before) == 1
source = source.replace(before, r"""
                    ++countTrials.total;
                    const auto skip = mode && impossible(piece, boundaryStates[pieceIndex], boundaryStates[pieceIndex+1]);
                    countTrials.skip += skip;
                    if (mode >= 2 && mode != 7 && mode != 10 && mode < 13 && skip) {
                        return false;
                    }
                    """ + before)
mark = "transitions[pieceIndex] = *transition;"
assert source.count(mark) == 1
i = source.index("if (!transition)", source.index(before))
source = source[:i] + "countTrials.wrong += skip && transition.has_value();\n" + source[i:]
source = source.replace("const auto solvePiece =", r"""
                const auto rejected = [&](size_t k) {
                    return impossible(localPieces[k], boundaryStates[k], boundaryStates[k+1]);
                };
                const auto solvePiece =""")
source = source.replace("solvePiece(leftPiece) && solvePiece(rightPiece)",
    "!(mode >= 2 && mode != 7 && mode != 10 && mode < 13 && rejected(rightPiece)) && solvePiece(leftPiece) && solvePiece(rightPiece)")
source = source.replace("if (!solvePiece(leftPiece) ||", "if ((mode >= 2 && mode != 7 && mode != 10 && mode < 13 && rejected(rightPiece)) || !solvePiece(leftPiece) ||")
source = source.replace("const std::array candidates{", """
                    const auto balanced = mode == 4 ? balance(localPieces[leftPiece], localPieces[rightPiece],
                        boundaryStates[station-1], boundaryStates[station+1], originalState.velocity)
                        : proposedBoundaryStates[station].acceleration;
                    const std::array candidates{
                        mode >= 3 ? balanced : originalState.acceleration,""")
source = source.replace("candidateIndex < candidates.size()", "candidateIndex < (mode >= 5 ? 4 : mode >= 3 ? 2 : candidates.size())")
source = source.replace("iteration < BOUNDARY_REFINEMENT_BISECTIONS", "iteration < (mode >= 3 ? 3 : BOUNDARY_REFINEMENT_BISECTIONS)")
source = source.replace("sweep < maximumSweeps", "sweep < ((mode == 11 || mode == 13) ? 1 : mode >= 5 ? 6 : mode >= 3 ? 2 : maximumSweeps)")
# Use the actual previous solution to predict the first trial, then retain
# the existing local solve, feasibility checks and bracket updates.
for variable in ("trialWeight", "velocity"):
    mark = f"const auto {variable} = std::midpoint(low, high);"
    assert source.count(mark) == 1
    i = source.rindex("for (unsigned iteration", 0, source.index(mark))
    derivative = """
                        const double target = proposedBoundaryStates[station].velocity;
                        const double du = (target-u)*(target+u)/(2*u*(1-low));
                        const double db = proposedBoundaryStates[station].acceleration;
    """ if variable == "trialWeight" else "const double du = 1, db = 0;"
    source = source[:i] + """
                    auto prediction = std::midpoint(low, high);
                    if ((mode == 5 || mode >= 7) && originalState.velocity > 0) {
                        const auto &x = boundaryStates[station-1], &y = boundaryStates[station+1];
                        const double u = originalState.velocity, b = originalState.acceleration;
                        """ + derivative + """
                        const double delta = std::min({high-low,
                            step(localPieces[leftPiece], originalLeft.duration(), x.velocity, u, x.acceleration, b, du, db),
                            step(localPieces[rightPiece], originalRight.duration(), y.velocity, u, -y.acceleration, -b, du, -db)});
                        if (delta > 0) {
                            prediction = low + ((mode == 8 || mode >= 10) ? 0.999 : 0.92) * delta;
                        }
                    }
                    """ + source[i:]
    source = source.replace(mark, f"const auto {variable} = iteration == 0 ? prediction : std::midpoint(low, high);")

# Leave acceleration headroom in the seed, back off failed proposals more
# quickly and reserve more jerk on curved pieces. These are tuning parameters,
# not new machine limits. Keep materialization correction unchanged.
source = source.replace("return piece.maximumAcceleration * (1.0 - ACCELERATION_SEED_RESERVE);",
    "return piece.maximumAcceleration * (mode >= 8 ? 0.75 : 1.0 - ACCELERATION_SEED_RESERVE);")
source = source.replace("weight * BOUNDARY_REPAIR_WEIGHT_FACTOR",
    "weight * (mode >= 8 ? 0.3 : BOUNDARY_REPAIR_WEIGHT_FACTOR)")
source = source.replace("maximumJerk /= factor * factor * factor;",
    "maximumJerk /= factor * factor * factor * (mode >= 8 ? factor*factor : 1.0);", 1)
# Once the ramp estimate fits, keep the duration comparison but skip further
# attempts at the same boundary this visit. Failed trials still bisect.
for trial in ("velocity", "trialWeight"):
    mark = f"low = {trial};"
    assert source.count(mark) == 1
    source = source.replace(mark, mark + """
                        if ((mode == 8 || mode >= 10) && iteration == 0) {
                            high = low;
                        }""")
source = source.replace("iteration < (mode >= 3 ? 3", "high > low && iteration < (mode >= 3 ? 3")

# Changing the speed cap can force a cruising neighbor to brake, causing
# a new peak jerk violation one piece farther along on every pass.
source = source.replace("std::vector<detail::ReachabilityCache>",
    "std::vector<unsigned> hits(localPieces.size()); std::vector<detail::ReachabilityCache>")
cap = "localPieces[pieceIndex].maximumVelocity /= factor;"
assert cap in source
source = source.replace(cap, r"""
                    if (std::getenv("TRACE_PASSES")) {
                        std::printf("pass %zu piece %zu scale %.8f speeds %.8f %.8f\n", correctionPass,
                            pieceIndex, factor, baselineBoundaryStates[pieceIndex].velocity,
                            baselineBoundaryStates[pieceIndex+1].velocity);
                    }
                    if (mode < 5 || ++hits[pieceIndex] > 2) {
                        localPieces[pieceIndex].maximumVelocity /= factor;
                    }
""", 1)
example = example.replace("maximumCorrectionPasses = 128",
    'maximumCorrectionPasses = std::getenv("EXTEND_PASSES") ? 256u : 128u')
example = "#include <cstdlib>\n#include <cstdio>\n" + example
example = example.replace('    std::println("trajectory duration:', r"""
    if (auto *out = std::fopen("trajectory.txt", "w")) {
        for (const auto &s : planned->timeLaw.segments) {
            std::fprintf(out, "%llu %a %a %a %a %a\n", (unsigned long long)s.piece,
                         s.duration, s.c0, s.c1, s.c2, s.c3);
        }
        std::fclose(out);
    }
    std::println("trajectory duration:""")

# Fail visibly if edits to the production solver invalidate the experiment.
assert source.count("mode >= 2 && mode != 7 && mode != 10 && mode < 13 && rejected(rightPiece)") == 3
assert source.count("mode >= 3 ? 3") == 2
assert "mode >= 3 ? 2 : maximumSweeps" in source
assert "mode >= 3 ? 2 : candidates.size()" in source
assert "trajectory.txt" in example
# Only the experiment can construct a sliced ScalarTransition.
folder = work / "private" / "path_tempo"
folder.mkdir(exist_ok=True, parents=True)
header = (pt / "include/path_tempo/Planner.h").read_text()
friend = "friend class ScalarTransitionPlanner;"
assert header.count(friend) == 1
(folder / "Planner.h").write_text(header.replace(friend, friend + " friend class PathPlanner;"))

marker = "                const auto transitionDuration ="
assert source.count(marker) == 1
source = source.replace(marker, r"""
                if (mode >= 11 && mode <= 14) {
                    // Fixed outer states isolate the group from both neighbors.
                    // Reuse storage. Only publish after validating the entire group.
                    std::array<ScalarTransition, 32> trial;
                    const auto improve = [&](size_t first, size_t end, double f) {
                        double length = 0, old = 0;
                        double V = INFINITY, A = INFINITY, J = INFINITY;
                        for (size_t k = first; k < end; ++k) {
                            const auto &p = localPieces[k];
                            V = std::min(V, p.maximumVelocity);
                            A = std::min(A, p.maximumAcceleration);
                            J = std::min(J, p.maximumJerk);
                            length += p.length;
                            old += transitions[k].duration();
                        }
                        const auto start = boundaryStates[first], finish = boundaryStates[end];
                        A = std::max(A * f, std::max(std::abs(start.acceleration), std::abs(finish.acceleration)));
                        J *= f;
                        if (end - first <= 6) {
                            V = std::max({V, start.velocity, finish.velocity});
                        }
                        if (!std::isfinite(V) || !std::isfinite(A) || !std::isfinite(J)) {
                            return;
                        }
                        if (length >= V * (old - 1e-8) || std::max(start.velocity, finish.velocity) > V ||
                            std::max(std::abs(start.acceleration), std::abs(finish.acceleration)) > A) {
                            return;
                        }
                        ++countTrials.groups;
                        const auto proposal =
                            m_implementation->transitionPlanner.solveSpeculative({.piece = localPieces[first].id,
                                                                                  .length = length,
                                                                                  .beginning = start,
                                                                                  .ending = finish,
                                                                                  .maximumVelocity = V,
                                                                                  .maximumAcceleration = A,
                                                                                  .maximumJerk = J});
                        if (!proposal || proposal->duration() + 1e-8 >= old) {
                            return;
                        }

                        auto from = start;
                        double pos = 0, duration = 0, offset = 0;
                        size_t idx = 0;
                        for (size_t k = first; k < end; ++k) {
                            const auto &p = localPieces[k];
                            auto &part = trial[k - first];
                            part = {};
                            part.beginning = from;
                            const double stop = pos + p.length;
                            const double tol = transitionDistanceTolerance(p.length);
                            while (idx < proposal->size()) {
                                // Rebase each cubic exactly at the cut. Keep the original
                                // jerk, position relative to the piece and the original ID.
                                const auto &s = (*proposal)[idx];
                                if (s.position(s.duration) < s.position(0)) {
                                    return;
                                }
                                const bool cut = k + 1 < end && s.position(s.duration) > stop;
                                const auto until = cut ? stationTime(s, stop) : s.duration;
                                if (until > offset && !part.push({.piece = p.id,
                                                                  .duration = until - offset,
                                                                  .c0 = s.position(offset) - pos,
                                                                  .c1 = s.velocity(offset),
                                                                  .c2 = s.acceleration(offset) / 2,
                                                                  .c3 = s.c3})) {
                                    return;
                                }
                                if (cut) {
                                    offset = until;
                                    break;
                                }
                                ++idx;
                                offset = 0;
                                if (k + 1 < end && s.position(s.duration) == stop) {
                                    break;
                                }
                            }
                            if (part.empty() || std::abs(part.front().c0) > tol) {
                                return;
                            }
                            const auto &last = part.back();
                            if (std::abs(last.position(last.duration) - p.length) > tol) {
                                return;
                            }
                            part.ending = {.velocity = last.velocity(last.duration),
                                           .acceleration = last.acceleration(last.duration)};
                            const double vt = std::max(1e-12, p.maximumVelocity * 1e-10);
                            const double at = std::max(1e-12, p.maximumAcceleration * 1e-10);
                            const auto &head = part.front();
                            if (std::abs(head.velocity(0) - from.velocity) > vt ||
                                std::abs(head.acceleration(0) - from.acceleration) > at) {
                                return;
                            }
                            if (k + 1 == end && (std::abs(part.ending.velocity - finish.velocity) > vt ||
                                                 std::abs(part.ending.acceleration - finish.acceleration) > at)) {
                                return;
                            }
                            for (const auto &seg : part) {
                                const auto q = seg.jerk();
                                if (!(seg.duration > 0) || std::abs(q) > p.maximumJerk * (1 + 1e-10) + 1e-12) {
                                    return;
                                }
                                const auto extremum = q == 0 ? 0. : std::clamp(-seg.acceleration(0) / q, 0., seg.duration);
                                for (double t : {0., seg.duration, extremum}) {
                                    if (!(seg.velocity(t) >= -vt && seg.velocity(t) <= p.maximumVelocity + vt &&
                                          std::abs(seg.acceleration(t)) <= p.maximumAcceleration + at)) {
                                        return;
                                    }
                                }
                            }
                            if (settings.applySampledCorrections && !coupledFeasible(p, part)) {
                                return;
                            }
                            duration += part.duration();
                            from = part.ending;
                            pos = stop;
                        }
                        if (idx != proposal->size() || duration + 1e-8 >= old) {
                            return;
                        }
                        ++countTrials.wins;
                        trial[end - first - 1].ending = finish;
                        for (size_t k = first; k < end; ++k) {
                            transitions[k] = trial[k - first];
                            boundaryStates[k] = transitions[k].beginning;
                        }
                    };
                    // Sweep large windows first. Retry in reverse with more
                    // headroom for the coupled path constraints on curved sections.
                    for (size_t width : {32, 16, 8, 5, 3, 2}) {
                        for (double f : {1., 0.8}) {
                            for (size_t i = 0; i + width < stationCount; i += std::max(size_t(1), width / 5)) {
                                auto k = f == 0.8 ? stationCount - 1 - width - i : i;
                                improve(k, k + width, f);
                            }
                        }
                    }
                    if (coupledCheckFailure) {
                        return std::unexpected(*coupledCheckFailure);
                    }
                }

""" + marker)

if spatial:
    probe += """
#include "SpatialSeed.h"
#include <chrono>
"""
    source = source.replace("mode <= 14", "mode <= 40")
    source = source.replace("mode < 13 &&", "(mode < 13 || (mode >= 15 && mode != 19 && mode != 22 && mode != 23 && (mode <= 27 || mode == 31 || mode == 32 || mode == 35 || mode == 37 || mode == 39))) &&")
    source = source.replace("mode >= 5 ? 6 :", "mode >= 15 ? 0 : mode >= 5 ? 6 :")
    mark = "const auto proposedBoundaryStates ="
    assert source.count(mark) == 1
    source = source.replace(mark, r"""
                if (mode == 16 || mode >= 18) {
                    using spatial::Model;
                    const auto model = mode == 39 || mode == 40 ? Model::Selective
                        : mode == 37 || mode == 38 ? Model::MidpointJerk
                        : mode == 35 || mode == 36 ? Model::Midpoint
                        : mode == 31 || mode == 33 ? Model::Envelope
                        : mode == 32 || mode == 34 ? Model::Ramp
                        : mode == 25 || mode == 28 ? Model::Duration
                        : mode == 26 || mode == 29 ? Model::Adaptive
                        : mode == 27 || mode == 30 ? Model::Temporal
                        : mode == 20 || mode == 22 ? Model::Scalar
                        : mode == 21 || mode == 23 ? Model::Coupled
                        : mode == 24 ? Model::ShortFrozen : Model::Frozen;
                    const auto start = std::chrono::steady_clock::now();
                    spatial::Progress progress;
                    const auto ok = spatial::optimize(localPieces, baselineBoundaryStates, boundaryStates, limits, model, progress);
                    const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now()-start);
                    std::printf("spatial %s %d %.6f %.6f\n", ok ? "solved" : "fallback", progress.steps, progress.seconds, elapsed.count());
                }
                """ + mark)
    # The spatial profile sometimes admits a gentle transition where the
    # fastest scalar solve reverses direction or violates a coupled limit.
    # Two equal half-times h with jerks j+dj and j-dj give
    # L = (v+w)*h + (a-b)*h^2/3. Use the cancellation-free smaller root.
    mark = "const auto solvePiece ="
    assert source.count(mark) == 1
    source = source.replace(mark, r"""
                const auto interpolate = [&](size_t i) {
                    const auto &p = localPieces[i];
                    const auto x = boundaryStates[i], y = boundaryStates[i+1];
                    const double avg = (x.velocity+y.velocity)/2;
                    const double disc = avg*avg + (x.acceleration-y.acceleration)*p.length/3;
                    if (!(disc >= 0 && avg+std::sqrt(disc) > 0)) {
                        return false;
                    }
                    const double h = p.length/(avg+std::sqrt(disc));
                    const double j = (y.acceleration-x.acceleration)/(2*h);
                    const double dj = (y.velocity-x.velocity-(x.acceleration+y.acceleration)*h)/(h*h);
                    if (!(h > 0 && std::isfinite(h) && std::abs(j)+std::abs(dj) <= p.maximumJerk)) {
                        return false;
                    }
                    ScalarTransition pair;
                    pair.beginning = x;
                    pair.ending = y;
                    double s = 0, v = x.velocity, a = x.acceleration;
                    for (double q : {j+dj, j-dj}) {
                        if (!pair.push({.piece=p.id, .duration=h, .c0=s, .c1=v, .c2=a/2, .c3=q/6})) {
                            return false;
                        }
                        const auto &seg = pair.back();
                        const double extremum = q == 0 ? 0 : std::clamp(-a/q, 0., h);
                        for (double t : {0., h, extremum}) {
                            if (!(seg.velocity(t) >= 0 && seg.velocity(t) <= p.maximumVelocity &&
                                  std::abs(seg.acceleration(t)) <= p.maximumAcceleration)) {
                                return false;
                            }
                        }
                        s = seg.position(h);
                        v = seg.velocity(h);
                        a = seg.acceleration(h);
                    }
                    if (!(std::abs(s-p.length) <= transitionDistanceTolerance(p.length) &&
                          std::abs(v-y.velocity) <= 1e-12 && std::abs(a-y.acceleration) <= 1e-12)) {
                        return false;
                    }
                    if (settings.applySampledCorrections && !coupledFeasible(p, pair)) {
                        return false;
                    }
                    transitions[i] = pair;
                    return true;
                };
                """ + mark)
    # Use the fallback only in initial validation and repair. Do not mask
    # a failure of the station coverage check or change baseline correction.
    for queue in ("failed", "stillFailing"):
        import re
        source, changes = re.subn(
            r"if \(!solvePiece\(pieceIndex\)\) \{\s+" + queue +
            r"\.push_back\(pieceIndex\);\s+\} else if \(settings.applySampledCorrections && "
            r"!coupledFeasible\(localPieces\[pieceIndex\], transitions\[pieceIndex\]\)\) \{",
            """if (!solvePiece(pieceIndex) || (settings.applySampledCorrections &&
                            !coupledFeasible(localPieces[pieceIndex], transitions[pieceIndex]))) {
                            if (mode >= 17 && !coupledCheckFailure && interpolate(pieceIndex)) {
                                continue;
                            }""", source)
        assert changes == 1

if duration_mode:
    mark = "if (repairRound == maximumRepairRounds)"
    assert source.count(mark) == 1
    source = source.replace(mark, r'std::printf("repair %zu\n", failed.size()); ' + mark)

if timing:
    from trajectory_timing import instrument, report
    source = instrument(source)

(work / "probe.cpp").write_text(source.replace("namespace path_tempo {",probe+"\nnamespace path_tempo {",1))
(work / "main.cpp").write_text(example)
objects = sorted((build / "CMakeFiles/path_tempo_continuous_path_example.dir/examples").glob("*.obj"))
objects = [obj for obj in objects if obj.name != "continuous_path.cpp.obj"]
exe = work / "probe.exe"
flags = ["clang++", "-std=c++23", "-Iprivate", "-I" + str(root / "tools"), "-O3", "-DNDEBUG", "-D_CRT_SECURE_NO_WARNINGS", "-D_USE_MATH_DEFINES", "-D_DLL",
                "-D_MT", "-Xclang", "--dependent-lib=msvcrt",
                *["-I" + str(pt / d) for d in ("include","examples","src","third_party/ruckig/include")],
                ]
def compile_probe(*args):
    subprocess.run([*flags, *args], cwd=work, check=True)


if nonlinear:
    gradient_test = work / "gradient_test.exe"
    compile_probe("-fuse-ld=lld-link", root / "tools/SpatialSeedTest.cpp", "-o", gradient_test)
    subprocess.run([gradient_test], cwd=work, check=True)

compile_probe("-c", "probe.cpp", "-o", "probe.obj")
def link(name, *args):
    compile_probe("-fuse-ld=lld-link", "probe.obj", *args, build / "third_party/ruckig/ruckig.lib", "-o", name)


link(exe, "main.cpp", *objects)
test = work / "test.exe"
version = (pt / "CMakeLists.txt").read_text().split("project(PathTempo VERSION ")[1].split()[0]
link(test, f'-DPATH_TEMPO_EXPECTED_VERSION="{version}"', pt / "test/test.cpp", build / "PathTempo.lib")
# The first benchmark mode is the reference for independent cubic checks.
# Each replay disables pruning for the corresponding model.
if selective:
    benchmark_modes = (37, 39)
    test_modes = (37, 39)
    replays = {37: 38, 39: 40}
elif midpoint_jerk:
    benchmark_modes = (35, 37)
    test_modes = (35, 37)
    replays = {35: 36, 37: 38}
elif feasibility:
    benchmark_modes = (21, 32, 35)
    test_modes = (32, 35)
    replays = {21: 23, 32: 34, 35: 36}
elif timing:
    benchmark_modes = (21, 31, 32)
    test_modes = (31, 32)
    replays = {21: 23, 31: 33, 32: 34}
elif duration_mode:
    benchmark_modes = (21, 25, 26, 27)
    test_modes = (25, 26, 27)
    replays = {25: 28, 26: 29, 27: 30}
elif nonlinear:
    benchmark_modes = (18, 24, 20, 21)
    test_modes = (20, 21, 24)
    replays = {20: 22, 21: 23}
elif spatial:
    benchmark_modes = (11, 15, 16, 17, 18)
    test_modes = (15, 16, 17, 18)
    replays = {18: 19}
else:
    benchmark_modes = (8, 11, 12)
    test_modes = (11, 12)
    replays = {11: 13, 12: 14}

for test_mode in test_modes:
    subprocess.run([test], cwd=work, env=dict(os.environ, PROBE_MODE=str(test_mode)), check=True)

def run(mode, case, extend=False, trace=False, zero=False, path=None, profile=None):
    a, j, scale = case
    env = dict(os.environ, PROBE_MODE=str(mode))
    env.pop("PIECE_TRACE", None)
    if profile:
        env["PIECE_TRACE"] = "1"
    env.pop("EXTEND_PASSES", None)
    env.pop("TRACE_PASSES", None)
    if extend:
        env["EXTEND_PASSES"] = "1"
    if trace:
        env["TRACE_PASSES"] = "1"
    result = subprocess.run([exe, "-m", "zero" if zero else "optimized", "-u", "inch",
                             "-a", str(a), "-j", str(j), "-v", str(scale),
                             path or pt / "examples/data/continuous_path.txt"],
                            env=env, cwd=work, text=True, capture_output=True)
    if trace:
        (work / f"passes-{mode}.txt").write_text(result.stdout)
    if result.returncode:
        raise RuntimeError(result.stderr)
    calls, rejected, errors, groups, wins = map(int, result.stderr.split())
    lines = result.stdout.splitlines()
    duration = float(lines[-4].split()[-2])
    if profile:
        report(lines, profile, duration)
    planning = float(lines[-1].split()[-2])
    passes = int(lines[-2].split()[-1])
    data = (work / "trajectory.txt").read_bytes()
    assert len(data.splitlines()) == int(lines[-3].split()[-1]) > 0
    seed_time = [float(line.split()[-1]) for line in lines if line.startswith("spatial solved ")]
    if (mode == 16 or mode >= 18) and (not seed_time or any(line.startswith("spatial fallback") for line in lines)):
        raise RuntimeError("Spatial solver did not produce a proposal")
    steps = sum(int(line.split()[2]) for line in lines if line.startswith("spatial solved "))
    repairs = sum(int(line.split()[1]) for line in lines if line.startswith("repair "))
    return planning, duration, calls, rejected, errors, data, passes, groups, wins, sum(seed_time), steps, repairs


def check_cubics(data, limits):
    """Reconstruct PVA and piece ends independently from the output dump."""
    from math import isfinite
    amax, jmax, _ = limits
    ends = {}
    pos = vel = acc = 0.0
    previous = None
    for line in data.decode().splitlines():
        piece, *fields = line.split()
        t, p, v, c, d = map(float.fromhex, fields)
        if piece != previous:
            assert piece not in ends
            previous = piece
        assert t > 0 and abs(p-pos) < 1e-8 and abs(v-vel) < 1e-8 and abs(2*c-acc) < 1e-8
        pos = p + t*(v + t*(c + t*d))
        vel = v + t*(2*c + 3*d*t)
        acc = 2*c + 6*d*t
        assert isfinite(pos) and pos >= p-1e-9
        assert abs(6*d) <= jmax + 1e-8 and max(abs(acc), abs(2*c)) <= amax + 1e-8
        assert min(v, vel) >= -1e-9
        if d > 0 and 0 < -c/(3*d) < t:
            assert v-c*c/(3*d) >= -1e-9
        ends[piece] = pos
    assert abs(vel) < 1e-8 and abs(acc) < 1e-8
    return ends


def check_groups(case, runs):
    ref = check_cubics(runs[benchmark_modes[0]][0][5], case)
    for mode in test_modes:
        ends = check_cubics(runs[mode][0][5], case)
        assert list(ends) == list(ref)
        assert all(abs(ends[k]-ref[k]) < 1e-8 for k in ref)


half = (10, 500, 0.5)
try:
    if not duration_mode:
        run(0, half)
except RuntimeError as e:
    if "did not converge after 128 passes" not in str(e):
        raise
    print("Half-feed baseline reached 128 passes. Retrying only the reference with 256.")
if "--trace" in sys.argv:
    for mode in (0, 5, 8):
        print("half-feed zero mode passes", mode, run(mode, half, mode == 0, True, True)[6])

names = ["baseline", "shadow", "filter", "control", "balanced", "predict", "midpoint", "audit", "ramp", "tuned", "replay", "group", "full"]
cases = [(10, 500, 1), (5.1, 101, 1), (10, 500, 1.5), half]
if "--extra" in sys.argv:
    cases += [(7, 275, 0.85), (20, 800, 1.25), (4, 70, 1)]
    if selective:
        # Additional settings chosen after fixing the activation threshold.
        cases += [(8, 180, 1.1), (15, 350, 0.7), (12, 650, 1.4)]
names += ["audit11", "audit12", "control", "seed", "pair", "spatial", "audit18"]
names += ["scalar", "coupled", "audit20", "audit21", "frozen20"]
names += ["duration", "adaptive", "temporal", "audit25", "audit26", "audit27", "envelope", "weighted"]
names += ["audit31", "audit32", "midpointA", "audit35", "midpointJ", "audit37", "selective", "audit39"]


def geometry_cases():
    """Exercise the same loader and planner on known tangent-continuous paths."""
    from math import hypot, pi
    for name, count in (("short-lines", 256), ("mixed-lines", 96), ("circle", 32), ("helix", 32)):
        lines = ["ngc_g64_geometry 1", "units inch", f"curve_count {count}"]
        x, y, z = (0.5 if name in ("circle", "helix") else 0), 0, 0
        for i in range(count):
            start = f"from {x} {y} {z}"
            if name.endswith("lines"):
                length = 0.015625 if name == "short-lines" else (0.03125, 0.25, 1, 0.0625)[i % 4]
                x += length
                curve = ["curve line", start, f"to {x} 0 0"]
            else:
                rise = 0.03125 if name == "helix" else 0
                length = hypot(pi / 4, rise)
                x, y = -y, x
                curve = ["curve arc", start, f"to {x} {y} {z + rise}", f"center 0 0 {z}", "axis 0 0 1"]
                z += rise
            feed = 1.5 if name == "circle" else (1.5, 0.65, 2, 1)[i // 4 % 4]
            lines.extend([f"curve_interval 0 {length}", "feed_count 1", f"feed {feed}", *curve, "end_curve"])
        path = work / f"{name}.txt"
        lines.append("end_geometry")
        path.write_text("\n".join(lines) + "\n")
        yield (10, 500, 1), path


inputs = [(case, None) for case in cases]
if duration_mode:
    inputs.extend(geometry_cases())
for case, path in inputs:
    print("A, J, speed scale", case, path.name if path else "example", flush=True)
    modes = list(benchmark_modes)
    if "--extended" in sys.argv and case != half and not spatial:
        modes += [0, 1, 2, 3, 4, 5, 6, 9]
    runs = {i: [] for i in modes}
    for order in (modes, reversed(modes), modes):
        for mode in order:
            runs[mode].append(run(mode, case, case == half and mode == 0, path=path))
    check_groups(case, runs)
    # Replay the new search with the rejection filter disabled but counted.
    # The filter must agree with Ruckig on the new proposals as well.
    for mode, replay in replays.items():
        profile = None
        if timing:
            label = path.stem if path else "example"
            profile = work / f"{label}-{case[0]}-{case[1]}-{case[2]}-{names[mode]}.csv"
        audit = run(replay, case, path=path, profile=profile)
        if audit[4] or audit[5] != runs[mode][0][5]:
            raise RuntimeError("Filter changed the group search")
    if not spatial and runs[12][0][1] > runs[8][0][1]:
        raise RuntimeError("A group increased total duration")
    baseline = runs[0][0] if 0 in runs else runs[modes[0]][0]
    for mode, trials in runs.items():
        _, duration, calls, rejected, errors, data, passes, groups, wins, _, steps, repairs = trials[0]
        elapsed = median(t[0] for t in trials)
        assert all(t[5] == data for t in trials)
        print(f"{names[mode]:9} {elapsed:.4f}s motion {duration:.6f}s passes {passes} solves "
              f"{calls - (rejected if mode >= 2 and mode != 7 else 0) + groups} groups {wins}/{groups}"
              f" seed {median(t[9] for t in trials):.4f}s"
              + (f" steps {steps} repairs {repairs}" if duration_mode else ""), flush=True)
        if mode == 1:
            print("shadow rejections", rejected, "false positives", errors, flush=True)
        if mode <= 2 and (errors or data != baseline[5]):
            raise RuntimeError("Filter disagrees with reference")
