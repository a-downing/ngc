// Included inside the private PathPlanner::solveLocal experiment. Keep outer
// states fixed and publish a replacement only after every cut has passed.
std::vector<ScalarTransition> trial;
size_t violation = 0;
enum class Conflict { None, Velocity, Acceleration, Jerk, Coupled };
Conflict conflict = Conflict::None;

const auto publish = [&](size_t first, size_t end, double old, const auto &segments) {
    const auto start = boundaryStates[first], finish = boundaryStates[end];
    if (trial.size() < end - first) {
        trial.resize(end - first);
    }
    auto from = start;
    double pos = 0, duration = 0, offset = 0;
    size_t idx = 0;
    for (size_t k = first; k < end; ++k) {
        const auto &p = localPieces[k];
        violation = k;
        auto &part = trial[k - first];
        part = {};
        part.beginning = from;
        const double stop = pos + p.length;
        const double tol = transitionDistanceTolerance(p.length);
        while (idx < segments.size()) {
            // Rebase each cubic exactly at the cut. Keep the original
            // jerk, position relative to the piece and the original ID.
            const auto &s = segments[idx];
            if (s.position(s.duration) < s.position(0)) {
                return false;
            }

            const double delta = s.position(s.duration) - stop;
            const bool aligned =
                delta == 0 ||
                (mesh && std::abs(delta) <= std::min(tol, 128 * std::numeric_limits<double>::epsilon() *
                                                              std::max(1., stop)));
            const bool cut = k + 1 < end && !aligned && delta > 0;

            const auto until = cut ? stationTime(s, stop) : s.duration;
            if (until > offset && !part.push({.piece = p.id,
                                              .duration = until - offset,
                                              .c0 = s.position(offset) - pos,
                                              .c1 = s.velocity(offset),
                                              .c2 = s.acceleration(offset) / 2,
                                              .c3 = s.c3})) {
                return false;
            }
            if (cut) {
                offset = until;
                break;
            }
            ++idx;
            offset = 0;
            if (k + 1 < end && aligned) {
                break;
            }
        }
        if (part.empty() || std::abs(part.front().c0) > tol) {
            return false;
        }
        const auto &last = part.back();
        if (std::abs(last.position(last.duration) - p.length) > tol) {
            return false;
        }
        part.ending = {.velocity = last.velocity(last.duration),
                       .acceleration = last.acceleration(last.duration)};
        const double vt = std::max(1e-12, p.maximumVelocity * 1e-10);
        const double at = std::max(1e-12, p.maximumAcceleration * 1e-10);
        const auto &head = part.front();
        if (std::abs(head.velocity(0) - from.velocity) > vt ||
            std::abs(head.acceleration(0) - from.acceleration) > at) {
            return false;
        }
        if (k + 1 == end && (std::abs(part.ending.velocity - finish.velocity) > vt ||
                             std::abs(part.ending.acceleration - finish.acceleration) > at)) {
            return false;
        }
        for (const auto &seg : part) {
            const auto q = seg.jerk();
            if (!(seg.duration > 0) || std::abs(q) > p.maximumJerk * (1 + 1e-10) + 1e-12) {
                conflict = Conflict::Jerk;
                return false;
            }
            const auto extremum = q == 0 ? 0. : std::clamp(-seg.acceleration(0) / q, 0., seg.duration);
            for (double t : {0., seg.duration, extremum}) {
                if (!(seg.velocity(t) >= -vt && seg.velocity(t) <= p.maximumVelocity + vt &&
                      std::abs(seg.acceleration(t)) <= p.maximumAcceleration + at)) {
                    conflict = seg.velocity(t) > p.maximumVelocity + vt ? Conflict::Velocity : Conflict::Acceleration;
                    return false;
                }
            }
        }
        if (settings.applySampledCorrections && !coupledFeasible(p, part)) {
            conflict = Conflict::Coupled;
            return false;
        }
        duration += part.duration();
        from = part.ending;
        pos = stop;
    }
    if (idx != segments.size() || duration + 1e-8 >= old) {
        return false;
    }
    ++countTrials.wins;
    trial[end - first - 1].ending = finish;
    for (size_t k = first; k < end; ++k) {
        transitions[k] = trial[k - first];
        boundaryStates[k] = transitions[k].beginning;
    }
    return true;
};
const auto improve = [&](size_t first, size_t end, double f, bool relaxed = false, bool seed = false) {
    violation = end;
    double length = 0, old = seed ? INFINITY : 0;
    double V = relaxed ? 0 : INFINITY, A = V, J = V;
    for (size_t k = first; k < end; ++k) {
        const auto &p = localPieces[k];
        V = relaxed ? std::max(V, p.maximumVelocity) : std::min(V, p.maximumVelocity);
        A = relaxed ? std::max(A, p.maximumAcceleration) : std::min(A, p.maximumAcceleration);
        J = relaxed ? std::max(J, p.maximumJerk) : std::min(J, p.maximumJerk);
        length += p.length;
        if (!seed) {
            old += transitions[k].duration();
        }
    }
    const auto start = boundaryStates[first], finish = boundaryStates[end];
    A = std::max(A * f, std::max(std::abs(start.acceleration), std::abs(finish.acceleration)));
    J *= f;
    if (relaxed || end - first <= 6) {
        V = std::max({V, start.velocity, finish.velocity});
    }
    if (!std::isfinite(V) || !std::isfinite(A) || !std::isfinite(J)) {
        return false;
    }
    if (length >= V * (old - 1e-8) || std::max(start.velocity, finish.velocity) > V ||
        std::max(std::abs(start.acceleration), std::abs(finish.acceleration)) > A) {
        return false;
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
        return false;
    }

    return publish(first, end, old, *proposal);
};
