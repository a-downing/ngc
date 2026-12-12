// Refit the optimistic scalar profile only on constraints it reaches.
// The piece checks in publish() remain authoritative on every retry.
size_t splits = 0, cuts = 0;
const auto fit = [&](size_t first, size_t end) {
    double length = 0, old = 0, floorTime = 0;
    double V = 0, A = 0, J = 0;
    violation = end;
    for (size_t k = first; k < end; ++k) {
        const auto &p = localPieces[k];
        length += p.length;
        old += transitions[k].duration();
        floorTime += p.length / p.maximumVelocity;
        V = std::max(V, p.maximumVelocity);
        A = std::max(A, p.maximumAcceleration);
        J = std::max(J, p.maximumJerk);
    }
    if (!(old > floorTime + 1e-8)) {
        return false;
    }
    const auto start = boundaryStates[first], finish = boundaryStates[end];
    for (int pass = 0; pass < 3; ++pass) {
        if (std::max(start.velocity, finish.velocity) > V ||
            std::max(std::abs(start.acceleration), std::abs(finish.acceleration)) > A ||
            length >= V * (old - 1e-8)) {
            break;
        }
        ++countTrials.groups;
        const auto candidate = m_implementation->transitionPlanner.solveSpeculative({
            .piece = localPieces[first].id, .length = length, .beginning = start, .ending = finish,
            .maximumVelocity = V, .maximumAcceleration = A, .maximumJerk = J});
        if (!candidate || candidate->duration() + 1e-8 >= old) {
            break;
        }
        if (pass > 0) {
            ++cuts;
        }
        conflict = Conflict::None;
        if (publish(first, end, old, *candidate)) {
            return true;
        }
        const auto &p = localPieces[violation];
        if (conflict == Conflict::Velocity) {
            V = p.maximumVelocity;
        } else if (conflict == Conflict::Acceleration) {
            A = p.maximumAcceleration;
        } else if (conflict == Conflict::Jerk) {
            J = p.maximumJerk;
        } else if (conflict == Conflict::Coupled && !coupledCheckFailure) {
            spatial::ConstraintActivity peaks;
            const auto check = coupledTimeScale(p, trial[violation - first], &peaks);
            if (!check) {
                coupledCheckFailure = check.error();
                break;
            }
            // A new scalar profile can shift the sample. Leave a small
            // margin, then validate the entire replacement again.
            if (peaks.capA >= A && peaks.capJ >= J) {
                break;
            }
            A = std::min(A, 0.99 * peaks.capA);
            J = std::min(J, 0.99 * peaks.capJ);
        } else {
            break;
        }
    }
    return false;
};

const auto refine = [&](auto &&self, size_t first, size_t end) -> void {
    const size_t n = end - first;
    if (n < 2 || coupledCheckFailure || fit(first, end)) {
        return;
    }
    const size_t guard = (n + 3) / 4;
    size_t cut = first + n / 2;
    if (violation >= first + guard && violation <= end - guard) {
        cut = violation;
    } else {
        double minimum = INFINITY;
        for (size_t k = first + guard; k <= end - guard; ++k) {
            const double cap = std::min(localPieces[k-1].maximumVelocity, localPieces[k].maximumVelocity);
            if (cap < minimum) {
                minimum = cap;
                cut = k;
            }
        }
    }
    ++splits;
    self(self, first, cut);
    self(self, cut, end);
    // Give the split state a chance to move after fitting both children.
    if (n >= 3 && !coupledCheckFailure) {
        improve(cut - 1, cut + 1, 1.);
        improve(cut - 1, cut + 1, .8);
    }
};
refine(refine, 0, localPieces.size());
if (std::getenv("PIECE_TRACE")) {
    std::printf("refinement %zu %zu\n", splits, cuts);
}

// Optional short reverse sweep for trajectories sensitive to the split positions.
if (mode == 45 || mode == 46) {
    for (size_t width : {8, 5, 3}) {
        for (size_t end = localPieces.size(); end >= width; end -= std::max(size_t(1), width / 4)) {
            improve(end - width, end, .8);
        }
    }
}
