def add_coarse_grid(source, header):
    # The inner solve is on timing intervals, with the original station
    # geometry translated into interval coordinates. Never coarsen twice.
    decl = "const MaterializationCorrection &materializationCorrection)"
    text = header.read_text()
    assert text.count(decl + ";") == 1
    header.write_text(text.replace(decl + ";", decl[:-1] + ", bool allowMesh = true);"))
    assert source.count(decl + " {") == 1
    source = source.replace(decl + " {", decl[:-1] + ", bool allowMesh) {")
    guard = "if (settings.boundaryAccelerationMode == BoundaryAccelerationMode::Optimized) {"
    mark = "const auto transitionDuration ="
    assert source.count(guard) == source.count(mark) == 1
    source = source.replace(guard, r"""
const bool mesh = allowMesh && (mode == 41 || mode == 42);
#include "GroupTiming.inc"
// Try the least restrictive scalar limits first. Only skip the
// dense solve if the result also passes every original check.
bool whole = false;
const bool optimized = settings.boundaryAccelerationMode == BoundaryAccelerationMode::Optimized;
if (mesh && optimized && localPieces.size() > 1) {
    whole = improve(0, localPieces.size(), 1., true);
    if (coupledCheckFailure) {
        return std::unexpected(*coupledCheckFailure);
    }
}

if (whole) {
    std::printf("mesh whole\n");
}

bool reduced = false;
if (mesh && optimized && !whole && localPieces.size() > 1) {
    // Group by physical ramp distance and changes in limits.
    // The input count is used only to check the reduction.
    std::vector<size_t> cuts{0};
    for (size_t i = 0; i < localPieces.size();) {
        const auto &base = localPieces[i];
        const double V = base.maximumVelocity;
        const double A = base.maximumAcceleration;
        const double J = base.maximumJerk;
        const double target = V * (V/A + A/J) / 8;
        double length = base.length;
        while (++i < localPieces.size()) {
            const auto &p = localPieces[i];
            if (length + p.length > target || std::abs(p.maximumVelocity - V) > 0.01 * V ||
                std::abs(p.maximumAcceleration - A) > 0.1 * A ||
                std::abs(p.maximumJerk - J) > 0.1 * J) {
                break;
            }
            length += p.length;
        }
        // Keep normal-density regions on the original grid. A small
        // dense region can still benefit even when the whole path is sparse.
        if (i - cuts.back() < 8) {
            for (size_t k = cuts.back() + 1; k < i; ++k) {
                cuts.push_back(k);
            }
        }
        cuts.push_back(i);
    }
    // Avoid paying for a second solve when most variables would remain.
    if (cuts.size() - 1 <= localPieces.size() / 2) {
        std::vector<LocalPiece> grid;
        for (size_t i = 1; i < cuts.size(); ++i) {
            auto &cell = grid.emplace_back(localPieces[cuts[i-1]]);
            for (size_t k = cuts[i-1]+1; k < cuts[i]; ++k) {
                const auto &p = localPieces[k];
                for (auto station : p.stations) {
                    station.distance += cell.length;
                    cell.stations.push_back(station);
                }
                cell.length += p.length;
                cell.maximumVelocity = std::min(cell.maximumVelocity, p.maximumVelocity);
                cell.maximumAcceleration = std::min(cell.maximumAcceleration, p.maximumAcceleration);
                cell.maximumJerk = std::min(cell.maximumJerk, p.maximumJerk);
                cell.requiresCoupledCheck |= p.requiresCoupledCheck;
            }
        }
        const auto candidate = solveLocal(std::move(grid), {}, beginning, ending, limits, settings, {}, false);
        if (candidate) {
            double old = 0;
            for (const auto &t : transitions) {
                old += t.duration();
            }
            reduced = publish(0, localPieces.size(), old, candidate->timeLaw.segments);
            if (coupledCheckFailure) {
                return std::unexpected(*coupledCheckFailure);
            }
            if (reduced) {
                std::printf("mesh reduced %zu\n", cuts.size()-1);
            }
        }
    }
}
if (optimized && !whole && !reduced) {""")
    return source.replace(mark, r"""
if (mesh) {
    const auto refine = [&](auto &&self, size_t first, size_t end) -> void {
        const size_t n = end - first;
        if (n <= 32 || coupledCheckFailure) {
            return;
        }
        if (improve(first, end, 1., true)) {
            return;
        }
        const size_t failed = violation;
        if (improve(first, end, 1.) || improve(first, end, 0.95)) {
            return;
        }
        // Split near the first conflict or a sharp speed change.
        // Keep both children substantial to bound recursion depth.
        const size_t guard = (n + 3) / 4;
        size_t cut = first + n / 2;
        if (failed >= first + guard && failed <= end - guard) {
            cut = failed;
        } else {
            double jump = 0;
            for (size_t k = first + guard; k <= end - guard; ++k) {
                const double left = localPieces[k - 1].maximumVelocity;
                const double right = localPieces[k].maximumVelocity;
                const double delta = std::abs(left - right) / std::max(left, right);
                if (delta > jump) {
                    jump = delta;
                    cut = k;
                }
            }
        }
        self(self, first, cut);
        self(self, cut, end);
    };
    refine(refine, 0, localPieces.size());
    if (coupledCheckFailure) {
        return std::unexpected(*coupledCheckFailure);
    }
}
""" + mark)


def spline_cases(work):
    """Use cubic blossoms to preserve the geometry across knot refinements."""
    from math import hypot, pi, sin

    # Both curves use x=t and z=t^2/4. The second has four distinct
    # cubic sections with continuous first and second derivatives.
    for uneven in (False, True):
        changes = [(0.25, -8.), (0.5, 8.), (0.75, -8.)] if uneven else []

        def speed(t):
            dy = 12*t*t - 3*t if uneven else 6*(t-0.5)**2
            dy += sum(3*c*max(0., t-k)**2 for k, c in changes)
            return hypot(1, dy, 0.5*t)

        steps = 4096
        weighted = sum((4 if i % 2 else 2)*speed(i/steps) for i in range(1, steps))
        length = (speed(0) + speed(1) + weighted) / (3*steps)
        for counts in ((4,)*4, (64,)*4, (512,)*4, (16, 16, 256, 16)):
            # Keep section boundaries and feed changes exactly at quarters.
            # In the last layout only the third quarter is densely sampled.
            breaks = []
            for quarter, count in enumerate(counts):
                for i in range(count):
                    offset = 0.35*sin(i*pi/2) if uneven else 0.
                    breaks.append((quarter + (i + offset)/count)/4)
            n = len(breaks)
            breaks.append(1.)
            knots = [0.]*3 + breaks + [1.]*3
            controls = []
            for i in range(n+3):
                a, b, c = knots[i+1:i+4]
                x = (a+b+c)/3
                square = (a*b + b*c + c*a)/3
                y = 4*a*b*c - 1.5*square if uneven else 2*(a-0.5)*(b-0.5)*(c-0.5)
                for k, coefficient in changes:
                    y += coefficient*max(0., a-k)*max(0., b-k)*max(0., c-k)
                controls.append(f"control {x} {y} {square/4}")
            for varying in (False, True):
                name = "variable" if varying else "constant"
                kind = "uneven" if uneven else "spline"
                path = work / f"{kind}-{name}-{n}.txt"
                feeds = [(1.4, 0.8, 1.8, 1.1)[int(4*breaks[i])] if varying else 1.5 for i in range(n)]
                lines = ["ngc_g64_geometry 1", "units inch", "curve_count 1", f"curve_interval 0 {length}",
                         f"feed_count {n}", *(f"feed {v}" for v in feeds), "curve bspline", "degree 3",
                         f"control_count {len(controls)}", *controls, f"knot_count {len(knots)}",
                         *(f"knot {k}" for k in knots), "end_curve", "end_geometry"]
                path.write_text("\n".join(lines) + "\n")
                yield (10, 500, 1), path
