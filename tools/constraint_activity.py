"""Constraint utilization on the final replay of the adaptive mesh experiment."""
import csv


def instrument(source):
    mark = "const auto coupledTimeScale = [&](const LocalPiece &piece, const ScalarTransition &transition"
    assert source.count(mark) == 1
    source = source.replace(mark, mark + ", spatial::ConstraintActivity *peaks = nullptr")
    mark = "consider(std::sqrt(accelerationSquared), limits.pathAcceleration, 0.5);"
    assert source.count(mark) == 1
    source = source.replace(mark, """
                if (peaks) {
                    peaks->acceleration = std::max(peaks->acceleration, std::sqrt(accelerationSquared) / limits.pathAcceleration);
                    peaks->jerk = std::max(peaks->jerk, std::sqrt(jerkSquared) / limits.pathJerk);
                    peaks->tighten(peaks->capA, acceleration, accelerationSquared, limits.pathAcceleration,
                                   station.tangent, [&](size_t k) {
                        return station.curvature[k] * velocity * velocity;
                    });
                    peaks->tighten(peaks->capJ, jerk, jerkSquared, limits.pathJerk,
                                   station.tangent, [&](size_t k) {
                        return 3 * station.curvature[k] * velocity * acceleration
                               + station.thirdDerivative[k] * velocity * velocity * velocity;
                    });
                }
                """ + mark)
    mark = "                return result;\n            }\n\n            appliedMaterializationCorrection"
    assert source.count(mark) == 1
    return source.replace(mark, r"""
                if (allowMesh && std::getenv("PIECE_TRACE")) {
                    for (size_t i = 0; i < localPieces.size(); ++i) {
                        const auto &p = localPieces[i];
                        const auto &part = transitions[i];
                        double v = 0, a = 0, j = 0;
                        spatial::ConstraintActivity peaks;
                        for (const auto &s : part) {
                            const double q = s.jerk();
                            const double t = q == 0 ? 0. : std::clamp(-s.acceleration(0)/q, 0., s.duration);
                            v = std::max({v, s.velocity(0), s.velocity(t), s.velocity(s.duration)});
                            a = std::max({a, std::abs(s.acceleration(0)), std::abs(s.acceleration(s.duration))});
                            j = std::max(j, std::abs(q));
                        }
                        if (p.requiresCoupledCheck) {
                            const auto checked = coupledTimeScale(p, part, &peaks);
                            if (!checked) {
                                return std::unexpected(checked.error());
                            }
                        } else {
                            peaks.acceleration = a / limits.pathAcceleration;
                            peaks.jerk = j / limits.pathJerk;
                        }
                        std::printf("usage %zu %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g\n",
                                    i, p.length, p.maximumVelocity, part.duration(),
                                    part.beginning.velocity/p.maximumVelocity, v/p.maximumVelocity,
                                    a/p.maximumAcceleration, j/p.maximumJerk, peaks.acceleration, peaks.jerk);
                    }
                }
""" + mark)


def report(lines, path, duration):
    rows = [list(map(float, line.split()[1:])) for line in lines if line.startswith("usage ")]
    assert rows and abs(sum(r[3] for r in rows) - duration) < 1e-6
    assert all(i == row[0] and max(row[4:]) < 1.00001 for i, row in enumerate(rows))
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow("index length cap seconds entry speed acceleration jerk path_acceleration path_jerk".split())
        writer.writerows(rows)
    refinement = [s for s in lines if s.startswith("refinement ")]
    if refinement:
        _, splits, cuts = refinement[-1].split()
        print(path.name, "split points", splits, "retry candidates", cuts)
    for threshold in (0.999999, 0.99):
        counts = [sum(row[k] >= threshold for row in rows) for k in range(5, 10)]
        print(path.name, threshold, counts, "any", sum(max(row[5:]) >= threshold for row in rows), "of", len(rows))
