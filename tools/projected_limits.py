"""Compare independent coupled corrections with the existing spatial mode."""
from statistics import median


def instrument(source):
    def before(mark, text):
        nonlocal source
        assert source.count(mark) == 1, mark
        source = source.replace(mark, text + mark)

    before("const auto coupledTimeScale =", """
        struct Projection {
            double acceleration;
            double jerk;
        };
        const bool project = std::getenv("PROJECT_LIMITS") != nullptr;
        std::vector<Projection> original;
        if (project) {
            original.reserve(localPieces.size());
            for (const auto &piece : localPieces) {
                original.push_back({piece.maximumAcceleration, piece.maximumJerk});
            }
        }

        Projection *target = nullptr;

        const auto coupledCap = [](double value, double squared, double along, double limit) {
            // For vector F and unit tangent T, solve |F + T delta| = limit
            // for the nearest reduction of the signed scalar component.
            const auto excess = squared - limit * limit;
            const auto slope = value < 0 ? -along : along;
            if (slope <= 0 || slope * slope <= excess) {
                return 0.0;
            }

            // Leave room for the change of station speeds on the retry.
            return 0.9999 * (std::abs(value) - excess / (slope + std::sqrt(slope * slope - excess)));
        };

        """)
    before("auto accelerationSquared = 0.0;", """double alongAcceleration = 0;
                double alongJerk = 0;
                """)
    before("accelerationSquared += coordinateAcceleration", """if (target) {
                        alongAcceleration += station.tangent[axis] * coordinateAcceleration;
                        alongJerk += station.tangent[axis] * coordinateJerk;
                    }
                    """)
    before("consider(std::sqrt(accelerationSquared)", """if (target) {
                    if (accelerationSquared > limits.pathAcceleration * limits.pathAcceleration) {
                        target->acceleration = std::min(target->acceleration, coupledCap(acceleration, accelerationSquared, alongAcceleration, limits.pathAcceleration));
                    }
                    if (jerkSquared > limits.pathJerk * limits.pathJerk) {
                        target->jerk = std::min(target->jerk, coupledCap(jerk, jerkSquared, alongJerk, limits.pathJerk));
                    }
                }

                """)
    return source


def benchmark(run, check_cubics, work):
    import numpy as np
    from adaptive_mesh import spline_cases
    from direct_splines import check, geometry

    for case, path in spline_cases(work):
        if not path.stem.endswith(("-16", "-256")):
            continue
        feeds = np.array([float(line.split()[1]) for line in path.read_text().splitlines() if line.startswith("feed ")])
        for project in (False, True):
            results = [run(39, case, path=path, project=project) for _ in range(7)]
            data = results[0][5]
            ends, duration, _ = check_cubics(data, case)
            ms = median(r[0] for r in results)*1000
            if not project:
                reference, original, base_ms = ends, duration, ms
                continue
            assert duration <= original + 1e-9
            assert ends.keys() == reference.keys() and all(abs(ends[k]-reference[k]) < 1e-8 for k in ends)

            # Independently check the emitted cubics on the analytic 3D curve.
            length = np.diff([0., *reference.values()])
            ids, h, _, v, c, _ = np.array([
                [int(line.split()[0])-1, *map(float.fromhex, line.split()[1:])]
                for line in data.decode().splitlines()]).T
            ids = ids.astype(int)
            limits = (ids, length, feeds[ids], np.full_like(h, case[0]), None)
            phases = (h, np.r_[v, 0.], np.r_[2*c, 0.])
            evaluate = geometry(length, path.stem.startswith("uneven"))
            peak, violations = check(limits, phases, evaluate, 8193 if len(length) == 16 else 513)
            assert not violations, (path.stem, peak)
            print(f"{path.stem:22} {original:.7f} -> {duration:.7f} s  {100*(1-duration/original):.4f}% saved  "
                  f"{base_ms:.3f} -> {ms:.3f} ms  peak {peak:.8f}")
