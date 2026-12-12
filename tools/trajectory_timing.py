"""Per-piece timing diagnostics for the private PathTempo benchmark."""
import csv
from collections import Counter, defaultdict


def instrument(source):
    def before(mark, code):
        nonlocal source
        assert source.count(mark) == 1
        source = source.replace(mark, code + "\n                " + mark)

    before("const auto proposedBoundaryStates =", r"""
                const bool tracing = std::getenv("PIECE_TRACE") != nullptr;
                std::vector<double> initial, repaired, grouped;
                const auto snapshot = [&](auto &times) {
                    if (tracing) {
                        for (const auto &transition : transitions) {
                            times.push_back(transition.duration());
                        }
                    }
                };""")
    # Record the largest required time scale for each rejected transition.
    # Only the initial solve and interpolation are sampled, before repair.
    before("const auto coupledTimeScale =", 'const char *limiter = "none";')
    source = source.replace("const double exponent) {", "const double exponent, const char *name) {")
    source = source.replace("required = std::max(required, std::pow(measured / limit, exponent));",
                            """const double scale = std::pow(measured / limit, exponent);
                    if (scale > required) {
                        limiter = name;
                        required = scale;
                    }""")
    for field in ("coordinateVelocity", "coordinateAcceleration", "coordinateJerk",
                  "pathAcceleration", "pathJerk"):
        line, = (s for s in source.splitlines() if "consider(" in s and "limits." + field in s)
        source = source.replace(line, line[:-2] + ', "' + field + '");')
    before("const auto interpolate =", 'const char *fallback = "root";')
    before("if (!(h > 0 && std::isfinite(h)", 'fallback = "jerk";')
    before("if (!pair.push(", 'fallback = "capacity";')
    before("if (!(seg.velocity(t) >= 0", """fallback = std::abs(seg.acceleration(t)) > p.maximumAcceleration
                                ? "acceleration" : "velocity";""")
    before("if (!(std::abs(s-p.length)", 'fallback = "endpoint";')
    before("if (settings.applySampledCorrections && !coupledFeasible(p, pair)) {",
           'fallback = "coupled";')
    before("const auto proposedBoundaryStates =", """
                std::vector<const char *> primary, recovery;
                if (tracing) {
                    primary.assign(localPieces.size(), "ok");
                    recovery.assign(localPieces.size(), "unused");
                }""")
    mark = "if (!solvePiece(pieceIndex) || (settings.applySampledCorrections &&"
    assert source.count(mark) == 2
    source = source.replace(mark, """const bool scalar = solvePiece(pieceIndex);
                    if (!scalar || (settings.applySampledCorrections &&""", 1)
    mark = "if (mode >= 17 && !coupledCheckFailure && interpolate(pieceIndex)) {"
    source = source.replace(mark, """if (tracing) {
                                primary[pieceIndex] = scalar ? limiter : "scalar";
                            }
                            if (mode >= 17 && !coupledCheckFailure && interpolate(pieceIndex)) {
                                if (tracing) {
                                    recovery[pieceIndex] = "ok";
                                }""", 1)
    before("failed.push_back(pieceIndex);", """if (tracing) {
                            recovery[pieceIndex] = std::string_view(fallback) == "coupled" ? limiter : fallback;
                        }""")
    before("// Repair infeasible proposals", r"""
                snapshot(initial);
                if (tracing) {
                    for (auto i : failed) {
                        initial[i] = -1;
                    }
                }""")
    before("if (mode >= 11 && mode <=", "snapshot(repaired);")
    before("const auto transitionDuration =", "snapshot(grouped);")
    mark = "\n            }\n\n            result.pieceBoundaries = boundaryStates;"
    assert source.count(mark) == 1
    return source.replace(mark, r"""
                if (tracing) {
                    for (size_t i = 0; i < localPieces.size(); ++i) {
                        const auto &p = localPieces[i];
                        const auto x = proposedBoundaryStates[i], y = proposedBoundaryStates[i+1];
                        const double state[] = {x.velocity*x.velocity, x.acceleration,
                                                y.velocity*y.velocity, y.acceleration};
                        const auto bound = spatial::envelopeTime(p, state, nullptr, 0);
                        const auto weight = spatial::rampWeight(p, baselineBoundaryStates[i].velocity,
                                                              baselineBoundaryStates[i+1].velocity);
                        const double rate = ((x.velocity ? 1/x.velocity : 0) + (y.velocity ? 1/y.velocity : 0))/2;
                        double cruise = 0;
                        for (const auto &seg : transitions[i]) {
                            if (seg.c3 == 0 && seg.c2 == 0 && std::abs(seg.c1-p.maximumVelocity) < 1e-9) {
                                cruise += seg.duration;
                            }
                        }
                        std::printf("piece %zu %zu %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g "
                                    "%.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %s %s\n",
                                    size_t(correctionPass), i, p.length, p.maximumVelocity, p.maximumAcceleration,
                                    p.maximumJerk, x.velocity, x.acceleration, y.velocity, y.acceleration,
                                    initial[i], repaired[i], grouped[i], transitions[i].duration(), cruise,
                                    p.length*rate, bound, weight*rate + (p.length-weight)/p.maximumVelocity,
                                    primary[i], recovery[i]);
                    }
                }""" + mark)


def report(lines, path, duration):
    passes = defaultdict(list)
    for line in lines:
        if line.startswith("piece "):
            _, k, i, *values, primary, recovery = line.split()
            passes[int(k)].append((int(i), *map(float, values), primary, recovery))
    rows = passes[max(passes)]
    assert abs(sum(r[12] for r in rows) - duration) < 1e-6
    assert [r[0] for r in rows] == list(range(len(rows)))
    errors = [0.] * 3
    rejected = Counter()
    failed = Counter()
    with path.open("w", newline="") as f:
        out = csv.writer(f)
        out.writerow(("index length V A J v a w b initial repaired grouped emitted cruise "
                      "coupled envelope weighted primary recovery category repair_delta group_delta fallback_delta "
                      "coupled_error envelope_error weighted_error").split())
        for row in rows:
            initial, repaired, grouped, emitted, cruise = row[9:14]
            primary, recovery = row[17:]
            if primary != "ok":
                rejected[primary] += 1
            assert (primary == "ok") == (recovery == "unused")
            assert (initial < 0) == (recovery not in ("ok", "unused"))
            delta = None if initial < 0 else repaired - initial
            if delta is None:
                category = "failed"
                failed[recovery] += 1
            elif abs(delta) > 1e-9:
                category = "changed"
            else:
                category = "cruise" if cruise else "ramp"
            residuals = [t - emitted for t in row[14:17]]
            for i, error in enumerate(residuals):
                errors[i] += abs(error)
            out.writerow([*row, category, delta, grouped-repaired, emitted-grouped, *residuals])
    print(path.name, "initial rejections", dict(rejected), "unresolved", dict(failed))
    print(path.name, "absolute error in seconds (coupled, envelope, weighted)",
          *(round(x, 4) for x in errors))
