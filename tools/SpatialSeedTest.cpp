#include "SpatialSeed.h"
#include <array>
#include <cstdio>
struct Node {
    std::array<double, 2> tangent, curvature, thirdDerivative;
};
struct Fixture {
    double length = 0.7, maximumAcceleration = 3, maximumJerk = 9;
    bool requiresCoupledCheck = true;
    std::array<Node, 2> stations{Node{{1, 0}, {0, 0.8}, {-0.64, 1.2}},
                                 Node{{0.8, 0.6}, {-0.3, 0.4}, {-0.8, 0.65}}};
};
struct Limits {
    double pathAcceleration = 3, pathJerk = 9;
};
int main() {
    Fixture piece;
    Limits limits;
    double worst = 0;
    for (auto model : {spatial::Model::Scalar, spatial::Model::Coupled}) {
        for (int k = 0; k < 32; ++k) {
            std::array<double, 4> x{0.85 + k * 0.01, 0.12 - 0.01 * k, 0.96 + 0.006 * k, -0.15 + 0.009 * k};
            spatial::Row rows[4]{};
            if (!spatial::spatialPiece(piece, limits, x.data(), rows, model)) {
                return 1;
            }
            for (int i = 0; i < 4; ++i) {
                double plus = 0, minus = 0;
                constexpr double h = 1e-5;
                auto shifted = x;
                shifted[i] += h;
                if (!spatial::spatialPiece(piece, limits, shifted.data(), nullptr, model, &plus)) {
                    return 2;
                }
                shifted[i] = x[i] - h;
                if (!spatial::spatialPiece(piece, limits, shifted.data(), nullptr, model, &minus)) {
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
    // Constant speed with excessive geometric jerk must pass only scalar checks.
    std::array<double, 4> cruise{1, 0, 1, 0};
    limits.pathJerk = 1;
    if (!spatial::spatialPiece(piece, limits, cruise.data(), nullptr, spatial::Model::Scalar) ||
        spatial::spatialPiece(piece, limits, cruise.data(), nullptr, spatial::Model::Coupled)) {
        return 5;
    }
    std::printf("256 gradient checks. Worst absolute error %.3g\n", worst);
}
