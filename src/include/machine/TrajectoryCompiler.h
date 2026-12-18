#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <expected>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "machine/MotionBackend.h"
#include "machine/ArcInterpolation.h"
#include "machine/InfiniteJerkTrajectoryTime.h"
#include "machine/PreparedGeometry.h"

namespace ngc {
    struct TrajectoryLimits;

    namespace trajectory_detail {
        bool withinPositionLimits(const PlanChunk &chunk, const AxisPositionLimits &limits);
    }

    enum class ContinuousBoundaryAccelerationMode : std::uint8_t {
        Zero,
        Optimized,
        Spatial,
    };

    inline std::string_view name(const ContinuousBoundaryAccelerationMode mode) {
        switch (mode) {
            case ContinuousBoundaryAccelerationMode::Zero: return "zero";
            case ContinuousBoundaryAccelerationMode::Optimized: return "optimized";
            case ContinuousBoundaryAccelerationMode::Spatial: return "spatial";
        }

        return "unknown";
    }

    inline std::expected<ContinuousBoundaryAccelerationMode, std::string> parseBoundaryAccelerationMode(std::string_view value) {
        using Mode = ContinuousBoundaryAccelerationMode;
        for (const auto mode : {Mode::Zero, Mode::Optimized, Mode::Spatial}) {
            if (name(mode) == value) {
                return mode;
            }
        }

        return std::unexpected("expected zero, optimized or spatial");
    }

    namespace trajectory_detail {
        inline constexpr double POLYNOMIAL_RATIO_TOLERANCE = 1e-8;
        inline constexpr double VELOCITY_RATIO_TOLERANCE = 1e-7;
        inline constexpr double DYNAMIC_LIMIT_TOLERANCE = 0.01;
        inline constexpr double DYNAMIC_LIMIT_RATIO =
            1.0 + DYNAMIC_LIMIT_TOLERANCE;

        inline bool velocityRatioAccepted(const double ratio) {
            return ratio <= 1.0 + VELOCITY_RATIO_TOLERANCE;
        }

        inline bool dynamicLimitRatioAccepted(const double ratio) {
            return ratio
                <= DYNAMIC_LIMIT_RATIO + POLYNOMIAL_RATIO_TOLERANCE;
        }

        struct ContinuousPacketRange {
            std::size_t firstSpan = 0;
            std::size_t pastLastSpan = 0;
            std::size_t markerCount = 0;
        };

        inline std::expected<std::vector<ContinuousPacketRange>, std::size_t>
        continuousPacketRanges(
                const std::span<const std::size_t> spanMarkerCounts) {
            std::vector<ContinuousPacketRange> result;
            auto first = std::size_t { 0 };
            while (first < spanMarkerCounts.size()) {
                if (spanMarkerCounts[first]
                   > MAX_EXECUTION_MARKERS_PER_CHUNK) {
                    return std::unexpected(first);
                }

                auto markerCount = std::size_t { 0 };
                auto last = first;
                while (last < spanMarkerCounts.size()
                       && last - first < MAX_NORMAL_SPANS_PER_CHUNK) {
                    const auto spanMarkers = spanMarkerCounts[last];
                    if (spanMarkers
                       > MAX_EXECUTION_MARKERS_PER_CHUNK - markerCount) {
                        break;
                    }
                    markerCount += spanMarkers;
                    ++last;
                }

                result.push_back({
                    .firstSpan = first,
                    .pastLastSpan = last,
                    .markerCount = markerCount,
                });
                first = last;
            }

            return result;
        }

        double maximumAxisVelocity(const AxisPolynomialSpan &span,
            const double position_t::*component);
        struct AxisPositionRange {
            double minimum = 0.0;
            double maximum = 0.0;
        };
        AxisPositionRange axisPositionRange(const AxisPolynomialSpan &span,
            const double position_t::*component);
        double maximumAxisAcceleration(const AxisPolynomialSpan &span,
            const double position_t::*component);
        double maximumAxisJerk(const AxisPolynomialSpan &span,
            const double position_t::*component);
        double maximumPathAcceleration(const AxisPolynomialSpan &span);
        double maximumPathJerk(const AxisPolynomialSpan &span);
        double accelerationExcursionRatio(const AxisPolynomialSpan &span,
            double servoPeriod, const TrajectoryLimits &limits);

        inline bool servoAwareJerkAccepted(const double duration,
                const double maximumJerkRatio,
                const double accelerationExcursionRatio,
                const double servoPeriod) {
            return maximumJerkRatio
                    <= DYNAMIC_LIMIT_RATIO
                        + POLYNOMIAL_RATIO_TOLERANCE
                || (duration < servoPeriod
                    && accelerationExcursionRatio
                        <= DYNAMIC_LIMIT_RATIO
                            + POLYNOMIAL_RATIO_TOLERANCE);
        }

        enum class QuinticConstraintCategory : std::uint8_t {
            None,
            Velocity,
            Acceleration,
            Jerk,
        };

        struct QuinticConstraintClassification {
            bool velocityAccepted = false;
            bool accelerationAccepted = false;
            bool pointwiseJerkAccepted = false;
            bool jerkAccepted = false;
            bool subServoJerkAccepted = false;
            bool constraintsVerified = false;
            double maximumFailedCorrectionRatio = 1.0;
            QuinticConstraintCategory correctionCategory =
                QuinticConstraintCategory::None;
        };

        inline QuinticConstraintClassification classifyQuinticConstraints(
                const double duration, const double maximumVelocityRatio,
                const double maximumAccelerationRatio,
                const double maximumJerkRatio,
                const double accelerationExcursionRatio,
                const double servoPeriod) {
            QuinticConstraintClassification result;
            result.velocityAccepted =
                velocityRatioAccepted(maximumVelocityRatio);
            result.accelerationAccepted =
                dynamicLimitRatioAccepted(maximumAccelerationRatio);
            result.pointwiseJerkAccepted =
                dynamicLimitRatioAccepted(maximumJerkRatio);
            result.jerkAccepted = servoAwareJerkAccepted(
                duration, maximumJerkRatio, accelerationExcursionRatio,
                servoPeriod);
            result.subServoJerkAccepted =
                !result.pointwiseJerkAccepted && result.jerkAccepted;
            result.constraintsVerified =
                result.velocityAccepted && result.accelerationAccepted
                && result.jerkAccepted;

            const auto observeFailure = [&](const bool accepted,
                    const double correctionRatio,
                    const QuinticConstraintCategory category) {
                if (!accepted
                   && correctionRatio
                        > result.maximumFailedCorrectionRatio) {
                    result.maximumFailedCorrectionRatio = correctionRatio;
                    result.correctionCategory = category;
                }
            };
            observeFailure(result.velocityAccepted, maximumVelocityRatio,
                QuinticConstraintCategory::Velocity);
            observeFailure(result.accelerationAccepted,
                maximumAccelerationRatio / DYNAMIC_LIMIT_RATIO,
                QuinticConstraintCategory::Acceleration);
            observeFailure(result.jerkAccepted,
                maximumJerkRatio / DYNAMIC_LIMIT_RATIO,
                QuinticConstraintCategory::Jerk);

            return result;
        }

        inline double accelerationControlHullExcursionRatio(
                const std::span<const position_t> controls,
                const double servoPeriod, const double pathJerk,
                const position_t &axisJerk) {
            constexpr std::array components {
                &position_t::x, &position_t::y, &position_t::z,
                &position_t::a, &position_t::b, &position_t::c,
            };
            auto result = 0.0;
            for (std::size_t left = 0; left < controls.size(); ++left) {
                for (std::size_t right = left + 1;
                        right < controls.size(); ++right) {
                    result = std::max(result,
                        (controls[right] - controls[left]).length()
                            / (pathJerk * servoPeriod));
                }
            }
            for (const auto component : components) {
                const auto [minimum, maximum] =
                    std::ranges::minmax(controls, {}, component);
                result = std::max(result,
                    ((maximum.*component) - (minimum.*component))
                        / ((axisJerk.*component) * servoPeriod));
            }

            return result;
        }
    }

    struct ContinuousPlanningEffort {
        unsigned maximumLocalCorrectionPasses = 32;
        // A sub-servo quintic may exceed the continuous pointwise jerk limit
        // only when its complete acceleration-control hull fits within one
        // configured servo-period jerk budget. MachineSessionManager replaces this
        // default with typed machine configuration.
        double quinticServoPeriod = 0.001;
        ContinuousBoundaryAccelerationMode boundaryAccelerationMode =
            ContinuousBoundaryAccelerationMode::Optimized;
        unsigned diagnosticGeometryDivisions = 0;
    };

    struct TimingGeometryStation {
        position_t tangent;
        position_t curvature;
        position_t thirdDerivative;
    };

    struct ContinuousPieceTimingDiagnostic {
        std::size_t input = 0;
        PreparedPieceId preparedPiece = 0;
        PreparedPieceKind preparedKind = PreparedPieceKind::RetainedLineSection;
        std::size_t knotInterval = std::numeric_limits<std::size_t>::max();
        double length = 0.0;
        double curveFrom = 0.0;
        double curveTo = 0.0;
        bool linear = false;
        position_t startPosition{};
        position_t endPosition{};
        double programmedVelocityLimit = 0.0;
        double staticVelocityLimit = std::numeric_limits<double>::infinity();
        double velocityLimit = 0.0;
        double accelerationLimit = 0.0;
        double jerkLimit = 0.0;
        double entryVelocity = 0.0;
        double entryAcceleration = 0.0;
        double exitVelocity = 0.0;
        double exitAcceleration = 0.0;
        double duration = 0.0;
    };

    // NRT-only cost evidence for exact-stop calls into PathTempo's scalar
    // transition solver.
    struct TimeLawCallDiagnostics {
        std::size_t calls = 0;
        std::size_t successes = 0;
        std::size_t failures = 0;
        std::size_t solverCalls = 0;
        std::size_t cacheHits = 0;
        std::size_t cacheSuccessfulHits = 0;
        std::size_t cacheFailureHits = 0;
        std::size_t cacheMisses = 0;
        std::size_t cacheCollisions = 0;
        std::size_t cacheMaterializations = 0;
        std::size_t correctionPassCalls = 0;
        double seconds = 0.0;

        TimeLawCallDiagnostics &operator+=(const TimeLawCallDiagnostics &other) {
            calls+=other.calls;
            successes+=other.successes;
            failures+=other.failures;
            solverCalls+=other.solverCalls;
            cacheHits+=other.cacheHits;
            cacheSuccessfulHits+=other.cacheSuccessfulHits;
            cacheFailureHits+=other.cacheFailureHits;
            cacheMisses+=other.cacheMisses;
            cacheCollisions+=other.cacheCollisions;
            cacheMaterializations+=other.cacheMaterializations;
            correctionPassCalls+=other.correctionPassCalls;
            seconds+=other.seconds;
            return *this;
        }
    };

    // NRT-only evidence for the cached one-sided coupled endpoint checks that
    // run before local Ruckig transition solves.
    struct EndpointFeasibilityDiagnostics {
        std::size_t cachedGeometryEndpoints = 0;
        std::size_t candidateChecks = 0;
        std::size_t accelerationRejections = 0;
        std::size_t jerkRejections = 0;

        EndpointFeasibilityDiagnostics &operator+=(const EndpointFeasibilityDiagnostics &other) {
            cachedGeometryEndpoints+=other.cachedGeometryEndpoints;
            candidateChecks+=other.candidateChecks;
            accelerationRejections+=other.accelerationRejections;
            jerkRejections+=other.jerkRejections;
            return *this;
        }
    };

    // NRT-only pass-to-pass evidence for deciding whether exact-constraint
    // correction can safely reuse an unchanged prefix or suffix. Every record
    // compares one correction replan with the complete preceding pass using
    // bit-exact scalar station states and scalar TimeLaw phase boundaries.
    struct CorrectionPassLocalityDiagnostic {
        unsigned pass = 0;
        std::size_t pieceCount = 0;
        std::size_t correctedPieces = 0;
        std::size_t firstCorrectedPiece = 0;
        std::size_t lastCorrectedPiece = 0;
        std::size_t changedStations = 0;
        std::size_t firstChangedStation = 0;
        std::size_t lastChangedStation = 0;
        std::size_t changedPieceTimings = 0;
        std::size_t changedUncorrectedPieceTimings = 0;
        std::size_t changedPieceTimingRuns = 0;
        std::size_t maximumChangedPieceTimingRun = 0;
        std::size_t firstChangedPieceTiming = 0;
        std::size_t lastChangedPieceTiming = 0;
        std::size_t bitExactReusablePieceTimings = 0;
        std::size_t bitExactReusablePieceTimingRuns = 0;
        std::size_t maximumBitExactReusablePieceTimingRun = 0;
        std::size_t bitExactReusablePrefixPieces = 0;
        std::size_t bitExactReusableSuffixPieces = 0;
        std::size_t leftPropagationPieces = 0;
        std::size_t rightPropagationPieces = 0;
        std::size_t maximumPropagationFromCorrectedPiece = 0;
        double maximumVelocityChange = 0.0;
        double maximumAccelerationChange = 0.0;
        double maximumDurationChange = 0.0;
    };

    struct ContinuousCompilationTiming {
        std::size_t calls = 0;
        std::size_t callbacks = 0;
        double totalSeconds = 0.0;
        double pathTempoSeconds = 0.0;
        double materializationSeconds = 0.0;
        double stopTailSeconds = 0.0;
        double positionCheckSeconds = 0.0;

        ContinuousCompilationTiming &operator+=(const ContinuousCompilationTiming &other) {
            calls += other.calls;
            callbacks += other.callbacks;
            totalSeconds += other.totalSeconds;
            pathTempoSeconds += other.pathTempoSeconds;
            materializationSeconds += other.materializationSeconds;
            stopTailSeconds += other.stopTailSeconds;
            positionCheckSeconds += other.positionCheckSeconds;
            return *this;
        }
    };

    struct TimeLawDiagnostics {
        ContinuousCompilationTiming compilation;
        ContinuousCompilationTiming spatialAccepted;
        ContinuousCompilationTiming spatialFixed;
        TimeLawCallDiagnostics exactStop;
        TimeLawCallDiagnostics continuousSeed;
        EndpointFeasibilityDiagnostics endpointFeasibility;
        std::vector<CorrectionPassLocalityDiagnostic> correctionPassLocality;

        void addTotals(const TimeLawDiagnostics &other) {
            compilation += other.compilation;
            spatialAccepted += other.spatialAccepted;
            spatialFixed += other.spatialFixed;
            exactStop+=other.exactStop;
            continuousSeed+=other.continuousSeed;
            endpointFeasibility+=other.endpointFeasibility;
        }

        TimeLawDiagnostics &operator+=(const TimeLawDiagnostics &other) {
            addTotals(other);
            correctionPassLocality.insert(correctionPassLocality.end(),
                other.correctionPassLocality.begin(),other.correctionPassLocality.end());
            return *this;
        }
    };

    inline TimeLawCallDiagnostics totalTimeLawCalls(const TimeLawDiagnostics &diagnostics) {
        auto total=diagnostics.exactStop;
        total+=diagnostics.continuousSeed;
        return total;
    }

    struct TimedCommandActivation {
        std::size_t input = 0;
        SpanId span = 0;
        std::size_t chunk = 0;
        ExecutionMarkerId marker = 0;
        double parameter = 0.0;
    };

    enum class ContinuousPolynomialConstraintKind : std::uint8_t {
        PathVelocity,
        PathAcceleration,
        PathJerk,
        AxisVelocity,
        AxisAcceleration,
        AxisJerk,
    };

    inline std::string_view name(const ContinuousPolynomialConstraintKind kind) {
        switch (kind) {
            case ContinuousPolynomialConstraintKind::PathVelocity: return "path_velocity";
            case ContinuousPolynomialConstraintKind::PathAcceleration: return "path_acceleration";
            case ContinuousPolynomialConstraintKind::PathJerk: return "path_jerk";
            case ContinuousPolynomialConstraintKind::AxisVelocity: return "axis_velocity";
            case ContinuousPolynomialConstraintKind::AxisAcceleration: return "axis_acceleration";
            case ContinuousPolynomialConstraintKind::AxisJerk: return "axis_jerk";
        }

        return "unknown";
    }

    inline constexpr std::size_t CONTINUOUS_POLYNOMIAL_SEVERITY_BIN_COUNT = 9;

    struct ContinuousQuinticMaterializationDiagnostics {
        struct ShadowSpan {
            std::size_t timingPiece = 0;
            PreparedPieceId preparedPiece = 0;
            PreparedPieceKind preparedKind = PreparedPieceKind::RetainedLineSection;
            std::size_t knotInterval = std::numeric_limits<std::size_t>::max();
            std::size_t firstSourceInput = 0;
            std::size_t lastSourceInput = 0;
            std::size_t sourceInputCount = 0;
            unsigned degree = 0;
            double globalTimeFrom = 0.0;
            double pieceTimeFrom = 0.0;
            double pieceTimeTo = 0.0;
            double localDistanceFrom = 0.0;
            double localDistanceTo = 0.0;
            double duration = 0.0;
            double inverseDuration = 0.0;
            position_t origin{};
            // Local normalized-power coefficients. Coefficient zero is zero
            // because origin is stored separately.
            std::array<position_t, 6> coefficients{};
            MotionState start{};
            MotionState end{};
            double pointwiseConstraintRatio = 0.0;
            double acceptanceRatio = 0.0;
            double accelerationExcursionRatio = 0.0;
            bool subServoJerkAccepted = false;
        };

        struct ShadowActivation {
            std::size_t input = 0;
            std::size_t span = 0;
            double globalTime = 0.0;
            double localDistance = 0.0;
            double parameter = 0.0;
        };

        struct CorrectionPass {
            unsigned callbackPass = 0;
            std::size_t failedIntervals = 0;
            std::size_t correctedPieces = 0;
            std::size_t candidateEvaluations = 0;
            std::size_t geometryProofs = 0;
            double maximumFailedRatio = 0.0;
            double maximumRequiredTimeScale = 1.0;
            double seconds = 0.0;
        };

        struct FailureSample {
            double parameter = 0.0;
            double time = 0.0;
            double localDistance = 0.0;
            position_t quinticPosition{};
            position_t preparedPosition{};
        };

        struct Failure {
            std::size_t timingPiece = 0;
            PreparedPieceId preparedPiece = 0;
            PreparedPieceKind preparedKind = PreparedPieceKind::RetainedLineSection;
            std::size_t knotInterval = std::numeric_limits<std::size_t>::max();
            std::size_t firstSourceInput = 0;
            std::size_t lastSourceInput = 0;
            std::size_t sourceInputCount = 0;
            double pieceCurveFrom = 0.0;
            double pieceCurveTo = 0.0;
            double intervalFrom = 0.0;
            double intervalTo = 0.0;
            double localDistanceFrom = 0.0;
            double localDistanceTo = 0.0;
            double duration = 0.0;
            double certifiedRatio = 0.0;
            double sampledRatio = 0.0;
            double maximumJerkParameter = 0.0;
            double maximumJerkTime = 0.0;
            double maximumJerkPieceTime = 0.0;
            double maximumJerkRatio = 0.0;
            position_t maximumJerk{};
            double originalDistance = 0.0;
            double originalVelocity = 0.0;
            double originalAcceleration = 0.0;
            double originalScalarJerk = 0.0;
            double originalJerkRatio = 0.0;
            position_t originalJerk{};
            ContinuousPolynomialConstraintKind constraint =
                ContinuousPolynomialConstraintKind::PathAcceleration;
            std::size_t axis = std::numeric_limits<std::size_t>::max();
            std::array<position_t, 6> bezierControls{};
            std::array<position_t, 6> normalizedPowerCoefficients{};
            std::vector<FailureSample> samples;
        };

        bool ran = false;
        std::array<std::size_t, CONTINUOUS_POLYNOMIAL_SEVERITY_BIN_COUNT>
            initialWorstRatioHistogram{};
        std::size_t initialSpans = 0;
        std::size_t initialViolatingSpans = 0;
        std::size_t finalQuinticSpans = 0;
        std::size_t candidateEvaluations = 0;
        std::size_t absorbedScalarPhaseBoundaries = 0;
        std::size_t unresolvedPieces = 0;
        std::size_t beginningBoundaryFailures = 0;
        std::size_t endingBoundaryFailures = 0;
        std::size_t interiorFailures = 0;
        std::size_t wholePieceFailures = 0;
        std::size_t failedGeometryChecks = 0;
        std::size_t failedProgressChecks = 0;
        std::size_t failedConstraintChecks = 0;
        std::array<std::size_t, 6> failedConstraintKinds{};
        std::size_t failedNonzeroBoundaryAccelerations = 0;
        std::size_t subServoJerkAcceptedSpans = 0;
        std::size_t maximumShadowSpansPerServoPeriod = 0;
        std::size_t forwardProgressFailures = 0;
        std::size_t maximumScalarPhasesPerQuintic = 0;
        std::size_t subdivisions = 0;
        std::size_t quinticSplits = 0;
        std::size_t geometryRefinements = 0;
        std::size_t constraintRefinements = 0;
        std::size_t geometryProofs = 0;
        std::size_t constraintBoundNodes = 0;
        std::size_t failedIntervals = 0;
        std::size_t numericallyUnrefinableIntervals = 0;
        bool resourceExhausted = false;
        unsigned maximumDepth = 0;
        double maximumInitialRatio = 1.0;
        double maximumAcceptedRatio = 0.0;
        double maximumAcceptedPointwiseRatio = 0.0;
        double worstInitialDuration = 0.0;
        double firstFailureDuration = 0.0;
        double firstFailureFrom = 0.0;
        double firstFailureTo = 0.0;
        double firstFailureCertifiedRatio = 0.0;
        double firstFailureSampledRatio = 0.0;
        double firstFailureStartAcceleration = 0.0;
        double firstFailureEndAcceleration = 0.0;
        double firstFailureStartRampDuration = 0.0;
        double firstFailureEndRampDuration = 0.0;
        double maximumFailedCertifiedRatio = 0.0;
        double maximumFailedSampledRatio = 0.0;
        double maximumSubServoAccelerationExcursionRatio = 0.0;
        double shadowDuration = 0.0;
        double maximumShadowTimeError = 0.0;
        double maximumShadowPositionError = 0.0;
        double maximumShadowVelocityError = 0.0;
        double maximumShadowAccelerationError = 0.0;
        double maximumShadowDistanceError = 0.0;
        std::uint64_t shadowFingerprint = 0;
        bool shadowSequenceVerified = false;
        std::size_t firstFailureTimingPiece = 0;
        PreparedPieceId firstFailurePreparedPiece = 0;
        std::size_t worstInitialTimingPiece = 0;
        PreparedPieceId worstInitialPreparedPiece = 0;
        std::size_t worstInitialInput = 0;
        ContinuousPolynomialConstraintKind worstInitialConstraint =
            ContinuousPolynomialConstraintKind::PathAcceleration;
        std::size_t worstInitialAxis = std::numeric_limits<std::size_t>::max();
        std::vector<Failure> failures;
        std::vector<CorrectionPass> correctionPasses;
        std::vector<ShadowSpan> shadowSpans;
        std::vector<ShadowActivation> shadowActivations;
        double seconds = 0.0;
    };

    // NRT-only evidence for PathTempo materialization callback work.
    struct ContinuousMaterializationDiagnostics {
        std::size_t callbackPasses = 0;
        std::size_t candidatePieces = 0;
        ContinuousQuinticMaterializationDiagnostics quintic;
        double candidateConversionSeconds = 0.0;
        double correctionCollectionSeconds = 0.0;
    };

    // Final PathTempo pass of each published continuous plan. Probes and
    // superseded materialization candidates are excluded from the totals.
    struct SpatialPlanningDiagnostics {
        std::size_t accepted = 0;
        std::size_t baselineRetained = 0;
        std::size_t fixedEndpoints = 0;
        std::size_t proposalFailed = 0;
        std::size_t iterations = 0;
        std::size_t repairRounds = 0;
        std::size_t groupedFloors = 0;

        SpatialPlanningDiagnostics &operator+=(const SpatialPlanningDiagnostics &other) {
            accepted += other.accepted;
            baselineRetained += other.baselineRetained;
            fixedEndpoints += other.fixedEndpoints;
            proposalFailed += other.proposalFailed;
            iterations += other.iterations;
            repairRounds += other.repairRounds;
            groupedFloors += other.groupedFloors;
            return *this;
        }
    };

    struct ContinuousTrajectoryPlan {
        std::vector<PlanChunk> chunks;
        // Ordered by chunk and then prepared-command input. Geometry supplies
        // curve-distance stations; continuous emission resolves their timed
        // execution ownership before the plan reaches TrajectoryPlanner.
        std::vector<TimedCommandActivation> activations;
        std::vector<PreparedCommandId> completesThrough;
        std::size_t executionMarkers = 0;
        std::size_t interiorExecutionMarkers = 0;
        std::size_t maximumExecutionMarkersPerChunk = 0;
        // NRT-only development evidence; never crosses MotionBackend.
        std::vector<ContinuousPieceTimingDiagnostic> pieceTiming;
        std::vector<TimingGeometryStation> timingGeometry;
        struct TimingPhase {
            std::size_t piece;
            double duration, velocity, acceleration, jerk;
        };
        std::vector<TimingPhase> timingPhases;
        std::string correctionHistory;
        std::size_t geometryVerificationAttempts = 0;
        std::size_t geometryVerificationHighWater = 0;
        unsigned correctionPasses = 0;
        ContinuousMaterializationDiagnostics materialization;
        SpatialPlanningDiagnostics spatial;
        TimeLawDiagnostics timeLaw;
    };

    struct TrajectoryLimits {
        static position_t unlimitedAxes() {
            constexpr auto infinity = std::numeric_limits<double>::infinity();
            return { infinity, infinity, infinity, infinity, infinity, infinity };
        }

        // Aggregate path limits remain additional caps. Axis limits are the
        // final authority for every emitted axis polynomial.
        double pathAcceleration = 10.0;
        double rapidSpeed = 100.0; // Machine units per minute.
        double arcChordTolerance = 0.0001;
        double pathJerk = 100.0;
        position_t axisVelocity = unlimitedAxes();       // Machine units per second.
        position_t axisAcceleration = unlimitedAxes();   // Machine units per second squared.
        position_t axisJerk = unlimitedAxes();           // Machine units per second cubed.
        AxisPositionLimits axisPosition;
        // Predicted duration used to select geometry for a rolling stop proof.
        double lookaheadDuration = 2.0;
    };

    struct PhysicalIds {
        EpochId epoch = 1;
        ChunkId chunk = 1;
        SpanId span = 1;
        ExecutionMarkerId marker = 1;

        bool fits(std::size_t chunks, std::size_t spans, std::size_t markers) const {
            return chunks <= std::numeric_limits<ChunkId>::max() - chunk
                && spans <= std::numeric_limits<SpanId>::max() - span
                && markers <= std::numeric_limits<ExecutionMarkerId>::max() - marker;
        }
    };

    class TrajectoryCompiler {
        TrajectoryLimits m_limits;
        ContinuousPlanningEffort m_continuousPlanningEffort;
        PhysicalIds m_ids;
        friend class WindowPlanningCoordinator;
        friend class TrajectoryPlanner;
        double rollingLineSpeed(const PreparedPathPiece &neighbor, double distance, double limit) const;
        struct Cancelled { };
        const std::atomic<bool> *m_cancel = nullptr;
        const std::function<void()> *m_timingCheckpoint = nullptr;

        void checkCancellation() const {
            if (m_cancel && m_cancel->load(std::memory_order_relaxed)) {
                throw Cancelled{};
            }
        }

        BranchSequence m_previousBranch = 0;
        position_t m_position{};
        std::function<void()> m_progressCallback;
        TimeLawDiagnostics m_lastTimeLawDiagnostics;

    public:
        explicit TrajectoryCompiler(TrajectoryLimits limits = {});

        void reset(EpochId epoch, const position_t &position = {});
        const TrajectoryLimits &limits() const { return m_limits; }
        void setLimits(const TrajectoryLimits &limits) { m_limits = limits; }
        void setContinuousPlanningEffort(const ContinuousPlanningEffort &effort) {
            m_continuousPlanningEffort=effort;
        }
        const ContinuousPlanningEffort &continuousPlanningEffort() const {
            return m_continuousPlanningEffort;
        }
        void setProgressCallback(std::function<void()> callback) {
            m_progressCallback=std::move(callback);
        }
        const std::function<void()> &progressCallback() const { return m_progressCallback; }
        const TimeLawDiagnostics &lastTimeLawDiagnostics() const {
            return m_lastTimeLawDiagnostics;
        }
        void reportProgress() const {
            checkCancellation();
            if(m_progressCallback) m_progressCallback();
        }
        // Reserve identifiers for a verified stop compiled in a fresh local
        // namespace. Keep the normal exit pose and predecessor for the next cut.
        [[nodiscard]] bool assignAlternativeIds(ContinuousTrajectoryPlan &stop);

        struct RouteIds {
            EpochId epoch;
            BranchSequence predecessor;
            ChunkId chunk;
            SpanId span;
            ExecutionMarkerId marker;
        };

        RouteIds nextRouteIds() const {
            return {m_ids.epoch, m_previousBranch, m_ids.chunk, m_ids.span, m_ids.marker};
        }

        // Selecting an earlier route never restores a previous ID namespace.
        void selectBoundary(const position_t &position, BranchSequence predecessor) {
            m_position = position;
            m_previousBranch = predecessor;
        }

        const position_t &plannedPosition() const { return m_position; }
        void reconcileHeldPosition(const position_t &position) { m_position = position; }

        std::expected<PlanChunk, std::string> compile(
            const MachineCommand &command,
            const PreparedPathPiece *preparedPiece = nullptr);
        // Prepared geometry is immutable and may be constructed by a different
        // NRT thread. Timing consumes its command metadata here while keeping
        // all dynamic limits, time laws, proof, packetization, and stop-tail
        // generation on the planning owner.
        std::expected<std::unique_ptr<ContinuousTrajectoryPlan>, std::string> compileContinuous(
            const PreparedContinuousGeometry &geometry, double blendScale,
            std::optional<MotionState> startState = std::nullopt,
            std::optional<MotionState> endState = std::nullopt,
            InfiniteJerkTrajectoryTimeResult *infiniteJerkTime = nullptr);
        std::expected<TriggeredMove, std::string> compileTriggeredMove(
            const ProbeMove &command, DigitalInputId input = 0,
            InputCondition condition = InputCondition::Active);
    };
}
