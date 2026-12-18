#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <expected>
#include <format>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <string>
#include <type_traits>
#include <tuple>
#include <utility>
#include <unordered_set>
#include <vector>

#include "machine/PlanningWindowBackend.h"
#include "machine/TrajectoryCompiler.h"
#include "machine/ArcInterpolation.h"
#include "machine/PreparedGeometry.h"
#include "evaluator/InterpreterSession.h"

namespace ngc {
    // Compatibility input retained for the current command-window planner.
    // PreparedCommandRecord is the transport representation; conversion into
    // this value is deliberately owned by the planning side.
    struct TrajectoryPlannerInput {
        MachineCommand command;
        TrajectoryPlanningMetadata metadata;
        TrajectoryCommandPresentation presentation;
        bool presentationActivation = true;
        double continuousScaleOverride = 0.0;
        std::optional<PreparedPathPiece> preparedPiece;
        PreparedCommandId commandId = 0;

        TrajectoryPlannerInput(MachineCommand commandValue,
                               TrajectoryPlanningMetadata metadataValue = {},
                               TrajectoryCommandPresentation presentationValue = {},
                               const bool presentationActivationValue = true,
                               const double continuousScaleOverrideValue = 0.0,
                               std::optional<PreparedPathPiece> preparedPieceValue = std::nullopt)
            : command(std::move(commandValue)), metadata(std::move(metadataValue)),
              presentation(std::move(presentationValue)),
              presentationActivation(presentationActivationValue),
              continuousScaleOverride(continuousScaleOverrideValue),
              preparedPiece(std::move(preparedPieceValue)) { }
    };

    using SingleCommandDiagnostic = std::function<void(const TrajectoryPlannerInput &, double)>;

    struct WindowRouteDiagnostics {
        ContinuousCompilationTiming compilation;
        SpatialPlanningDiagnostics spatial;
        std::uint64_t correctionPasses = 0;

        WindowRouteDiagnostics &operator+=(const WindowRouteDiagnostics &other) {
            compilation += other.compilation;
            spatial += other.spatial;
            correctionPasses += other.correctionPasses;

            return *this;
        }
    };

    // The geometry from B to S and the remainder from S together describe
    // the moving cursor at B. Both partitions own their activation records.
    struct OnPathStop {
        std::vector<PlanChunk> chunks;
        std::vector<TimedCommandActivation> activations;
        std::vector<PreparedCommandId> completesThrough;
        PreparedContinuousGeometry geometry;
        PreparedContinuousGeometry remainder;
        MotionState rest;
        WindowRouteDiagnostics diagnostics;
    };

    using WindowId = std::uint64_t;

    struct ContinuousWindow {
        EpochId epoch;
        WindowId id;
        // Absent at an initial entry. Only moving continuations are built here.
        std::optional<WindowId> predecessor;
        ContinuousChainId chain;
        GeometrySequence throughSlice;
        bool chainEnded;
        MotionState entry;
        MotionState normalExit;
        std::optional<OnPathStop> alternative;
        WindowRouteDiagnostics diagnostics;
    };

    struct PlannedExecution {
        std::shared_ptr<const ContinuousTrajectoryPlan> diagnostic;
        MachineCommand command;
        TrajectoryPlanningMetadata metadata;
        std::vector<ExecutionItem> items;
        std::vector<TrajectoryPlannerInput> inputs;
        std::vector<TimedCommandActivation> activations;

        // One entry per normal item. Zero means no command ends here.
        // The alternative owns its own completion sequence.
        std::optional<ContinuousWindow> window;
        std::vector<PreparedCommandId> completesThrough;

        bool hasItemCoverage() const {
            return completesThrough.size() == items.size();
        }

        PlannedExecution(TrajectoryPlannerInput &&input, ExecutionItem &&item, SpanId span, ExecutionMarkerId marker)
            : command(input.command), metadata(input.metadata), completesThrough{input.commandId} {
            items.push_back(std::move(item));
            inputs.push_back(std::move(input));
            if (inputs.front().presentationActivation) {
                activations.push_back({.input = 0, .span = span, .chunk = 0, .marker = marker, .parameter = 0.0});
            }
        }

        PlannedExecution(MachineCommand commandValue, TrajectoryPlanningMetadata metadataValue,
                         std::vector<ExecutionItem> itemValues, std::vector<TrajectoryPlannerInput> inputValues,
                         std::vector<TimedCommandActivation> activationValues, std::vector<PreparedCommandId> coverage)
            : command(std::move(commandValue)), metadata(std::move(metadataValue)),
              items(std::move(itemValues)), inputs(std::move(inputValues)),
              activations(std::move(activationValues)), completesThrough(std::move(coverage)) { }
    };

    // NRT observations for a program epoch. No plan or presentation ownership.
    struct WindowExecutionDiagnostics {
        EpochId epoch = 0;
        ContinuousChainId chain = 0;
        WindowId selected = 0;
        WindowId candidate = 0;
        WindowPhase phase = WindowPhase::None;
        std::optional<EpochResult> fence;
        bool operatorHold = false;
        bool protecting = false;
        bool restartPending = false;
        // Latest matched snapshot, in reference seconds. The independent
        // tail, alternative and successor describe mutually exclusive paths.
        ChunkId sampledChunk = 0;
        double remainingNormal = 0;
        double remainingAlternative = 0;
        double readySuccessor = 0;
        double independentTail = 0;
        std::uint64_t capacityRejections = 0;
        std::uint64_t capacityRetries = 0;

        std::uint64_t solves = 0;
        std::uint64_t recoverySolves = 0;
        std::uint64_t verifiedCandidates = 0;
        std::uint64_t unsuccessfulSearches = 0;
        std::uint64_t obsoleteCandidates = 0;
        std::uint64_t obsoleteFailures = 0;
        double solveSeconds = 0;
        double maximumSolveSeconds = 0;

        std::uint64_t reservations = 0;
        std::uint64_t commits = 0;
        std::uint64_t admissions = 0;
        std::uint64_t activations = 0;
        std::uint64_t cancellations = 0;
        std::uint64_t rejections = 0;
        std::uint64_t revocations = 0;
        std::uint64_t successors = 0;
        std::uint64_t alternatives = 0;
        std::uint64_t terminalRests = 0;
        std::uint64_t supplyRests = 0;
        std::uint64_t restartCommits = 0;
        std::uint64_t restartActivations = 0;
        std::uint64_t exhaustedClosures = 0;

        WindowRouteDiagnostics enteredNormal;
        WindowRouteDiagnostics enteredAlternative;
        std::uint64_t enteredChunks = 0;
        std::uint64_t completedChunks = 0;
        std::uint64_t markers = 0;
        std::uint64_t normalSpans = 0;
        std::uint64_t alternativeSpans = 0;
        double normalSeconds = 0;
        double alternativeSeconds = 0;

        std::uint64_t staleFailures = 0;
        std::uint64_t latchedFailures = 0;
        std::uint64_t failedRests = 0;
        std::uint64_t interruptedFailures = 0;
        std::size_t peakBytes = 0;
        std::size_t peakTimingPieces = 0;
        std::size_t peakCommands = 0;
        std::size_t peakMessages = 0;
        std::size_t peakTickets = 0;
        std::size_t liveTickets = 0;
    };

    struct TrajectoryPlanningDiagnostics {
        WindowExecutionDiagnostics windows;
        std::uint64_t commandsPlanned = 0;
        std::uint64_t planChunks = 0;
        std::uint64_t continuousModeInputs = 0;
        std::uint64_t continuousExactStops = 0;
        std::uint64_t blendedWindows = 0;
        std::uint64_t blendedCommands = 0;
        std::size_t maximumWindowCommands = 0;
        std::uint32_t maximumNormalSpans = 0;
        std::uint32_t maximumStopSpans = 0;
        double plannedDuration = 0.0;
        double lastPlanningSeconds = 0.0;
        double maximumPlanningSeconds = 0.0;
        double totalPlanningSeconds = 0.0;
        SpatialPlanningDiagnostics spatial;
        std::uint64_t continuousHorizons = 0;
        double firstContinuousHorizonSeconds = 0.0;
        double lastContinuousHorizonSeconds = 0.0;
        double minimumContinuousHorizonSeconds = 0.0;
        double maximumContinuousHorizonSeconds = 0.0;
        double totalContinuousHorizonSeconds = 0.0;
        std::uint64_t rollingBoundaryCandidates = 0;
        std::uint64_t rollingPrefixCacheHits = 0;
        std::uint64_t rollingSuffixProbeFailures = 0;
        std::uint64_t rollingPrefixProbeFailures = 0;
        std::size_t maximumRollingSuffixProbePieces = 0;
        double rollingSearchSeconds = 0.0;
        // All attempted scalar Ruckig solves, including failed rolling probes.
        TimeLawDiagnostics timeLaw;
        TimeLawDiagnostics publishedTimeLaw;
        ContinuousCompilationTiming failedRollingProbes;
        TimeLawDiagnostics rollingPrefixProbeTimeLaw;
        TimeLawDiagnostics rollingSuffixProbeTimeLaw;
    };

    struct PacketVerificationPolicy {
        TrajectoryLimits limits;
        double servoPeriod;
    };

    // NRT-only compatible command horizon. RT capacity is imposed later while
    // the verified polynomial stream is packetized into PlanChunk values; it is
    // deliberately not expressed as an arbitrary G-code command count.
    class TrajectoryPlanner {
    private:
        TrajectoryCompiler m_compiler;
        std::size_t m_rollingTarget;
        std::size_t m_windowTimingPieces = 0;
        std::deque<TrajectoryPlannerInput> m_window;
        std::optional<PreparedContinuousGeometry> m_preparedWindow;
        std::optional<ContinuousChainId> m_preparedChain;
        bool m_preparedChainEnded = false;
        GeometrySequence m_lastPreparedSlice = 0;
        WindowId m_nextWindow = 1;
        std::optional<WindowId> m_movingPredecessor;
        // Keep the emitted seam separate from the analytic PVA used by the solver.
        std::optional<MotionState> m_emittedExit;
        TrajectoryPlanningDiagnostics m_diagnostics;

        void accumulate(TimeLawDiagnostics &total, const TimeLawDiagnostics &attempt) {
            if (m_diagnostics.windows.epoch) {
                // Repeated speculation cannot retain every correction pass.
                total.addTotals(attempt);
            } else {
                total += attempt;
            }
        }

        MotionState m_continuousBoundary{};
        std::optional<double> m_lastRollingVelocityFraction;
        std::string m_planningActivity;
        std::string m_lastContinuousPlanSummary;
        std::string m_lastContinuousCorrectionHistory;
        std::string m_lastPreparedEnqueueError;
        std::string m_lastRollingFailure;

        // Within one append-only window the cut fixes the immutable prefix and
        // unit PVA. Exact speed completes the boundary, even at repeated XYZ.
        struct FailedPrefix {
            std::size_t piece;
            double distance;
            double velocity;

            bool operator==(const FailedPrefix &) const = default;
        };
        std::vector<FailedPrefix> m_failedPrefixes;

        std::chrono::steady_clock::time_point m_planningActivityStarted{};
        std::function<void(const ContinuousTrajectoryPlan &,
            std::span<const TrajectoryPlannerInput>)> m_continuousDiagnosticCallback;
        SingleCommandDiagnostic m_singleDiagnostic;

        static constexpr std::array AXIS_COMPONENTS {
            &position_t::x, &position_t::y, &position_t::z,
            &position_t::a, &position_t::b, &position_t::c,
        };

        static position_t scalePosition(const position_t &value, const double amount) {
            return { value.x*amount, value.y*amount, value.z*amount,
                     value.a*amount, value.b*amount, value.c*amount };
        }

        static std::string formatPosition(const position_t &value) {
            return std::format("[X={} Y={} Z={} A={} B={} C={}]",
                value.x,value.y,value.z,value.a,value.b,value.c);
        }

        static std::string inputLocation(const TrajectoryPlannerInput &input) {
            if(input.presentation.activeBlocks.empty()) return "<no active source block>";
            const auto &block=input.presentation.activeBlocks.back();
            return std::format("{}:{} block {} '{}'",block.source,block.line,block.id,block.text);
        }

        static std::string inputLocation(const PreparedCommandRecord &record) {
            if(record.presentation.activeBlocks.empty()) return "<no active source block>";
            const auto &block=record.presentation.activeBlocks.back();
            return std::format("{}:{} block {} '{}'",block.source,block.line,block.id,block.text);
        }

        std::string continuousWindowContext() const {
            if(m_preparedWindow) {
                if(m_preparedWindow->commands.empty()) return std::format(
                    "prepared G64 window commands=0 pieces={}",
                    m_preparedWindow->pieces.size());
                const auto &first=m_preparedWindow->commands.front();
                const auto &last=m_preparedWindow->commands.back();
                const auto beginning=preparedBoundary(
                    m_preparedWindow->pieces.front(),0.0);
                const auto ending=preparedBoundary(m_preparedWindow->pieces.back(),
                    m_preparedWindow->pieces.back().length());
                return std::format(
                    "prepared G64 window commands={} pieces={} P={} first={} last={} start={} end={}",
                    m_preparedWindow->commands.size(),m_preparedWindow->pieces.size(),
                    first.metadata.pathTolerance
                        ?std::format("{}",*first.metadata.pathTolerance):std::string("<default>"),
                    inputLocation(first),inputLocation(last),
                    formatPosition(beginning.position),formatPosition(ending.position));
            }
            if(m_window.empty()) return "empty G64 window";
            const auto start=motionStart(m_window.front().command);
            const auto end=motionEnd(m_window.back().command);
            return std::format(
                "G64 window commands={} P={} first={} last={} start={} end={}",
                m_window.size(),m_window.front().metadata.pathTolerance
                    ? std::format("{}",*m_window.front().metadata.pathTolerance) : std::string("<default>"),
                inputLocation(m_window.front()),inputLocation(m_window.back()),
                start?formatPosition(*start):std::string("<none>"),
                end?formatPosition(*end):std::string("<none>"));
        }

        static bool samePosition(const position_t &left,const position_t &right) {
            return (left-right).length()<=1e-12;
        }

        static double positionDot(const position_t &left,const position_t &right) {
            return left.x*right.x+left.y*right.y+left.z*right.z
                +left.a*right.a+left.b*right.b+left.c*right.c;
        }

        static PreparedGeometryBoundary preparedBoundary(
                const PreparedPathPiece &piece,const double localDistance) {
            CurveEvaluationWorkspace workspace;
            const auto distance=piece.curveFrom
                +std::clamp(localDistance,0.0,piece.length());
            return {
                positionAtDistance(*piece.curve,distance,workspace),
                tangentAtDistance(*piece.curve,distance,workspace),
                curvatureAtDistance(*piece.curve,distance,workspace),
                curvatureDerivativeAtDistance(*piece.curve,distance,workspace),
            };
        }

        static void resamplePreparedPiece(PreparedPathPiece &piece) {
            CurveEvaluationWorkspace workspace;
            piece.geometricSamples.clear();
            piece.geometricSamples.reserve(2);
            for(unsigned index=0;index<=1;++index) {
                const auto local=piece.length()*index;
                const auto distance=piece.curveFrom+local;
                const auto tangent=tangentAtDistance(*piece.curve,distance,workspace);
                const auto curvature=curvatureAtDistance(*piece.curve,distance,workspace);
                const auto derivative=curvatureDerivativeAtDistance(
                    *piece.curve,distance,workspace);
                piece.geometricSamples.push_back({local,tangent,curvature,derivative});
            }
        }

        static double preparedNominalDuration(const PreparedPathPiece &piece) {
            if(!piece.splineKnotIntervals.empty())
                return std::accumulate(piece.splineKnotIntervals.begin(),
                    piece.splineKnotIntervals.end(),0.0,
                    [](const double total,const PreparedSplineKnotInterval &interval) {
                        return interval.programmedFeed>0.0
                            ?total+(interval.curveTo-interval.curveFrom)
                                /interval.programmedFeed
                            :total;
                    });
            return piece.programmedFeed>0.0
                ?piece.length()/piece.programmedFeed:0.0;
        }

        static double preparedPredictedDuration(
                const PreparedSplineKnotInterval &interval) {
            const auto velocity=std::min(
                interval.programmedFeed,interval.geometricVelocityLimit);
            return velocity>0.0
                ?(interval.curveTo-interval.curveFrom)/velocity:0.0;
        }

        static double preparedPredictedDuration(const PreparedPathPiece &piece) {
            if(!piece.splineKnotIntervals.empty())
                return std::accumulate(piece.splineKnotIntervals.begin(),
                    piece.splineKnotIntervals.end(),0.0,
                    [](const double total,const PreparedSplineKnotInterval &interval) {
                        return total+preparedPredictedDuration(interval);
                    });
            return preparedNominalDuration(piece);
        }

        static std::size_t preparedTimingPieceCount(const auto &geometry) {
            return std::accumulate(geometry.pieces.begin(),geometry.pieces.end(),
                std::size_t{0},[](const std::size_t total,
                                  const PreparedPathPiece &piece) {
                    return total + piece.timingPieceCount();
                });
        }

        static PreparedContinuousGeometry geometryForPieces(
                const PreparedContinuousGeometry &source,
                std::vector<PreparedPathPiece> pieces, std::span<const PreparedPathPiece> prior = {},
                const PreparedPathPiece *priorEnd = nullptr) {
            PreparedContinuousGeometry result;
            result.pieces=std::move(pieces);
            std::unordered_set<PreparedCommandId> referenced;
            std::unordered_set<PreparedCommandId> activated;
            referenced.reserve(source.commands.size());
            activated.reserve(source.commands.size());
            for(const auto &piece:result.pieces) {
                referenced.insert(piece.primaryCommand);
                referenced.insert(
                    piece.sourceCommands.begin(), piece.sourceCommands.end());
                for(const auto &station:piece.activationStations) {
                    referenced.insert(station.command);
                    activated.insert(station.command);
                }
                result.diagnostics.nominalDuration+=preparedNominalDuration(piece);
            }
            // A junction blend and the following retained section can both
            // carry a station for the same command. Only the first owns it.
            // Only stations matter here. A disabled source record stays
            // disabled on both sides. Keep suffix-first proofs independent
            // of constructing and copying the entire prefix.
            const auto exclude = [&](const PreparedPathPiece &piece) {
                for (const auto &station : piece.activationStations) {
                    activated.erase(station.command);
                }
            };
            for (const auto &piece : prior) {
                exclude(piece);
            }
            if (priorEnd) {
                exclude(*priorEnd);
            }

            for(const auto &record:source.commands) {
                if(!referenced.contains(record.id)) continue;
                auto retained=record;
                retained.presentationActivation=retained.presentationActivation
                    &&activated.contains(record.id);
                result.commands.push_back(std::move(retained));
            }
            return result;
        }

        struct PreparedRollingSplit {
            const PreparedContinuousGeometry &source;
            std::size_t index;
            PreparedPathPiece left;
            PreparedPathPiece right;
            MotionState unitBoundary{};
            double velocityLimit = 0.0;

            // Construct only the side being proved. Rejected cuts need not
            // copy the entire growing window or collect its command records.
            PreparedContinuousGeometry prefix() const {
                std::vector<PreparedPathPiece> pieces;
                pieces.reserve(index + 1);
                pieces.insert(pieces.end(), source.pieces.begin(), source.pieces.begin() + index);
                pieces.push_back(left);

                return geometryForPieces(source, std::move(pieces));
            }

            PreparedContinuousGeometry suffix() const {
                std::vector<PreparedPathPiece> pieces;
                pieces.reserve(source.pieces.size() - index);
                pieces.push_back(right);
                pieces.insert(pieces.end(), source.pieces.begin() + index + 1, source.pieces.end());

                return geometryForPieces(source, std::move(pieces), std::span(source.pieces).first(index), &left);
            }
        };

        std::optional<PreparedRollingSplit> splitPreparedGeometry(
                const PreparedContinuousGeometry &source,const std::size_t pieceIndex,
                const double localDistance) const {
            if(pieceIndex>=source.pieces.size()) return std::nullopt;
            const auto &piece=source.pieces[pieceIndex];
            const auto retainedLine=piece.kind==PreparedPieceKind::RetainedLineSection
                &&piece.curve->geometricallyLinear;
            const auto cluster=piece.kind==PreparedPieceKind::ClusterSpline;
            if((!retainedLine&&!cluster)||localDistance<=1e-10
               ||piece.length()-localDistance<=1e-10) return std::nullopt;
            auto prefixPiece=piece;
            auto suffixPiece=piece;
            prefixPiece.completesThrough = 0;
            prefixPiece.curveTo=piece.curveFrom+localDistance;
            suffixPiece.curveFrom=prefixPiece.curveTo;
            const auto firstSuffixActivation=std::ranges::lower_bound(
                piece.activationStations,suffixPiece.curveFrom,{},
                &PreparedActivationStation::curveDistance);
            prefixPiece.activationStations.assign(
                piece.activationStations.begin(),firstSuffixActivation);
            suffixPiece.activationStations.assign(
                firstSuffixActivation,piece.activationStations.end());
            // Activation stations are partitioned with the geometry above.
            // The retained suffix needs its primary command for timing plus
            // only the commands at its remaining stations; retaining every
            // represented source command would make each later proof scale
            // with the original cluster size.
            if(cluster) suffixPiece.sourceCommands={suffixPiece.primaryCommand};
            auto velocityLimit=piece.programmedFeed;
            if(retainedLine) {
                resamplePreparedPiece(prefixPiece);
                resamplePreparedPiece(suffixPiece);
            } else {
                const auto absoluteDistance=piece.curveFrom+localDistance;
                const auto tolerance=std::max(1e-10,piece.length()*1e-10);
                auto suffixInterval=piece.splineKnotIntervals.size();
                for(std::size_t interval=1;
                        interval<piece.splineKnotIntervals.size();++interval)
                    if(std::abs(piece.splineKnotIntervals[interval].curveFrom
                                -absoluteDistance)<=tolerance
                       &&std::abs(piece.splineKnotIntervals[interval-1].curveTo
                                   -absoluteDistance)<=tolerance) {
                        suffixInterval=interval;
                        break;
                    }
                if(suffixInterval==piece.splineKnotIntervals.size())
                    return std::nullopt;
                const auto firstSuffixSample=
                    piece.splineKnotIntervals[suffixInterval].firstGeometricSample;
                if(firstSuffixSample==0
                   ||firstSuffixSample>=piece.geometricSamples.size())
                    return std::nullopt;

                prefixPiece.splineKnotIntervals.resize(suffixInterval);
                suffixPiece.splineKnotIntervals.erase(
                    suffixPiece.splineKnotIntervals.begin(),
                    suffixPiece.splineKnotIntervals.begin()
                        +static_cast<std::ptrdiff_t>(suffixInterval));
                prefixPiece.geometricSamples.resize(firstSuffixSample);
                suffixPiece.geometricSamples.assign(
                    piece.geometricSamples.begin()
                        +static_cast<std::ptrdiff_t>(firstSuffixSample),
                    piece.geometricSamples.end());
                for(auto &sample:suffixPiece.geometricSamples)
                    sample.distance-=localDistance;
                for(auto &interval:suffixPiece.splineKnotIntervals)
                    interval.firstGeometricSample-=firstSuffixSample;
                const auto &prefixTimingInterval =
                    prefixPiece.splineKnotIntervals.back();
                const auto &suffixTimingInterval =
                    suffixPiece.splineKnotIntervals.front();
                velocityLimit = std::min({
                    prefixTimingInterval.programmedFeed,
                    suffixTimingInterval.programmedFeed,
                    prefixTimingInterval.geometricVelocityLimit,
                    suffixTimingInterval.geometricVelocityLimit,
                });
                if (piece.shortEdgeCluster) {
                    // The short stop proof and a later extended horizon can
                    // receive different sampled cap corrections. Leave speed
                    // headroom at a dense reconstruction cut and prove both sides.
                    velocityLimit *= 0.5;
                }
            }

            const auto boundary=preparedBoundary(piece,localDistance);
            for(const auto component:AXIS_COMPONENTS) {
                const auto tangent=std::abs(boundary.tangent.*component);
                if(tangent>1e-15) velocityLimit=std::min(velocityLimit,
                    m_compiler.limits().axisVelocity.*component/tangent);
            }
            if(!std::isfinite(velocityLimit)||velocityLimit<=0.0) return std::nullopt;
            return PreparedRollingSplit{
                .source = source,
                .index = pieceIndex,
                .left = std::move(prefixPiece),
                .right = std::move(suffixPiece),
                .unitBoundary={boundary.position,boundary.tangent,boundary.curvature},
                .velocityLimit=velocityLimit,
            };
        }

        // Estimate only the amount of geometry to try. The compiler must
        // still prove a complete stop from the exact rolling boundary.
        double initialProofDuration(double velocity) const {
            const auto &limits = m_compiler.limits();
            const auto mode = m_compiler.continuousPlanningEffort().boundaryAccelerationMode;
            if (mode != ContinuousBoundaryAccelerationMode::Zero && mode != ContinuousBoundaryAccelerationMode::Spatial) {
                return limits.lookaheadDuration;
            }

            const double a = limits.pathAcceleration;
            const double j = limits.pathJerk;
            const double stopTime = velocity * j < a * a
                ? 2 * std::sqrt(velocity / j) : velocity / a + a / j;
            return std::min(stopTime, limits.lookaheadDuration);
        }

        std::unique_ptr<ContinuousTrajectoryPlan> proveSuffixStop(const PreparedContinuousGeometry &proof, const MotionState &boundary,
                const double blendScale) {
            m_diagnostics.maximumRollingSuffixProbePieces = std::max(
                m_diagnostics.maximumRollingSuffixProbePieces, preparedTimingPieceCount(proof));
            TrajectoryCompiler probe(m_compiler.limits());
            probe.setContinuousPlanningEffort(m_compiler.continuousPlanningEffort());
            probe.setProgressCallback(m_compiler.progressCallback());
            probe.m_cancel = m_compiler.m_cancel;
            probe.m_timingCheckpoint = m_compiler.m_timingCheckpoint;
            probe.reset(1, boundary.position);
            auto plan = probe.compileContinuous(proof, blendScale, boundary, std::nullopt);
            const auto &stats = probe.lastTimeLawDiagnostics();
            accumulate(m_diagnostics.timeLaw, stats);
            accumulate(m_diagnostics.rollingSuffixProbeTimeLaw, stats);
            if (plan && *plan) {
                if (auto verified = verifyRoute(**plan, proof, boundary, true); verified) {
                    return std::move(*plan);
                } else {
                    m_lastRollingFailure = "suffix: " + verified.error();
                }
            } else {
                m_lastRollingFailure = plan ? "suffix: empty plan" : "suffix: " + plan.error();
            }

            ++m_diagnostics.rollingSuffixProbeFailures;
            m_diagnostics.failedRollingProbes += stats.compilation;

            return nullptr;
        }

        struct StopSection {
            PreparedContinuousGeometry geometry;
            std::optional<PreparedPathPiece> right;

            PreparedContinuousGeometry remainder(const PreparedContinuousGeometry &source) const {
                std::vector<PreparedPathPiece> pieces;
                if (right) {
                    pieces.push_back(*right);
                }
                pieces.insert(pieces.end(), source.pieces.begin() + geometry.pieces.size(), source.pieces.end());

                return geometryForPieces(source, std::move(pieces), geometry.pieces);
            }
        };

        StopSection suffixStopFeasibilityPrefix(
                const PreparedContinuousGeometry &source, double target) const {
            auto precedingDuration=0.0;
            for(std::size_t index=0;index<source.pieces.size();++index) {
                const auto &piece=source.pieces[index];
                const auto duration=preparedPredictedDuration(piece);
                if(piece.kind==PreparedPieceKind::RetainedLineSection
                   &&piece.curve->geometricallyLinear
                   &&precedingDuration<target
                   &&precedingDuration+duration>target) {
                    const auto localDistance=(target-precedingDuration)
                        *piece.programmedFeed;
                    if (auto split = splitPreparedGeometry(source, index, localDistance)) {
                        return {split->prefix(), std::move(split->right)};
                    }
                } else if(piece.kind==PreparedPieceKind::ClusterSpline) {
                    auto intervalDuration=0.0;
                    for(std::size_t interval=0;
                            interval+1<piece.splineKnotIntervals.size();++interval) {
                        const auto &knot=piece.splineKnotIntervals[interval];
                        if(knot.programmedFeed<=0.0) break;
                        intervalDuration+=preparedPredictedDuration(knot);
                        if(precedingDuration+intervalDuration<target) continue;
                        if (auto split = splitPreparedGeometry(source, index, knot.curveTo - piece.curveFrom)) {
                            return {split->prefix(), std::move(split->right)};
                        }
                        break;
                    }
                }
                precedingDuration+=duration;
                if(precedingDuration<target||index+1==source.pieces.size()) continue;
                std::vector<PreparedPathPiece> prefixPieces(
                    source.pieces.begin(),source.pieces.begin()
                        +static_cast<std::ptrdiff_t>(index+1));
                return {geometryForPieces(source, std::move(prefixPieces)), std::nullopt};
            }
            return {source, std::nullopt};
        }

        static std::vector<TrajectoryPlannerInput> preparedInputs(
                const PreparedContinuousGeometry &geometry) {
            std::vector<TrajectoryPlannerInput> result;
            result.reserve(geometry.commands.size());
            for (const auto &record : geometry.commands) {
                result.emplace_back(record.command, record.metadata, record.presentation,
                    record.presentationActivation, record.continuousScaleOverride).commandId = record.id;
            }
            return result;
        }

        void retainPreparedInputs(const PreparedContinuousGeometry &geometry) {
            m_window.clear();
            for(auto &input:preparedInputs(geometry)) m_window.push_back(std::move(input));
            m_diagnostics.maximumWindowCommands=std::max(
                m_diagnostics.maximumWindowCommands,m_window.size());
        }

        static bool exceeds(const double value, const double limit) {
            return value > limit*(1.0 + 1e-9) + 1e-9;
        }

        static bool exceedsVelocityLimit(const double value, const double limit) {
            return !trajectory_detail::velocityRatioAccepted(value / limit);
        }

        static bool exceedsDynamicLimit(const double value, const double limit) {
            return exceeds(value,
                limit * trajectory_detail::DYNAMIC_LIMIT_RATIO);
        }

        static std::expected<void, std::string> verifyStopBranch(const PlanChunk &chunk, const TrajectoryLimits &limits) {
            if(chunk.normalMotion.size == 0) return std::unexpected("planned chunk has no normal motion");
            if(chunk.stopTail.size == 0) return std::unexpected("planned chunk has no bounded stop branch");
            const auto discontinuity = [](const position_t &a, const position_t &b) {
                return (a-b).length() > 1e-8;
            };
            const auto normalEnd =
                executionSpanEnd(chunk.normalMotion[chunk.normalMotion.size - 1]);
            if(discontinuity(normalEnd.position,chunk.branchState.position)
               ||discontinuity(normalEnd.velocity,chunk.branchState.velocity)
               ||discontinuity(normalEnd.acceleration,chunk.branchState.acceleration))
                return std::unexpected(std::format(
                    "planned chunk branch state does not match normal-motion terminal state: "
                    "position={} velocity={} acceleration={}",
                    (normalEnd.position-chunk.branchState.position).length(),
                    (normalEnd.velocity-chunk.branchState.velocity).length(),
                    (normalEnd.acceleration-chunk.branchState.acceleration).length()));
            auto previous = chunk.branchState;
            for(const auto &span : chunk.stopTail) {
                if (span.degree != ExecutionPolynomialDegree::Cubic) {
                    return std::unexpected(
                        "planned stop branch contains a non-cubic span");
                }
                if(!std::isfinite(span.duration) || span.duration <= 0.0)
                    return std::unexpected("planned stop branch contains an invalid span duration");
                const auto start = executionSpanStart(span);
                if(discontinuity(start.position, previous.position)
                   || discontinuity(start.velocity, previous.velocity)
                   || discontinuity(start.acceleration, previous.acceleration))
                    return std::unexpected("planned stop branch is discontinuous at a span boundary");
                for(const auto component : AXIS_COMPONENTS) {
                    if(exceedsVelocityLimit(
                           trajectory_detail::maximumAxisVelocity(span, component),
                               limits.axisVelocity.*component)
                       || exceedsDynamicLimit(
                          trajectory_detail::maximumAxisAcceleration(span, component),
                                  limits.axisAcceleration.*component)
                       || exceedsDynamicLimit(
                          trajectory_detail::maximumAxisJerk(span, component),
                                  limits.axisJerk.*component))
                        return std::unexpected("planned stop branch exceeds a configured axis limit");
                }
                if(exceedsDynamicLimit(
                       trajectory_detail::maximumPathAcceleration(span),
                           limits.pathAcceleration)
                   || exceedsDynamicLimit(
                      trajectory_detail::maximumPathJerk(span),
                              limits.pathJerk))
                    return std::unexpected("planned stop branch exceeds a configured path limit");
                previous = executionSpanEnd(span);
            }
            if(discontinuity(previous.position, chunk.stopState.position)
               || discontinuity(previous.velocity, chunk.stopState.velocity)
               || discontinuity(previous.acceleration, chunk.stopState.acceleration))
                return std::unexpected("planned stop branch terminal state does not match its declared stop state");
            if(chunk.stopState.velocity.length() > 1e-8 || chunk.stopState.acceleration.length() > 1e-8)
                return std::unexpected("planned stop branch does not terminate at rest");
            return {};
        }

        static std::expected<void, std::string> verifyNormalMotion(const PlanChunk &chunk, const TrajectoryLimits &limits, double servoPeriod, ExecutionPolynomialDegree degree = ExecutionPolynomialDegree::Quintic) {
            if(chunk.normalMotion.size==0)
                return std::unexpected("continuous plan has no normal motion");
            std::optional<std::tuple<std::uint32_t, double,
                ExecutionMarkerId>> previousMarker;
            for (const auto &marker : chunk.markers) {
                const auto key =
                    std::tuple{marker.span, marker.parameter, marker.id};
                if (marker.id == 0 || marker.span >= chunk.normalMotion.size
                   || !std::isfinite(marker.parameter)
                   || marker.parameter < 0.0 || marker.parameter > 1.0) {
                    return std::unexpected(
                        "continuous plan has an invalid execution marker");
                }
                if (previousMarker && key < *previousMarker) {
                    return std::unexpected(
                        "continuous plan execution markers are unordered");
                }
                previousMarker = key;
            }
            std::optional<MotionState> previous;
            SpanId previousSpan=0;
            std::size_t spanIndex=0;
            for(const auto &span:chunk.normalMotion) {
                if (span.degree != degree) {
                    return std::unexpected("unexpected normal polynomial degree");
                }
                if(!std::isfinite(span.duration)||span.duration<=0.0)
                    return std::unexpected("continuous plan has an invalid span duration");
                const auto start = executionSpanStart(span);
                if(previous) {
                    const auto positionJump=(previous->position-start.position).length();
                    const auto velocityJump=(previous->velocity-start.velocity).length();
                    const auto accelerationJump=(previous->acceleration-start.acceleration).length();
                    if(positionJump>1e-8||velocityJump>1e-7||accelerationJump>1e-7) {
                        return std::unexpected(std::format(
                            "continuous plan C2 verification failed at normal span index {} "
                            "(span {} -> {}): position jump={} tolerance=1e-8; velocity jump={} "
                            "tolerance=1e-7; acceleration jump={} tolerance=1e-7; previous end "
                            "position={} velocity={} acceleration={}; current start position={} "
                            "velocity={} acceleration={}",spanIndex,previousSpan,span.id,
                            positionJump,velocityJump,accelerationJump,
                            formatPosition(previous->position),formatPosition(previous->velocity),
                            formatPosition(previous->acceleration),formatPosition(start.position),
                            formatPosition(start.velocity),formatPosition(start.acceleration)));
                    }
                }
                auto maximumJerkRatio =
                    trajectory_detail::maximumPathJerk(span)
                    / limits.pathJerk;
                for (const auto component : AXIS_COMPONENTS) {
                    if (exceedsVelocityLimit(
                            trajectory_detail::maximumAxisVelocity(span, component),
                                limits.axisVelocity.*component)
                        || exceedsDynamicLimit(
                           trajectory_detail::maximumAxisAcceleration(span, component),
                                   limits.axisAcceleration.*component)) {
                        return std::unexpected("continuous plan exceeds a configured axis limit");
                    }
                    maximumJerkRatio = std::max(maximumJerkRatio,
                        trajectory_detail::maximumAxisJerk(span, component)
                            / (limits.axisJerk.*component));
                }
                if (exceedsDynamicLimit(
                        trajectory_detail::maximumPathAcceleration(span),
                            limits.pathAcceleration)) {
                    return std::unexpected("continuous plan exceeds a configured path limit");
                }
                const auto accelerationExcursionRatio =
                    trajectory_detail::accelerationExcursionRatio(
                        span,
                        servoPeriod,
                        limits);
                if ((degree == ExecutionPolynomialDegree::Cubic && maximumJerkRatio
                            > trajectory_detail::DYNAMIC_LIMIT_RATIO + trajectory_detail::POLYNOMIAL_RATIO_TOLERANCE)
                        || !trajectory_detail::servoAwareJerkAccepted(
                        span.duration, maximumJerkRatio,
                        accelerationExcursionRatio,
                        servoPeriod)) {
                    return std::unexpected(std::format(
                        "continuous plan span {} exceeds the configured jerk policy: "
                        "duration={} maximum_jerk_ratio={} "
                        "acceleration_excursion_ratio={} servo_period={}",
                        span.id, span.duration, maximumJerkRatio,
                        accelerationExcursionRatio,
                        servoPeriod));
                }
                previous = executionSpanEnd(span);
                previousSpan=span.id;
                ++spanIndex;
            }
            return {};
        }

        std::expected<void,std::string> verifyContinuousPlan(
                const std::vector<PlanChunk> &chunks) const {
            if(chunks.empty()) return std::unexpected("continuous plan produced no RT chunks");
            std::optional<MotionState> previous;
            BranchSequence predecessor=chunks.front().predecessorBranch;
            for(std::size_t chunkIndex=0;chunkIndex<chunks.size();++chunkIndex) {
                const auto &chunk=chunks[chunkIndex];
                if (!chunk.normalMotion.validSize() || !chunk.stopTail.validSize() || !chunk.markers.validSize()
                        || !chunk.events.validSize() || chunk.events.size != 0) {
                    return std::unexpected("invalid continuous route packet");
                }
                if(chunk.predecessorBranch!=predecessor)
                    return std::unexpected(std::format(
                        "continuous chunk {} predecessor branch {} does not match expected {}",
                        chunkIndex,chunk.predecessorBranch,predecessor));
                m_compiler.checkCancellation();
                if (auto verified = verifyNormalMotion(chunk, limits(), m_compiler.continuousPlanningEffort().quinticServoPeriod); !verified) {
                    return std::unexpected(std::format("chunk {}: {}", chunkIndex, verified.error()));
                }
                const auto start = executionSpanStart(chunk.normalMotion[0]);
                if(previous) {
                    const auto positionJump=(previous->position-start.position).length();
                    const auto velocityJump=(previous->velocity-start.velocity).length();
                    const auto accelerationJump=(previous->acceleration-start.acceleration).length();
                    if(positionJump>1e-8||velocityJump>1e-7||accelerationJump>1e-7)
                        return std::unexpected(std::format(
                            "continuous packet boundary {} -> {} is not C2: position jump={} "
                            "velocity jump={} acceleration jump={}",chunkIndex-1,chunkIndex,
                            positionJump,velocityJump,accelerationJump));
                }
                previous = executionSpanEnd(
                    chunk.normalMotion[chunk.normalMotion.size - 1]);
                predecessor=chunk.branch;
            }
            return {};
        }

        static bool continuousSeam(const MotionState &exit, const MotionState &entry) {
            return (exit.position - entry.position).length() <= 1e-8
                && (exit.velocity - entry.velocity).length() <= 1e-7
                && (exit.acceleration - entry.acceleration).length() <= 1e-7;
        }

        static MotionState emittedExit(const ContinuousTrajectoryPlan &plan) {
            const auto &motion = plan.chunks.back().normalMotion;
            return executionSpanEnd(motion[motion.size - 1]);
        }

        std::expected<void, std::string> verifyRoute(const ContinuousTrajectoryPlan &plan,
                const PreparedContinuousGeometry &geometry, const MotionState &entry, const bool stationary) const {
            if (auto result = verifyContinuousPlan(plan.chunks); !result) {
                return result;
            }
            if (!continuousSeam(entry, executionSpanStart(plan.chunks.front().normalMotion[0]))) {
                return std::unexpected("discontinuous emitted route entry");
            }
            for (const auto &chunk : plan.chunks) {
                m_compiler.checkCancellation();
                if (auto result = verifyStopBranch(chunk, limits()); !result) {
                    return std::unexpected(std::format("chunk {} stop branch: {}", chunk.id, result.error()));
                }
            }
            if (stationary) {
                const auto end = emittedExit(plan);
                const auto &last = geometry.pieces.back();
                CurveEvaluationWorkspace workspace;
                const auto expected = positionAtDistance(*last.curve, last.curveTo, workspace);
                if (!((end.position - expected).length() <= 1e-8 && end.velocity.length() <= 1e-10
                        && end.acceleration.length() <= 1e-10)) {
                    return std::unexpected(std::format("uncertified stationary exit: position error={} velocity={} acceleration={}",
                        (end.position - expected).length(), end.velocity.length(), end.acceleration.length()));
                }
            }

            return {};
        }

        // The compiler emits all normal IDs first, then the tails. Markers
        // use local polynomial indices while activations carry permanent IDs.
        static bool validReferences(const ContinuousTrajectoryPlan &plan, const PreparedContinuousGeometry &geometry,
                TrajectoryCompiler::RouteIds ids, const bool stationary) {
            auto nextSpan = ids.span;
            auto nextTail = nextSpan;
            for (const auto &chunk : plan.chunks) {
                nextTail += chunk.normalMotion.size;
            }
            std::size_t index = 0;
            std::vector<ExecutionMarkerId> activated(geometry.commands.size());
            for (std::size_t i = 0; i < plan.chunks.size(); ++i) {
                const auto &chunk = plan.chunks[i];
                const bool terminal = stationary && i + 1 == plan.chunks.size();
                if (chunk.epoch != ids.epoch || chunk.id == 0 || chunk.id != ids.chunk++
                        || chunk.id != chunk.branch || chunk.predecessorBranch != ids.predecessor
                        || (chunk.stopTailPolicy == StopTailPolicy::StopAllowed) != terminal) {
                    return false;
                }
                ids.predecessor = chunk.branch;
                for (const auto &span : chunk.normalMotion) {
                    if (span.id == 0 || span.id != nextSpan++) {
                        return false;
                    }
                }
                for (const auto &span : chunk.stopTail) {
                    if (span.id == 0 || span.id != nextTail++) {
                        return false;
                    }
                }
                for (const auto &marker : chunk.markers) {
                    if (index >= plan.activations.size()) {
                        return false;
                    }
                    const auto &activation = plan.activations[index++];
                    if (activation.chunk != i || activation.span != chunk.normalMotion[marker.span].id
                            || activation.marker != marker.id || activation.parameter != marker.parameter
                            || activation.input >= activated.size() || activated[activation.input]) {
                        return false;
                    }
                    activated[activation.input] = marker.id;
                }
            }
            for (std::size_t i = 0; i < geometry.commands.size(); ++i) {
                const auto expected = geometry.commands[i].presentationActivation ? ids.marker++ : 0;
                if (activated[i] != expected) {
                    return false;
                }
            }

            return index == plan.activations.size() && ids.chunk != 0 && nextTail != 0 && ids.marker != 0;
        }

        void record(const ExecutionItem &item,const std::size_t commandCount=1) {
            m_diagnostics.commandsPlanned+=commandCount;
            if(const auto *chunk = std::get_if<PlanChunk>(&item)) {
                ++m_diagnostics.planChunks;
                m_diagnostics.maximumNormalSpans = std::max(
                    m_diagnostics.maximumNormalSpans, chunk->normalMotion.size);
                m_diagnostics.maximumStopSpans = std::max(
                    m_diagnostics.maximumStopSpans, chunk->stopTail.size);
                for(const auto &span : chunk->normalMotion)
                    m_diagnostics.plannedDuration += span.duration;
            }
        }

        void recordPlanningTime(const double planningSeconds,const bool continuous) {
            m_diagnostics.lastPlanningSeconds=planningSeconds;
            m_diagnostics.maximumPlanningSeconds=std::max(
                m_diagnostics.maximumPlanningSeconds,planningSeconds);
            m_diagnostics.totalPlanningSeconds+=planningSeconds;
            if(continuous) {
                if(m_diagnostics.continuousHorizons==0) {
                    m_diagnostics.firstContinuousHorizonSeconds=planningSeconds;
                    m_diagnostics.minimumContinuousHorizonSeconds=planningSeconds;
                } else {
                    m_diagnostics.minimumContinuousHorizonSeconds=std::min(
                        m_diagnostics.minimumContinuousHorizonSeconds,planningSeconds);
                }
                ++m_diagnostics.continuousHorizons;
                m_diagnostics.lastContinuousHorizonSeconds=planningSeconds;
                m_diagnostics.maximumContinuousHorizonSeconds=std::max(
                    m_diagnostics.maximumContinuousHorizonSeconds,planningSeconds);
                m_diagnostics.totalContinuousHorizonSeconds+=planningSeconds;
            }
        }

        void setPlanningActivity(std::string activity) {
            m_planningActivity=std::move(activity);
            m_planningActivityStarted=std::chrono::steady_clock::now();
        }

    public:
        PacketVerificationPolicy packetVerificationPolicy() const {
            return {limits(), m_compiler.continuousPlanningEffort().quinticServoPeriod};
        }

        // Packet verification depends only on the local dynamic limits,
        // position limits and sub-servo jerk policy.
        static bool verifiedContinuousPacket(const PlanChunk &chunk, const PacketVerificationPolicy &policy) {
            return chunk.normalMotion.validSize() && chunk.stopTail.validSize() && chunk.markers.validSize()
                && chunk.events.size == 0 && verifyNormalMotion(chunk, policy.limits, policy.servoPeriod)
                && verifyStopBranch(chunk, policy.limits) && trajectory_detail::withinPositionLimits(chunk, policy.limits.axisPosition);
        }

        // Called after structural validation, only for a single initial terminal packet.
        static bool verifiedExactPacket(const PlanChunk &chunk, const PacketVerificationPolicy &policy) {
            if (chunk.markers.size != 1 || chunk.markers[0].span || chunk.markers[0].parameter != 0
                    || chunk.events.size > 1 || chunk.stopTail.size != 1) {
                return false;
            }
            const auto constant = [](const AxisPolynomialSpan &span) {
                return std::ranges::all_of(span.coefficients, [](const auto &c) { return c.length() == 0; });
            };
            if (chunk.events.size) {
                const auto &event = chunk.events[0];
                const auto &spindle = std::get<SpindleEvent>(event.value);
                if (event.span || chunk.normalMotion.size != 1 || !constant(chunk.normalMotion[0])
                        || (!spindle.enabled && spindle.speed != 0)) {
                    return false;
                }
            }

            return constant(chunk.stopTail[0])
                && verifyNormalMotion(chunk, policy.limits, policy.servoPeriod, ExecutionPolynomialDegree::Cubic)
                && verifyStopBranch(chunk, policy.limits) && trajectory_detail::withinPositionLimits(chunk, policy.limits.axisPosition);
        }

        bool verifiedContinuousPacket(const PlanChunk &chunk) const {
            return verifiedContinuousPacket(chunk, packetVerificationPolicy());
        }

        // A line cut leaves part of that line in the suffix. Require progress by at least one whole piece.
        explicit TrajectoryPlanner(const TrajectoryLimits limits = {}, const std::size_t rollingTarget = 350)
            : m_compiler(limits), m_rollingTarget(std::max(std::size_t{2}, rollingTarget)) {
            // The whole-chain diagnostic requests infinite lookahead, including at chain end.
            if (std::isinf(limits.lookaheadDuration)) {
                m_rollingTarget = std::numeric_limits<std::size_t>::max();
            }
        }

        void reset(const EpochId epoch, const position_t &position = {}) {
            m_window.clear();
            m_preparedWindow.reset();
            m_windowTimingPieces = 0;
            m_preparedChain.reset();
            m_preparedChainEnded=false;
            m_failedPrefixes.clear();
            m_nextWindow = 1;
            m_movingPredecessor.reset();
            m_emittedExit.reset();
            m_compiler.reset(epoch, position);
            m_continuousBoundary={position,{},{}};
            m_lastRollingVelocityFraction.reset();
            m_planningActivity.clear();
            m_lastContinuousPlanSummary.clear();
            m_lastContinuousCorrectionHistory.clear();
            m_lastPreparedEnqueueError.clear();
            m_lastRollingFailure.clear();
        }

        [[nodiscard]] bool reconcileHeldPosition(const position_t &position) {
            if (!m_window.empty() || m_preparedWindow || m_preparedChain
                || m_preparedChainEnded) {
                return false;
            }

            m_failedPrefixes.clear();
            m_compiler.reconcileHeldPosition(position);
            m_continuousBoundary = {position, {}, {}};

            return true;
        }

        void clearDiagnostics() { m_diagnostics = {}; }
        void setLimits(const TrajectoryLimits &limits) {
            m_failedPrefixes.clear();
            m_compiler.setLimits(limits);
            m_lastRollingVelocityFraction.reset();
        }
        void setContinuousPlanningEffort(const ContinuousPlanningEffort &effort) {
            m_failedPrefixes.clear();
            m_compiler.setContinuousPlanningEffort(effort);
        }
        void setContinuousDiagnosticCallback(std::function<void(
                const ContinuousTrajectoryPlan &,
                std::span<const TrajectoryPlannerInput>)> callback,
                SingleCommandDiagnostic single = {}) {
            m_continuousDiagnosticCallback = std::move(callback);
            m_singleDiagnostic = std::move(single);
        }
        void setProgressCallback(std::function<void()> callback) {
            m_compiler.setProgressCallback(std::move(callback));
        }
        const TrajectoryLimits &limits() const { return m_compiler.limits(); }
        const TrajectoryPlanningDiagnostics &diagnostics() const { return m_diagnostics; }
        const std::string &planningActivity() const { return m_planningActivity; }
        const std::string &lastContinuousPlanSummary() const {
            return m_lastContinuousPlanSummary;
        }
        const std::string &lastContinuousCorrectionHistory() const {
            return m_lastContinuousCorrectionHistory;
        }
        const std::string &lastPreparedEnqueueError() const {
            return m_lastPreparedEnqueueError;
        }
        const std::string &lastRollingFailure() const {
            return m_lastRollingFailure;
        }
        double planningActivitySeconds() const {
            if(m_planningActivity.empty()) return 0.0;
            return std::chrono::duration<double>(
                std::chrono::steady_clock::now()-m_planningActivityStarted).count();
        }
        std::size_t preparedPieceCount() const {
            return m_preparedWindow?m_preparedWindow->pieces.size():0;
        }
        double preparedNominalDuration() const {
            return m_preparedWindow?m_preparedWindow->diagnostics.nominalDuration:0.0;
        }
        bool preparedChainEnded() const { return m_preparedChainEnded; }
        std::size_t windowSize() const {
            return m_preparedWindow?m_preparedWindow->commands.size():m_window.size();
        }
        bool hasRollingContinuation() const {
            return windowSize()!=0&&(m_continuousBoundary.velocity.length()>1e-10
                ||m_continuousBoundary.acceleration.length()>1e-10);
        }
        bool enoughRollingPieces(const std::size_t pieces) const {
            return pieces / 2 >= m_rollingTarget;
        }

        bool shouldPlanRollingPrefix() const {
            // Collect a prefix and a provisional suffix of comparable complexity.
            return m_preparedWindow && (m_preparedChainEnded || enoughRollingPieces(m_windowTimingPieces));
        }
        bool enqueue(TrajectoryPlannerInput input) {
            if(isContinuousMotion(input.command,input.metadata.pathMode)) {
                if(!m_preparedWindow) return false;
                if (!m_diagnostics.windows.epoch) {
                    ++m_diagnostics.continuousModeInputs;
                }
            }
            m_window.push_back(std::move(input));
            m_diagnostics.maximumWindowCommands = std::max(
                m_diagnostics.maximumWindowCommands, m_window.size());
            return true;
        }

        bool enqueuePrepared(const PreparedGeometrySlice &slice) {
            m_lastPreparedEnqueueError.clear();
            const auto reject = [&](std::string reason) {
                m_lastPreparedEnqueueError = std::format(
                    "slice sequence={} chain={} commands={} pieces={}: {}",
                    slice.sequence, slice.chain, slice.commands.size(), slice.pieces.size(),
                    std::move(reason));
                return false;
            };
            if(slice.commands.empty() || slice.pieces.empty())
                return reject("slice is empty");
            const auto exactStop = std::ranges::all_of(slice.commands, [](const auto &record) {
                return record.metadata.pathMode == ExecutablePathMode::ExactStop;
            });
            const auto continuous = std::ranges::all_of(slice.commands, [](const auto &record) {
                return record.metadata.pathMode == ExecutablePathMode::Continuous;
            });
            if(!exactStop && !continuous)
                return reject("slice mixes exact-stop and continuous commands");
            if(exactStop) {
                if(m_preparedWindow||!m_window.empty())
                    return reject(std::format(
                        "exact-stop slice overlaps retained work: prepared={} retained_commands={}",
                        m_preparedWindow.has_value(), m_window.size()));
                if(slice.pieces.size() != slice.commands.size())
                    return reject("exact-stop piece count does not match its command count");
                for(const auto &record : slice.commands) {
                    const auto piece = std::ranges::find_if(slice.pieces, [&](const auto &candidate) {
                        return candidate.primaryCommand == record.id;
                    });
                    if(piece == slice.pieces.end()) return reject(std::format(
                        "exact-stop command {} has no owning piece", record.id));
                    if(!enqueue(TrajectoryPlannerInput{record.command, record.metadata,
                            record.presentation, record.presentationActivation,
                            record.continuousScaleOverride, *piece}))
                        return reject(std::format(
                            "exact-stop command {} was rejected by the command window", record.id));
                    m_window.back().commandId = record.id;
                }
                return true;
            }
            if(m_preparedChainEnded)
                return reject("continuous slice arrived after its prepared chain end");
            if(m_preparedWindow) {
                if(!m_preparedChain||*m_preparedChain!=slice.chain)
                    return reject(std::format(
                        "continuous chain does not match retained chain {}",
                        m_preparedChain.value_or(0)));
            } else {
                if(!m_window.empty()) return reject(std::format(
                    "continuous slice overlaps {} retained non-prepared commands", m_window.size()));
                m_preparedWindow.emplace();
                m_preparedChain=slice.chain;
            }
            auto &geometry=*m_preparedWindow;
            std::unordered_set<PreparedCommandId> knownCommands;
            knownCommands.reserve(geometry.commands.size()+slice.commands.size());
            for(const auto &record:geometry.commands) knownCommands.insert(record.id);
            std::vector<const PreparedCommandRecord *> additions;
            additions.reserve(slice.commands.size());
            for (const auto &record : slice.commands) {
                if (knownCommands.insert(record.id).second) {
                    additions.push_back(&record);
                }
            }
            const auto knownCommand=[&](const PreparedCommandId id) {
                return knownCommands.contains(id);
            };
            for(const auto &piece : slice.pieces) {
                if(!piece.curve) return reject(std::format("piece {} has no curve", piece.id));
                if(piece.length()<=1e-12)
                    return reject(std::format("piece {} has non-positive length", piece.id));
                if(!knownCommand(piece.primaryCommand)) return reject(std::format(
                    "piece {} references unknown primary command {}", piece.id,
                    piece.primaryCommand));
                for(const auto &station : piece.activationStations) {
                    if(!knownCommand(station.command)) return reject(std::format(
                        "piece {} references unknown activation command {}",
                        piece.id,station.command));
                    if(!std::isfinite(station.curveDistance)
                       ||station.curveDistance<piece.curveFrom-1e-10
                       ||station.curveDistance>piece.curveTo+1e-10)
                        return reject(std::format(
                            "piece {} has activation command {} outside its curve interval",
                            piece.id,station.command));
                }
                for(const auto id : piece.sourceCommands)
                    if(!knownCommand(id)) return reject(std::format(
                        "piece {} references unknown source command {}", piece.id, id));
                if(std::ranges::any_of(geometry.pieces,
                        [&](const auto &retained) { return retained.id==piece.id; }))
                    return reject(std::format("piece {} overlaps a retained piece ID", piece.id));
            }
            if(!geometry.pieces.empty()) {
                const auto previous=preparedBoundary(
                    geometry.pieces.back(),geometry.pieces.back().length()).position;
                const auto next=preparedBoundary(slice.pieces.front(),0.0).position;
                if(!samePosition(previous,next)) return reject(std::format(
                    "geometry boundary distance {:.17g} exceeds continuity tolerance",
                    (previous-next).length()));
            }
            for (const auto *addition : additions) {
                const auto &record = *addition;
                geometry.commands.push_back(record);
                if(!enqueue(TrajectoryPlannerInput{record.command,record.metadata,
                        record.presentation,record.presentationActivation,
                        record.continuousScaleOverride})) return reject(std::format(
                            "continuous command {} was rejected by the command window", record.id));
            }
            m_lastPreparedSlice = slice.sequence;
            geometry.pieces.insert(geometry.pieces.end(),
                slice.pieces.begin(),slice.pieces.end());
            for (const auto &piece : slice.pieces) {
                m_windowTimingPieces += piece.timingPieceCount();
                geometry.diagnostics.nominalDuration += preparedNominalDuration(piece);
            }

            return true;
        }

        bool endPreparedChain(const ContinuousChainId chain) {
            if (!m_preparedChain && !m_preparedWindow) {
                return true;
            }
            if(!m_preparedChain||*m_preparedChain!=chain) return false;
            m_preparedChainEnded=true;
            return true;
        }

        std::expected<std::unique_ptr<PlannedExecution>, std::string> planOne() {
            return compileOne(false);
        }

    private:
        void recordSingle(const TrajectoryPlannerInput &input, const ExecutionItem &item, double seconds) {
            if (isContinuousMotion(input.command, input.metadata.pathMode)) {
                ++m_diagnostics.continuousExactStops;
            }
            const auto before = m_diagnostics.plannedDuration;
            record(item);
            if (m_singleDiagnostic) {
                m_singleDiagnostic(input, m_diagnostics.plannedDuration - before);
            }
            recordPlanningTime(seconds, false);
        }

        std::expected<std::unique_ptr<PlannedExecution>, std::string> compileOne(bool speculative) {
            if(m_window.empty()) return std::unique_ptr<PlannedExecution>{};
            const auto started = std::chrono::steady_clock::now();
            auto input = speculative ? m_window.front() : std::move(m_window.front());
            if (!speculative) {
                m_window.pop_front();
            }
            auto item = std::visit([&](const auto &command) -> std::expected<ExecutionItem, std::string> {
                using T = std::decay_t<decltype(command)>;
                if constexpr(std::same_as<T, ProbeMove>) {
                    auto move = m_compiler.compileTriggeredMove(command);
                    if(!move) return std::unexpected(move.error());
                    return ExecutionItem { *move };
                } else {
                    auto chunk = m_compiler.compile(input.command,
                        input.preparedPiece ? &*input.preparedPiece : nullptr);
                    m_diagnostics.timeLaw+=m_compiler.lastTimeLawDiagnostics();
                    if(!chunk) return std::unexpected(chunk.error());
                    if (auto verified = verifyStopBranch(*chunk, limits()); !verified) {
                        return std::unexpected(std::format("{}; command {}", verified.error(), input.command.index()));
                    }
                    return ExecutionItem { *chunk };
                }
            }, input.command);
            if(!item) return std::unexpected(item.error());
            // Exact-stop commands advance TrajectoryCompiler's internal
            // position. Keep the independently retained rolling PVA boundary at
            // that same held endpoint so a later G64 window does not inherit a
            // stale probe/rebase position.
            m_failedPrefixes.clear();
            m_continuousBoundary={m_compiler.plannedPosition(),{}, {}};
            const auto planningSeconds = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - started).count();
            if (!speculative) {
                recordSingle(input, *item, planningSeconds);
            }
            const auto activation = std::visit([](const auto &value) {
                using T=std::decay_t<decltype(value)>;
                if constexpr(std::same_as<T,PlanChunk>) {
                    return std::tuple{
                        value.normalMotion[0].id,
                        value.markers.size != 0
                            ? value.markers[0].id : ExecutionMarkerId{},
                    };
                } else {
                    return std::tuple{SpanId{}, ExecutionMarkerId{}};
                }
            },*item);
            auto plan = std::make_unique<PlannedExecution>(
                std::move(input), std::move(*item),
                std::get<0>(activation), std::get<1>(activation));
            if (const auto *chunk = std::get_if<PlanChunk>(&plan->items.front())) {
                if (m_nextWindow == std::numeric_limits<WindowId>::max()) {
                    return std::unexpected("planning window identifier exhausted");
                }
                plan->window = ContinuousWindow{
                    .epoch = chunk->epoch, .id = m_nextWindow++, .predecessor = {}, .chain = 0, .throughSlice = 0, .chainEnded = true,
                    .entry = executionSpanStart(chunk->normalMotion[0]), .normalExit = chunk->branchState, .alternative = {}, .diagnostics = {}};
            }

            return plan;
        }

    public:
        std::expected<std::unique_ptr<PlannedExecution>, std::string> planWindow(
                const bool allowTerminalStop=true) {
            return planWindowImpl(allowTerminalStop, false);
        }

    private:
        friend class WindowPlanningCoordinator;
        friend class WindowExecution;
        friend class PreparedTrajectoryExecutionDriver;

        std::expected<std::unique_ptr<PlannedExecution>, std::string> planPreparedCandidate(bool ended, std::size_t retryTarget, std::size_t upper) {
            return planWindowImpl(ended, true, retryTarget, upper);
        }

        std::expected<std::unique_ptr<PlannedExecution>, std::string> planWindowImpl(bool allowTerminalStop, bool speculative,
                std::size_t retryTarget = 0, std::size_t upper = 0) {
            if(!m_preparedWindow&&m_window.empty())
                return std::unique_ptr<PlannedExecution>{};
            if(m_preparedWindow&&(m_preparedWindow->commands.empty()
                                 ||m_preparedWindow->pieces.empty()))
                return std::unexpected(std::format(
                    "prepared G64 horizon lost its command/piece ownership: commands={} pieces={}",
                    m_preparedWindow->commands.size(),m_preparedWindow->pieces.size()));
            const auto allContinuous=std::ranges::all_of(m_window,[](const auto &input) {
                return isContinuousMotion(input.command,input.metadata.pathMode);
            });
            const auto movingBoundary=m_continuousBoundary.velocity.length()>1e-10
                ||m_continuousBoundary.acceleration.length()>1e-10;
            if(!allContinuous||(!m_preparedWindow&&m_window.size()<2&&!movingBoundary))
                return planOne();
            const auto started=std::chrono::steady_clock::now();
            constexpr double DEFAULT_BLEND_SCALE=0.001;
            const auto pathTolerance=m_preparedWindow
                ?m_preparedWindow->commands.front().metadata.pathTolerance
                :m_window.front().metadata.pathTolerance;
            const auto blendScale=std::max(
                pathTolerance.value_or(DEFAULT_BLEND_SCALE),1e-9);
            const auto context=continuousWindowContext();
            if (m_nextWindow == std::numeric_limits<WindowId>::max()) {
                return std::unexpected("continuous window identifier exhausted");
            }
            const auto normalIds = m_compiler.nextRouteIds();
            const auto routeEntry = m_emittedExit.value_or(m_continuousBoundary);
            const auto finalize = [&](std::unique_ptr<ContinuousTrajectoryPlan> continuous,
                    std::vector<TrajectoryPlannerInput> inputs, std::optional<OnPathStop> alternative) {
                ContinuousWindow window{
                    .epoch = normalIds.epoch,
                    .id = m_nextWindow,
                    .predecessor = m_movingPredecessor,
                    .chain = *m_preparedChain,
                    .throughSlice = m_lastPreparedSlice,
                    .chainEnded = m_preparedChainEnded,
                    .entry = executionSpanStart(continuous->chunks.front().normalMotion[0]),
                    .normalExit = continuous->chunks.back().branchState,
                    .alternative = std::move(alternative),
                    .diagnostics = {continuous->timeLaw.compilation, continuous->spatial, continuous->correctionPasses},
                };
                auto representativeCommand=inputs.front().command;
                auto representativeMetadata=inputs.front().metadata;
                std::vector<ExecutionItem> items;
                items.reserve(continuous->chunks.size());
                for(auto &chunk:continuous->chunks) items.emplace_back(std::move(chunk));
                const auto activeInputs=continuous->activations.size();
                const auto assemble = [&] {
                    auto planned = std::make_unique<PlannedExecution>(
                        std::move(representativeCommand), std::move(representativeMetadata),
                        std::move(items), std::move(inputs), std::move(continuous->activations),
                        std::move(continuous->completesThrough));
                    planned->window = std::move(window);
                    ++m_nextWindow;

                    return planned;
                };
                if (speculative) {
                    auto plan = assemble();
                    if (m_continuousDiagnosticCallback) {
                        plan->diagnostic = std::move(continuous);
                    }

                    return plan;
                }
                m_diagnostics.publishedTimeLaw+=continuous->timeLaw;
                m_diagnostics.spatial += continuous->spatial;
                if(m_continuousDiagnosticCallback)
                    m_continuousDiagnosticCallback(*continuous,inputs);
                const auto actualDuration=std::accumulate(
                    continuous->pieceTiming.begin(),continuous->pieceTiming.end(),0.0,
                    [](const double total,const auto &piece) {
                        return total+piece.duration;
                    });
                const auto slowest=std::ranges::max_element(
                    continuous->pieceTiming,{},[](const auto &piece) {
                        const auto nominal=piece.programmedVelocityLimit>0.0
                            ?piece.length/piece.programmedVelocityLimit:0.0;
                        return nominal>0.0?piece.duration/nominal:0.0;
                    });
                if (slowest != continuous->pieceTiming.end()) {
                    const auto nominal = slowest->programmedVelocityLimit > 0.0
                        ? slowest->length / slowest->programmedVelocityLimit : 0.0;
                    const auto &quintic =
                        continuous->materialization.quintic;
                    const auto materializationSeconds =
                        continuous->materialization.candidateConversionSeconds
                        + continuous->materialization.correctionCollectionSeconds;
                    m_lastContinuousPlanSummary = std::format(
                        "pieces={} mode={} path_tempo_sampled_corrections=on "
                        "ngc_dynamic_tolerance=1% actual={:.3f}s "
                        "slowest_input={} length={:.6g} nominal={:.6g}s "
                        "slowest_actual={:.6g}s ratio={:.3f} programmed_v={:.6g} "
                        "local_v={:.6g} entry_v={:.6g} exit_v={:.6g} "
                        "local_a={:.6g} local_j={:.6g} correction_passes={} "
                        "candidate_pieces={} "
                        "geometry_proofs={} materialization_seconds={:.6f} "
                        "quintic_initial={} quintic_final={} quintic_candidates={} "
                        "quintic_splits={} quintic_failed={} "
                        "quintic_unresolved_pieces={} "
                        "quintic_subservo_jerk_accepted={} "
                        "quintic_resource_exhausted={} "
                        "quintic_sequence=[verified={},spans={},duration={:.9g}s,"
                        "fingerprint={:016x}] quintic_seconds={:.6f}",
                        continuous->pieceTiming.size(),
                        name(m_compiler.continuousPlanningEffort()
                            .boundaryAccelerationMode),
                        actualDuration, slowest->input, slowest->length, nominal,
                        slowest->duration,
                        nominal > 0.0 ? slowest->duration / nominal : 0.0,
                        slowest->programmedVelocityLimit, slowest->velocityLimit,
                        slowest->entryVelocity, slowest->exitVelocity,
                        slowest->accelerationLimit, slowest->jerkLimit,
                        continuous->correctionPasses,
                        continuous->materialization.candidatePieces,
                        quintic.geometryProofs, materializationSeconds,
                        quintic.initialSpans, quintic.finalQuinticSpans,
                        quintic.candidateEvaluations, quintic.quinticSplits,
                        quintic.failedIntervals, quintic.unresolvedPieces,
                        quintic.subServoJerkAcceptedSpans,
                        quintic.resourceExhausted ? "yes" : "no",
                        quintic.shadowSequenceVerified ? "yes" : "no",
                        quintic.shadowSpans.size(), quintic.shadowDuration,
                        quintic.shadowFingerprint, quintic.seconds);
                } else {
                    m_lastContinuousPlanSummary =
                        "continuous plan has no piece timing diagnostics";
                }
                m_lastContinuousPlanSummary += std::format(
                    " execution_markers=[total={},interior={},max_packet={}]",
                    continuous->executionMarkers,
                    continuous->interiorExecutionMarkers,
                    continuous->maximumExecutionMarkersPerChunk);
                m_lastContinuousCorrectionHistory=continuous->correctionHistory;
                auto planned = assemble();
                for(std::size_t item=0;item<planned->items.size();++item)
                    record(planned->items[item],item==0?activeInputs:0);
                const auto planningSeconds=std::chrono::duration<double>(
                    std::chrono::steady_clock::now()-started).count();
                ++m_diagnostics.blendedWindows;
                m_diagnostics.blendedCommands+=activeInputs;
                recordPlanningTime(planningSeconds,true);
                return planned;
            };

            if(m_preparedWindow) {
                setPlanningActivity(std::format(
                    "selecting prepared G64 boundary: commands={} pieces={} nominal={:.3f}s terminal={}",
                    m_preparedWindow->commands.size(),m_preparedWindow->pieces.size(),
                    m_preparedWindow->diagnostics.nominalDuration,allowTerminalStop));
                // Keep at most one search worth of failures (eight cuts,
                // six speeds each). Only prefix failures survive an append.
                const auto previousFailures = std::exchange(m_failedPrefixes, {});
                struct Candidate {
                    std::size_t piece = 0;
                    double distance = 0.0;
                    std::size_t prefixPieces = 0;
                };
                std::vector<Candidate> candidates;
                constexpr auto MAXIMUM_ROLLING_CANDIDATES = std::size_t{8};
                candidates.reserve(MAXIMUM_ROLLING_CANDIDATES);

                // Prefer the first legal cuts at or beyond the target. A line split
                // contributes one timing piece to each side. A cluster split partitions
                // its existing knot intervals. Leave small terminal remainders intact.
                const auto targetPieces = retryTarget ? retryTarget : m_rollingTarget;
                std::size_t preceding = 0;
                for (std::size_t index = 0; index < m_preparedWindow->pieces.size(); ++index) {
                    if (m_windowTimingPieces <= targetPieces) {
                        break;
                    }
                    const auto &piece = m_preparedWindow->pieces[index];
                    if (piece.programmedFeed <= 0.0) {
                        break;
                    }
                    const auto consider = [&](const std::size_t count, const double distance) {
                        if (count < targetPieces || (!allowTerminalStop && m_windowTimingPieces - count < targetPieces)
                                || (retryTarget && count >= upper)) {
                            return;
                        }

                        // Keep early choices near the target, but let new cuts enter
                        // the search if every earlier proof failed on the last slice.
                        if (candidates.size() == MAXIMUM_ROLLING_CANDIDATES) {
                            candidates.erase(candidates.begin() + MAXIMUM_ROLLING_CANDIDATES / 2);
                        }
                        candidates.push_back({index, distance, count});
                    };

                    if (piece.kind == PreparedPieceKind::RetainedLineSection && piece.curve->geometricallyLinear) {
                        for (const auto fraction : {0.25, 0.5, 0.75}) {
                            consider(preceding + 1, piece.length() * fraction);
                        }
                    } else if (piece.kind == PreparedPieceKind::ClusterSpline) {
                        for (std::size_t interval = 0; interval + 1 < piece.splineKnotIntervals.size(); ++interval) {
                            const auto &knot = piece.splineKnotIntervals[interval];
                            if (knot.programmedFeed <= 0.0) {
                                break;
                            }
                            consider(preceding + interval + 1, knot.curveTo - piece.curveFrom);
                        }
                    }
                    preceding += piece.timingPieceCount();
                }

                for (const auto &candidate : candidates) {
                    const auto split = splitPreparedGeometry(*m_preparedWindow, candidate.piece, candidate.distance);
                    if (!split) {
                        continue;
                    }

                    std::optional<PreparedContinuousGeometry> prefix;
                    std::optional<PreparedContinuousGeometry> suffix;
                    std::optional<StopSection> longerProof;
                    bool prefixFirst = false;
                    auto initialVelocityFraction = m_lastRollingVelocityFraction
                        ? std::min(1.0, 2.0 * *m_lastRollingVelocityFraction) : 1.0;
                    // With very short line windows, estimate the distance needed
                    // to reach the cut speed and stop afterwards. This only seeds
                    // the search. Every cut still needs both compilation proofs.
                    const auto &pieces = m_preparedWindow->pieces;
                    const auto cut = pieces.begin() + candidate.piece;
                    const auto suffixDuration = [&] {
                        return std::accumulate(cut + 1, pieces.end(), preparedNominalDuration(split->right),
                            [](double time, const auto &piece) { return time + preparedNominalDuration(piece); });
                    };
                    const bool spatialLine = cut->kind == PreparedPieceKind::RetainedLineSection
                        && m_compiler.continuousPlanningEffort().boundaryAccelerationMode == ContinuousBoundaryAccelerationMode::Spatial;
                    if (spatialLine) {
                        auto seed = split->velocityLimit;
                        if (cut != pieces.begin()) {
                            seed = m_compiler.rollingLineSpeed(*(cut - 1), split->left.length(), seed);
                        }
                        if (cut + 1 != pieces.end()) {
                            seed = m_compiler.rollingLineSpeed(*(cut + 1), split->right.length(), seed);
                        }
                        initialVelocityFraction = std::min(initialVelocityFraction, std::max(0.01, seed / split->velocityLimit));
                    }
                    if (spatialLine && suffixDuration() < initialProofDuration(split->velocityLimit)) {
                        // A short nominal horizon can contain thousands of timing
                        // pieces. Try the smaller side first, including late cuts.
                        prefixFirst = candidate.prefixPieces < m_windowTimingPieces + 1 - candidate.prefixPieces;
                        const auto addLength = [](double length, const auto &piece) { return length + piece.length(); };
                        const auto prefixLength = std::accumulate(pieces.begin(), cut, 0.0, addLength) + split->left.length();
                        const auto suffixLength = std::accumulate(cut + 1, pieces.end(), split->right.length(), addLength);
                        const auto entry = m_continuousBoundary.velocity.length();

                        while (initialVelocityFraction >= 0.02) {
                            const auto speed = split->velocityLimit * initialVelocityFraction;
                            const auto approach = 0.5 * (entry + speed) * initialProofDuration(std::max(0.0, speed - entry));
                            const auto stop = 0.5 * speed * initialProofDuration(speed);
                            if (approach <= prefixLength && stop <= suffixLength) {
                                break;
                            }
                            initialVelocityFraction *= 0.5;
                        }
                    }

                    for (unsigned attempt = 0; attempt < 6; ++attempt) {
                        m_compiler.checkCancellation();
                        const auto velocityFraction = initialVelocityFraction * std::pow(0.5, attempt);
                        const auto velocity = split->velocityLimit * velocityFraction;
                        if (velocity < split->velocityLimit * 0.01) {
                            break;
                        }

                        ++m_diagnostics.rollingBoundaryCandidates;
                        const FailedPrefix key{candidate.piece, candidate.distance, velocity};
                        if (std::ranges::find(previousFailures, key) != previousFailures.end()) {
                            ++m_diagnostics.rollingPrefixCacheHits;
                            m_failedPrefixes.push_back(key);
                            continue;
                        }

                        const MotionState boundary{
                            split->unitBoundary.position,
                            scalePosition(split->unitBoundary.velocity, velocity),
                            scalePosition(split->unitBoundary.acceleration, velocity * velocity),
                        };
                        auto prefixPlanner = m_compiler;
                        std::unique_ptr<ContinuousTrajectoryPlan> plan;
                        const auto compilePrefix = [&] {
                            if (!prefix) {
                                prefix = split->prefix();
                            }
                            setPlanningActivity(std::format(
                                "compiling prepared G64 prefix: candidate_piece={} attempt={} commands={} pieces={} nominal={:.3f}s",
                                candidate.piece, attempt, prefix->commands.size(), prefix->pieces.size(), prefix->diagnostics.nominalDuration));
                            auto result = prefixPlanner.compileContinuous(*prefix, blendScale, m_continuousBoundary, boundary);
                            const auto &stats = prefixPlanner.lastTimeLawDiagnostics();
                            accumulate(m_diagnostics.timeLaw, stats);
                            accumulate(m_diagnostics.rollingPrefixProbeTimeLaw, stats);
                            if (result && *result) {
                                auto checked = verifyRoute(**result, *prefix, routeEntry, false);
                                if (!checked) {
                                    result = std::unexpected(checked.error());
                                } else if (!continuousSeam(emittedExit(**result), boundary)) {
                                    result = std::unexpected("discontinuous emitted prefix exit");
                                }
                            }
                            if (!result || !*result) {
                                ++m_diagnostics.rollingPrefixProbeFailures;
                                m_diagnostics.failedRollingProbes += stats.compilation;
                                m_lastRollingFailure = result ? "prefix: empty plan" : "prefix: " + result.error();
                                m_failedPrefixes.push_back(key);

                                return false;
                            }
                            plan = std::move(*result);

                            return true;
                        };
                        std::optional<StopSection> shortProof;
                        StopSection *winningProof = nullptr;
                        std::unique_ptr<ContinuousTrajectoryPlan> stop;
                        const auto proveStop = [&] {
                            if (!suffix) {
                                suffix = split->suffix();
                            }
                            const auto target = initialProofDuration(velocity);
                            shortProof = suffixStopFeasibilityPrefix(*suffix, target);
                            const auto &proof = shortProof->geometry;
                            setPlanningActivity(std::format(
                                "proving prepared G64 suffix: candidate_piece={} attempt={} commands={} pieces={} nominal={:.3f}s retained_nominal={:.3f}s",
                                candidate.piece, attempt, proof.commands.size(), proof.pieces.size(),
                                proof.diagnostics.nominalDuration, suffix->diagnostics.nominalDuration));
                            stop = proveSuffixStop(proof, boundary, blendScale);
                            if (stop) {
                                winningProof = &*shortProof;

                                return true;
                            }

                            // Retry the original horizon before reducing the cut speed.
                            const auto horizon = m_compiler.limits().lookaheadDuration;
                            if (target >= horizon || proof.diagnostics.nominalDuration >= suffix->diagnostics.nominalDuration) {
                                return false;
                            }
                            if (!longerProof) {
                                longerProof = suffixStopFeasibilityPrefix(*suffix, horizon);
                            }

                            winningProof = &*longerProof;
                            stop = proveSuffixStop(longerProof->geometry, boundary, blendScale);

                            return stop != nullptr;
                        };

                        const bool feasible = prefixFirst ? compilePrefix() && proveStop() : proveStop() && compilePrefix();
                        if (!feasible) {
                            continue;
                        }

                        const auto exit = emittedExit(*plan);
                        if (!continuousSeam(exit, executionSpanStart(stop->chunks.front().normalMotion[0]))) {
                            m_lastRollingFailure = "discontinuous prefix to stop seam";
                            continue;
                        }
                        const auto stopIds = prefixPlanner.nextRouteIds();
                        if (!prefixPlanner.assignAlternativeIds(*stop)) {
                            return std::unexpected("alternative trajectory identifier exhausted");
                        }
                        if (!validReferences(*plan, *prefix, normalIds, false)
                                || !validReferences(*stop, winningProof->geometry, stopIds, true)) {
                            m_lastRollingFailure = "invalid rolling window references";
                            continue;
                        }

                        OnPathStop alternative;
                        alternative.diagnostics = {stop->timeLaw.compilation, stop->spatial, stop->correctionPasses};
                        alternative.rest = stop->chunks.back().branchState;
                        alternative.remainder = winningProof->remainder(*suffix);
                        alternative.geometry = std::move(winningProof->geometry);
                        alternative.chunks = std::move(stop->chunks);
                        alternative.completesThrough = std::move(stop->completesThrough);
                        alternative.activations = std::move(stop->activations);
                        auto finalized = finalize(std::move(plan), preparedInputs(*prefix), std::move(alternative));
                        m_movingPredecessor = finalized->window->id;
                        m_emittedExit = exit;
                        m_failedPrefixes.clear();
                        m_compiler = std::move(prefixPlanner);
                        m_continuousBoundary = boundary;
                        m_lastRollingVelocityFraction = velocityFraction;
                        m_preparedWindow = std::move(suffix);
                        m_windowTimingPieces = preparedTimingPieceCount(*m_preparedWindow);
                        m_lastRollingFailure.clear();
                        retainPreparedInputs(*m_preparedWindow);
                        m_planningActivity.clear();

                        return finalized;
                    }
                }

                if (!allowTerminalStop || retryTarget) {
                    const auto planningSeconds=std::chrono::duration<double>(
                        std::chrono::steady_clock::now()-started).count();
                    m_diagnostics.totalPlanningSeconds+=planningSeconds;
                    m_diagnostics.rollingSearchSeconds+=planningSeconds;
                    m_planningActivity.clear();
                    return std::unique_ptr<PlannedExecution>{};
                }

                auto inputs=preparedInputs(*m_preparedWindow);
                setPlanningActivity(std::format(
                    "terminal-compiling prepared G64: commands={} pieces={} nominal={:.3f}s",
                    m_preparedWindow->commands.size(),m_preparedWindow->pieces.size(),
                    m_preparedWindow->diagnostics.nominalDuration));
                auto terminalPlanner = m_compiler;
                auto continuous = terminalPlanner.compileContinuous(*m_preparedWindow, blendScale,
                    m_continuousBoundary,std::nullopt);
                accumulate(m_diagnostics.timeLaw, terminalPlanner.lastTimeLawDiagnostics());
                if(!continuous) return std::unexpected(std::format(
                    "fatal prepared continuous-motion compilation failure: {}; cause: {}",
                    context,continuous.error()));
                if (auto checked = verifyRoute(**continuous, *m_preparedWindow, routeEntry, true); !checked) {
                    return std::unexpected(std::format("terminal window verification failed: {}: {}", context, checked.error()));
                }
                if (!validReferences(**continuous, *m_preparedWindow, normalIds, true)) {
                    return std::unexpected("invalid terminal window references");
                }
                const auto terminal = (*continuous)->chunks.back().branchState;
                auto finalized = finalize(std::move(*continuous), std::move(inputs), std::nullopt);
                m_compiler = std::move(terminalPlanner);
                m_window.clear();
                m_failedPrefixes.clear();
                m_preparedWindow.reset();
                m_windowTimingPieces = 0;
                m_preparedChain.reset();
                m_preparedChainEnded = false;
                m_continuousBoundary = terminal;
                m_movingPredecessor.reset();
                m_emittedExit.reset();
                m_planningActivity.clear();

                return finalized;
            }

            return std::unexpected(
                "continuous motion requires prepared geometry");
       }

    public:
        bool shouldPlanImmediately() const {
            return m_preparedChainEnded || (!m_window.empty()
                && !isContinuousMotion(m_window.front().command, m_window.front().metadata.pathMode));
        }
    };
}
