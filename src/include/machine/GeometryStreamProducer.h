#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <concepts>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <ranges>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "evaluator/InterpreterSession.h"
#include "machine/OwningSpscChannel.h"
#include "machine/PreparedGeometry.h"

namespace ngc {
    inline constexpr std::size_t PREPARED_GEOMETRY_QUEUE_CAPACITY = 64;
    inline constexpr std::size_t GEOMETRY_FEEDBACK_QUEUE_CAPACITY = 16;

    using PreparedForwardMessage = std::unique_ptr<PreparedStreamMessage>;
    using PreparedFeedbackMessage = std::unique_ptr<const GeometryFeedback>;
    using PreparedGeometryForwardChannel =
        OwningSpscChannel<PreparedForwardMessage, PREPARED_GEOMETRY_QUEUE_CAPACITY>;
    using GeometryFeedbackChannel =
        OwningSpscChannel<PreparedFeedbackMessage, GEOMETRY_FEEDBACK_QUEUE_CAPACITY>;

    struct GeometryStreamPolicy {
        double publishNominalDuration = 0.25;
        spline_detail::SplineFitSolver splineFitSolver =
            spline_detail::continuousSplineFitSolver();
        spline_detail::SplineVelocityLimits splineVelocityLimits;
    };

    struct GeometryStreamDiagnostics {
        std::uint64_t messagesPublished = 0;
        std::uint64_t slicesPublished = 0;
        std::uint64_t standaloneCommandsPublished = 0;
        std::uint64_t continuousEndsPublished = 0;
        std::size_t forwardQueueHighWater = 0;
        std::size_t maximumPreparedPieces = 0;
        double maximumSliceNominalDuration = 0.0;
        double preparedSeconds = 0.0;
        double preparationSeconds = 0.0;
        std::size_t retainedSourceHighWater = 0;
        std::string lastFailure;
    };

    // Owns all calls into the active interpreter and the shared prepared-
    // geometry builder. It publishes only immutable NRT messages; the backend
    // is intentionally not visible from this class.
    class GeometryStreamProducer {
        InterpreterSession &m_session;
        PreparedGeometryForwardChannel &m_forward;
        GeometryFeedbackChannel &m_feedback;
        std::atomic<bool> &m_cancelled;
        GeometryStreamPolicy m_policy;
        GeometryStreamDiagnostics m_diagnostics;
        GeometryEpoch m_epoch = 0;
        GeometrySequence m_sequence = 1;
        PreparedCommandId m_nextCommand = 1;
        PreparedPieceId m_nextPiece = 1;
        ContinuousChainId m_nextChain = 1;
        SynchronizationFenceId m_nextFence = 1;
        ProgramPauseId m_nextPause = 1;
        std::optional<ProbeMove> m_pendingProbe;
        std::optional<SynchronizationFenceId> m_pendingSynchronization;
        std::vector<BlockExecution> m_activeBlocks;
        std::vector<PreparedCommandRecord> m_continuous;
        std::map<PreparedCommandId, PreparedCommandRecord> m_commandRecords;
        std::vector<PreparedPathPiece> m_pendingPieces;
        double m_pendingDuration = 0.0;
        std::size_t m_pendingTimingPieces = 0;
        std::set<PreparedCommandId> m_activatedCommands;
        // A short anchor is shared at its midpoint. Keep a suffix for the next fit.
        static constexpr std::size_t reconstructionWindow = 192;
        static constexpr std::size_t overlapCandidates = 32;
        bool m_incomingReplacement = false;
        std::optional<double> m_continuousScale;
        std::optional<TrajectoryCommandPresentation> m_continuousPresentation;
        std::optional<ExecutablePathMode> m_geometryPathMode;
        double m_unpreparedExactStopDuration = 0.0;
        ContinuousChainId m_chain = 0;

        static bool samePosition(const position_t &left, const position_t &right) {
            return (left - right).length() <= 1e-12;
        }

        static bool preparedMotion(const PreparedCommandRecord &record) {
            return std::visit([](const auto &command) {
                using T = std::decay_t<decltype(command)>;
                return std::same_as<T, MoveLine> || std::same_as<T, MoveArc>;
            }, record.command);
        }

        bool publish(PreparedStreamMessage message) {
            auto value = std::make_unique<PreparedStreamMessage>(std::move(message));
            if(!m_forward.waitPush(std::move(value), [&] { return m_cancelled.load(std::memory_order_acquire); }))
                return false;
            ++m_diagnostics.messagesPublished;
            m_diagnostics.forwardQueueHighWater = std::max(m_diagnostics.forwardQueueHighWater,
                m_forward.size());
            return true;
        }

        bool failPreparation(std::string error) {
            m_diagnostics.lastFailure = std::move(error);
            publish(PreparedFailure{m_epoch, m_sequence++, m_diagnostics.lastFailure});
            m_cancelled.store(true, std::memory_order_release);
            return false;
        }

        void tag(PreparedPathPiece &piece) {
            piece.id = m_nextPiece++;
        }

        static double sourceLength(const PreparedCommandRecord &record) {
            return std::visit([](const auto &command) {
                using T = std::decay_t<decltype(command)>;
                if constexpr(std::same_as<T, MoveLine>)
                    return (command.to() - command.from()).length();
                else if constexpr(std::same_as<T, MoveArc>)
                    return simulation_detail::pathLength(command);
                else return 0.0;
            }, record.command);
        }

        bool isLongSource(const PreparedCommandRecord &record) const {
            return sourceLength(record) > 6.0 * m_continuousScale.value_or(0.001);
        }

        void appendPending(PreparedPathPiece piece) {
            tag(piece);
            if(piece.programmedFeed > 0.0)
                m_pendingDuration += piece.length() / piece.programmedFeed;
            m_pendingTimingPieces += piece.timingPieceCount();
            m_pendingPieces.push_back(std::move(piece));
        }

        void pruneCommandRecords() {
            std::set<PreparedCommandId> retained;
            for(const auto &command : m_continuous) retained.insert(command.id);
            for(const auto &piece : m_pendingPieces) {
                retained.insert(piece.primaryCommand);
                for(const auto &station:piece.activationStations)
                    retained.insert(station.command);
                retained.insert(piece.sourceCommands.begin(), piece.sourceCommands.end());
            }
            std::erase_if(m_commandRecords, [&](const auto &entry) {
                if (retained.contains(entry.first)) {
                    return false;
                }
                m_activatedCommands.erase(entry.first);
                return true;
            });
        }

        bool publishPending() {
            if(m_pendingPieces.empty()) return true;
            PreparedGeometrySlice slice;
            slice.epoch = m_epoch;
            slice.sequence = m_sequence++;
            slice.chain = m_chain;
            slice.nominalDuration = m_pendingDuration;
            slice.pieces = std::move(m_pendingPieces);

            std::set<PreparedCommandId> referenced;
            for(const auto &piece : slice.pieces) {
                referenced.insert(piece.primaryCommand);
                for(const auto &station:piece.activationStations)
                    referenced.insert(station.command);
                referenced.insert(piece.sourceCommands.begin(), piece.sourceCommands.end());
            }
            for(const auto id : referenced) {
                const auto found = m_commandRecords.find(id);
                if(found == m_commandRecords.end())
                    throw std::runtime_error(std::format(
                        "prepared geometry references missing command {}", id));
                auto copy = found->second;
                copy.presentationActivation = m_activatedCommands.insert(id).second;
                slice.commands.push_back(std::move(copy));
            }

            m_diagnostics.preparedSeconds += slice.nominalDuration;
            m_diagnostics.maximumSliceNominalDuration = std::max(
                m_diagnostics.maximumSliceNominalDuration, slice.nominalDuration);
            m_diagnostics.maximumPreparedPieces = std::max(
                m_diagnostics.maximumPreparedPieces, slice.pieces.size());
            if(!publish(std::move(slice))) return false;
            ++m_diagnostics.slicesPublished;
            m_pendingPieces.clear();
            m_pendingDuration = 0.0;
            m_pendingTimingPieces = 0;
            pruneCommandRecords();
            return true;
        }

        std::expected<PreparedContinuousGeometry, std::string> prepareWindow(
                const bool deferFinalRetainedSection = false, const std::size_t count = std::dynamic_extent) {
            const auto started = std::chrono::steady_clock::now();
            position_t start{};
            if(const auto value = motionStart(m_continuous.front().command)) start = *value;
            const GeometryPreparationEffort effort{
                .certifySourceTube = false,
                .generateSamples = true,
                .lengthTableIntervalsPerKnotSpan = 32,
                .splineFitSolver = m_policy.splineFitSolver,
                .splineVelocityLimits = m_policy.splineVelocityLimits };
            const auto records = std::span{m_continuous};
            auto prepared = m_geometryPathMode == ExecutablePathMode::ExactStop
                ? prepareExactStopGeometry(m_continuous, start, effort)
                : prepareContinuousGeometry(count == std::dynamic_extent ? records : records.first(count),
                    m_continuousScale.value_or(0.001), start, effort,
                    ContinuousGeometryBoundaries{
                        .incomingReplacement = m_incomingReplacement,
                        .deferFinalRetainedSection = deferFinalRetainedSection });
            m_diagnostics.retainedSourceHighWater = std::max(
                m_diagnostics.retainedSourceHighWater, m_continuous.size());
            m_diagnostics.preparationSeconds += std::chrono::duration<double>(
                std::chrono::steady_clock::now() - started).count();
            return prepared;
        }

        std::size_t selectShortAnchor() const {
            // Prefer a straight neighborhood so the fixed endpoint derivatives
            // impose little additional curvature on the two reconstructions.
            const auto direction = [&](const std::size_t index) {
                const auto &command = m_continuous[index].command;
                const auto delta = *motionEnd(command) - *motionStart(command);
                const auto length = delta.length();
                return length > 0.0 ? position_t{delta.x / length, delta.y / length, delta.z / length,
                    delta.a / length, delta.b / length, delta.c / length} : position_t{};
            };
            auto best = reconstructionWindow - overlapCandidates;
            auto bestTurn = std::numeric_limits<double>::infinity();
            for (auto i = best; i + 1 < reconstructionWindow; ++i) {
                const auto tangent = direction(i);
                const auto turn = (direction(i - 1) - tangent).length() + (direction(i + 1) - tangent).length();
                if (turn < bestTurn) {
                    best = i;
                    bestTurn = turn;
                }
            }

            return best;
        }

        bool prepareThroughAnchor(const std::size_t anchor, const bool boundedCut) {
            auto prepared = prepareWindow(true, anchor + 1);
            if (!prepared) {
                return failPreparation(prepared.error());
            }

            if (prepared->pieces.empty()) {
                throw std::runtime_error("incremental geometry window produced no finalized pieces");
            }
            const auto outgoing = prepared->pieces.size() - 1;
            if (prepared->pieces.back().kind != PreparedPieceKind::JunctionBlend
                && prepared->pieces.back().kind != PreparedPieceKind::ClusterSpline) {
                throw std::runtime_error("incremental geometry window has no outgoing replacement before its anchor");
            }

            for (std::size_t index = 0; index < outgoing; ++index) {
                appendPending(std::move(prepared->pieces[index]));
            }
            // Dense, fast paths can accumulate thousands of pieces in a fraction
            // of a second. Publish at an anchor without changing the prepared curves.
            constexpr std::size_t PUBLISH_TIMING_PIECES = 128;
            if ((m_pendingDuration >= m_policy.publishNominalDuration || m_pendingTimingPieces >= PUBLISH_TIMING_PIECES)
                && !publishPending()) {
                return false;
            }
            appendPending(std::move(prepared->pieces[outgoing]));

            m_continuous.erase(m_continuous.begin(), m_continuous.begin() + anchor);
            if (boundedCut && !publishPending()) {
                return false;
            }
            m_incomingReplacement = true;
            pruneCommandRecords();
            return true;
        }

        bool flushContinuous() {
            if(!m_continuous.empty()) {
                auto prepared = prepareWindow();
                if(!prepared) return failPreparation(prepared.error());
                for(auto &piece : prepared->pieces)
                    appendPending(std::move(piece));
                if(!publishPending()) return false;
                m_continuous.clear();
                m_commandRecords.clear();
                m_activatedCommands.clear();
                m_incomingReplacement = false;
                m_unpreparedExactStopDuration = 0.0;
            }
            if(m_chain == 0) return true;
            m_continuousScale.reset();
            m_continuousPresentation.reset();
            m_geometryPathMode.reset();
            if(!publish(PreparedContinuousEnd{m_epoch, m_sequence++, m_chain})) return false;
            ++m_diagnostics.continuousEndsPublished;
            m_chain = 0;
            m_commandRecords.clear();
            m_activatedCommands.clear();
            m_unpreparedExactStopDuration = 0.0;
            return true;
        }

        bool waitForFeedback(const auto predicate) {
            while(!m_cancelled.load(std::memory_order_acquire)) {
                PreparedFeedbackMessage feedback;
                if(!m_feedback.waitPop(feedback, [&] { return m_cancelled.load(std::memory_order_acquire); }))
                    return false;
                const auto &value = *feedback;
                if(predicate(value)) return true;
                m_diagnostics.lastFailure = "geometry feedback did not match the pending barrier";
                m_cancelled.store(true, std::memory_order_release);
                return false;
            }
            return false;
        }

        TrajectoryCommandPresentation capturePresentation() const {
            return captureMachinePresentation(
                m_session.machine(), m_activeBlocks);
        }

        PreparedCommandRecord makeRecord(MachineCommand command) {
            PreparedCommandRecord result;
            result.id = m_nextCommand++;
            result.command = std::move(command);
            result.metadata.pathMode = m_session.machine().state().modePath == GCPath::G64
                ? ExecutablePathMode::Continuous : ExecutablePathMode::ExactStop;
            result.metadata.pathTolerance = m_session.machine().pathTolerance();
            result.presentation = capturePresentation();
            return result;
        }

        bool publishStandalone(PreparedCommandRecord record) {
            PreparedStandaloneCommand standalone;
            standalone.epoch = m_epoch;
            standalone.sequence = m_sequence++;
            standalone.command = std::move(record);
            standalone.displayGeometry = prepareDisplayCurve(standalone.command.command);
            if(!publish(std::move(standalone))) return false;
            ++m_diagnostics.standaloneCommandsPublished;
            return true;
        }

        bool processCommand(MachineCommand command) {
            if(const auto *line = std::get_if<MoveLine>(&command);
               line && (line->to() - line->from()).length() == 0.0) {
                // A modal coordinate block may resolve to the current
                // canonical position. It is valid interpreter input but does
                // not define a source entity for prepared geometry or timing.
                return true;
            }
            auto record = makeRecord(std::move(command));
            if(preparedMotion(record)) {
                const auto pathMode = isContinuousMotion(record.command, record.metadata.pathMode)
                    ? ExecutablePathMode::Continuous : ExecutablePathMode::ExactStop;
                // The modal G64 state is not sufficient to classify executable
                // motion. Rapids, explicit G53 moves, and other protected
                // motion remain exact stops even while G64 is modal.
                record.metadata.pathMode = pathMode;
                if(m_geometryPathMode && *m_geometryPathMode != pathMode
                   && !flushContinuous())
                    return false;
                if(!m_geometryPathMode) m_geometryPathMode = pathMode;
                if(pathMode == ExecutablePathMode::ExactStop) {
                    if(m_chain == 0) m_chain = m_nextChain++;
                    m_commandRecords.insert_or_assign(record.id, record);
                    const auto duration = std::visit([&](const auto &value) {
                        using T = std::decay_t<decltype(value)>;
                        if constexpr(std::same_as<T, MoveLine>)
                            return value.speed() > 0.0
                                ? sourceLength(record) / (value.speed() / 60.0) : 0.0;
                        else if constexpr(std::same_as<T, MoveArc>)
                            return value.speed() > 0.0
                                ? sourceLength(record) / (value.speed() / 60.0) : 0.0;
                        else return 0.0;
                    }, record.command);
                    m_unpreparedExactStopDuration += duration;
                    m_continuous.push_back(std::move(record));
                    m_diagnostics.retainedSourceHighWater = std::max(
                        m_diagnostics.retainedSourceHighWater, m_continuous.size());
                    if(m_unpreparedExactStopDuration >= m_policy.publishNominalDuration) {
                        auto prepared = prepareWindow();
                        if(!prepared) return failPreparation(prepared.error());
                        for(auto &piece : prepared->pieces)
                            appendPending(std::move(piece));
                        if(!publishPending()) return false;
                        m_continuous.clear();
                        m_unpreparedExactStopDuration = 0.0;
                        pruneCommandRecords();
                    }
                    return true;
                }
                const auto scale = record.metadata.pathTolerance.value_or(0.001);
                const auto compatible = !m_continuous.empty()
                    &&m_continuousScale && std::abs(*m_continuousScale - scale) <= 0.0
                    &&m_continuousPresentation && sameProtectedTrajectoryPresentation(
                        *m_continuousPresentation, record.presentation)
                    &&motionEnd(m_continuous.back().command)
                    &&motionStart(record.command)
                    &&samePosition(*motionEnd(m_continuous.back().command),
                                   *motionStart(record.command));
                if(!compatible && !m_continuous.empty()
                   &&!flushContinuous()) return false;
                if(m_continuous.empty() && m_chain == 0) {
                    m_chain = m_nextChain++;
                    m_continuousScale = scale;
                    m_continuousPresentation = record.presentation;
                } else if(m_continuous.empty()) {
                    m_continuousScale = scale;
                    m_continuousPresentation = record.presentation;
                }
                m_commandRecords.insert_or_assign(record.id, record);
                const auto longSource = isLongSource(record);
                m_continuous.push_back(std::move(record));
                m_diagnostics.retainedSourceHighWater = std::max(
                    m_diagnostics.retainedSourceHighWater, m_continuous.size());
                if (longSource && m_continuous.size() > 1) {
                    return prepareThroughAnchor(m_continuous.size() - 1, false);
                }
                if (m_continuous.size() == reconstructionWindow) {
                    return prepareThroughAnchor(selectShortAnchor(), true);
                }
                return true;
            }
            if(!flushContinuous()) return false;
            if(!publishStandalone(std::move(record))) return false;
            return true;
        }

    public:
        GeometryStreamProducer(InterpreterSession &session,
                               PreparedGeometryForwardChannel &forward,
                               GeometryFeedbackChannel &feedback,
                               std::atomic<bool> &cancelled,
                               GeometryStreamPolicy policy = {})
            : m_session(session), m_forward(forward), m_feedback(feedback),
              m_cancelled(cancelled), m_policy(policy) { }

        GeometryStreamProducer(const GeometryStreamProducer &) = delete;
        GeometryStreamProducer &operator=(const GeometryStreamProducer &) = delete;

        bool run(const GeometryEpoch epoch) {
            m_epoch = epoch;
            m_sequence = 1;
            try {
                for(;;) {
                    if(m_cancelled.load(std::memory_order_acquire)) return false;
                    const auto event = m_session.nextWithBlocks([](const auto &callback) { callback(); });
                    if(const auto *lifecycle = std::get_if<InterpreterBlockLifecycle>(&event)) {
                        if(lifecycle->phase == BlockLifecyclePhase::Entered)
                            m_activeBlocks.push_back(lifecycle->block);
                        else if(const auto found = std::ranges::find_if(m_activeBlocks,
                                [&](const auto &block) { return block.id == lifecycle->block.id; });
                                found != m_activeBlocks.end()) m_activeBlocks.erase(found);
                        if(!publish(PreparedBlockLifecycleMessage{m_epoch, m_sequence++, *lifecycle, m_nextCommand - 1})) return false;
                    } else if(const auto *command = std::get_if<MachineCommand>(&event)) {
                        if(const auto *probe = std::get_if<ProbeMove>(command)) {
                            if(!flushContinuous()) return false;
                            if(!publishStandalone(makeRecord(*command))) return false;
                            if(!publish(PreparedProbeFence{m_epoch, m_sequence++, probe->id()})) return false;
                            m_pendingProbe = *probe;
                            if(!waitForFeedback([&](const GeometryFeedback &feedback) {
                                const auto *result = std::get_if<DeliverProbeResult>(&feedback);
                                if(!result || result->epoch != m_epoch || result->result.id != probe->id())
                                    return false;
                                m_session.provideProbeResult(result->result);
                                return true;
                            })) return false;
                        } else if(!processCommand(*command)) return false;
                    } else if(std::holds_alternative<InterpreterWaitingForSynchronization>(event)) {
                        if(!flushContinuous()) return false;
                        const auto fence = m_nextFence++;
                        if(!publish(PreparedSynchronizationFence{m_epoch, m_sequence++, fence})) return false;
                        m_pendingSynchronization = fence;
                        if(!waitForFeedback([&](const GeometryFeedback &feedback) {
                            const auto *release = std::get_if<ReleaseSynchronization>(&feedback);
                            return release && release->epoch == m_epoch && release->fence == fence;
                        })) return false;
                        m_session.provideSynchronization();
                        m_pendingSynchronization.reset();
                    } else if (std::holds_alternative<InterpreterWaitingForProgramResume>(event)) {
                        if (!flushContinuous()) {
                            return false;
                        }
                        const auto pause = m_nextPause++;
                        if (!publish(PreparedProgramPause {
                                m_epoch, m_sequence++, pause
                            })) {
                            return false;
                        }
                        if (!waitForFeedback([&](const GeometryFeedback &feedback) {
                                const auto *resume = std::get_if<ResumeProgram>(&feedback);
                                return resume
                                    && resume->epoch == m_epoch
                                    && resume->pause == pause;
                            })) {
                            return false;
                        }
                        m_session.provideProgramResume();
                    } else if (const auto *status =
                                   std::get_if<InterpreterStatusMessage>(&event)) {
                        if (!publish(PreparedStatusMessage {
                                m_epoch, m_sequence++, *status
                            })) {
                            return false;
                        }
                    } else if (std::holds_alternative<
                                   InterpreterToolChangeModalStateRestored>(event)) {
                        if (!flushContinuous()) {
                            return false;
                        }
                        if (!publish(PreparedPresentationUpdate {
                                m_epoch, m_sequence++, capturePresentation()
                            })) {
                            return false;
                        }
                    } else if(const auto *error = std::get_if<InterpreterError>(&event)) {
                        m_diagnostics.lastFailure = error->message;
                        publish(PreparedFailure{m_epoch, m_sequence++, error->message, true});
                        return false;
                    } else if(std::holds_alternative<InterpreterCompleted>(event)) {
                        if(!flushContinuous()) return false;
                        if(!publish(PreparedProgramEnd{m_epoch, m_sequence++})) return false;
                        return true;
                    } else if(const auto *waiting = std::get_if<InterpreterWaitingForProbe>(&event)) {
                        m_diagnostics.lastFailure = std::format(
                            "probe barrier {} was not preceded by its probe command", waiting->commandId);
                        publish(PreparedFailure{m_epoch, m_sequence++, m_diagnostics.lastFailure});
                        return false;
                    }
                }
            } catch(const std::exception &error) {
                m_diagnostics.lastFailure = error.what();
                publish(PreparedFailure{m_epoch, m_sequence++, m_diagnostics.lastFailure});
                return false;
            }
        }

        void stop() { m_cancelled.store(true, std::memory_order_release); m_forward.notifyAll(); m_feedback.notifyAll(); }
        const GeometryStreamDiagnostics &diagnostics() const { return m_diagnostics; }
    };
}
