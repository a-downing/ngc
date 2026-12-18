#pragma once

#include <stdexcept>

#include "machine/PreparedTrajectoryExecutionDriver.h"

namespace ngc::test {
    // Drive the real session-side protocol with an explicit test clock or IPC.
    struct WindowTestProgram {
        MotionBackend &backend;
        ExecutorDemandController demand;
        PreparedGeometryForwardChannel forward;
        GeometryFeedbackChannel feedback;
        std::atomic<bool> cancelled{false};
        PreparedTrajectoryExecutionDriver driver;
        ExecutionSnapshot snapshot{};
        GeometrySequence sequence = 0;
        unsigned entered = 0;
        PreparedCommandId activated = 0;
        PreparedCommandId completed = 0;
        std::vector<ExecutionEvent> events;
        std::vector<ExecutionMarkerId> markers;
        std::vector<ChunkId> chunks;
        EpochId epoch;

        WindowTestProgram(MotionBackend &endpoint, EpochId id, position_t origin = {}, TrajectoryLimits limits = {})
            : backend(endpoint), demand(endpoint), driver(endpoint, demand, forward, feedback, cancelled, limits), epoch(id) {
            if (!driver.begin(epoch, origin)) {
                throw std::runtime_error("test epoch registration failed");
            }
        }

        void send(auto message) {
            message.epoch = epoch;
            message.sequence = ++sequence;
            if (!forward.tryPush(std::make_unique<PreparedStreamMessage>(std::move(message)))) {
                throw std::runtime_error("test stream full");
            }
        }

        void command(MachineCommand value) {
            PreparedCommandRecord record;
            record.command = std::move(value);
            record.id = sequence + 1;
            send(PreparedStandaloneCommand{.command = std::move(record), .displayGeometry = {}});
        }

        void line(double from, double to, double feed = 60) {
            command(MoveLine{{from, 0, 0, 0, 0, 0}, {to, 0, 0, 0, 0, 0}, feed});
        }

        void request(ExecutorDemandMode mode) {
            if (!demand.request(epoch, mode)) {
                throw std::runtime_error("test demand rejected");
            }
        }

        void service() {
            backend.tryTakeSnapshot(snapshot);
            driver.serviceBackend([&](const ExecutionEvent &event) { events.push_back(event); }, [&](const SelectedExecutionEffect &effect) {
                if (effect.entered) {
                    ++entered;
                    chunks.push_back(effect.entered->id);
                    for (const auto &marker : effect.entered->markers) {
                        markers.push_back(marker.id);
                    }
                }
                if (effect.activated) {
                    if (effect.activated != ++activated) {
                        throw std::runtime_error("wrong activation order");
                    }
                }
                if (effect.completed) {
                    if (effect.completed <= completed || effect.completed > activated) {
                        throw std::runtime_error("invalid completion credit");
                    }
                    completed = effect.completed;
                }
            });
            if (driver.error()) {
                throw std::runtime_error(*driver.error());
            }
            if (!driver.epochFence() && demand.mode() == ExecutorDemandMode::Run) {
                for (unsigned i = 0; i < 64; ++i) {
                    if (!driver.pumpOne([](const auto &, const auto &) {
                        throw std::runtime_error("unexpected service publication");
                    })) {
                        break;
                    }
                }
                if (driver.state() == PreparedDriverState::Completed) {
                    request(ExecutorDemandMode::Idle);
                }
            }
        }

        bool settled() const {
            return driver.epochDrained() && snapshot.acknowledgedDemandGeneration == demand.lastGeneration()
                && snapshot.demandAccepted && snapshot.state == BackendState::Held && snapshot.epoch == epoch
                && snapshot.commanded.velocity.length() == 0 && snapshot.commanded.acceleration.length() == 0;
        }
    };

    inline TriggeredMove serviceProbe(EpochId epoch, ChunkId id, double target = 1) {
        TriggeredMove move;
        move.epoch = epoch;
        move.id = move.branch = move.moveId = id;
        move.target.x = target;
        move.limits.velocity.x = 1;
        move.limits.acceleration.x = 4;
        move.limits.jerk.x = 10;

        return move;
    }
}
