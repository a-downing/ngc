#pragma once

#include <atomic>
#include <chrono>
#include <thread>
#include <cstdio>
#include "machine/MotionBackend.h"

namespace latency {
    using namespace ngc;
    using Time = long long;
    inline Time now() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    struct Record {
        Time time;
        const char *name;
        unsigned long epoch, generation, mode, id, branch;
        double speed, acceleration, rate;
    };

    inline Record records[8192];
    inline std::atomic<unsigned> count{};
    inline std::atomic<int> solving{}, route{};
    inline thread_local unsigned long recovery{};
    inline bool delay{};

    inline void mark(const char *name, unsigned long epoch = 0, unsigned long generation = 0, unsigned long mode = 0,
            unsigned long id = 0, unsigned long branch = 0, double speed = 0, double acceleration = 0, double rate = 0) {
        const auto time = now();
        const auto slot = count.fetch_add(1, std::memory_order_relaxed);
        if (slot < std::size(records)) {
            records[slot] = {time, name, epoch, generation, mode, id, branch, speed, acceleration, rate};
        }
    }

    inline void demand(const char *name, const ExecutorDemand &d) {
        mark(name, d.epoch, d.generation, unsigned(d.mode));
    }

    inline void sample(const char *name, const ExecutionSnapshot &s) {
        mark(name, s.epoch, s.acknowledgedDemandGeneration, unsigned(s.demandedMode), s.activeChunk, s.lastBranch,
            s.commanded.velocity.length(), s.commanded.acceleration.length(), s.executionRate);
    }

    struct Observer {
        DemandGeneration seen{}, held{};
        void observe(const ExecutionSnapshot &s, const char *ack, const char *rest) {
            if (!s.demandAccepted || (s.demandedMode != ExecutorDemandMode::FeedHold && s.demandedMode != ExecutorDemandMode::Stop)) {
                return;
            }
            if (seen != s.acknowledgedDemandGeneration) {
                seen = s.acknowledgedDemandGeneration;
                sample(ack, s);
            }
            if (held != seen && s.state == BackendState::Held && !s.activeJoints && s.commanded.velocity.length() <= 1e-10
                    && s.commanded.acceleration.length() <= 1e-10 && (s.demandedMode == ExecutorDemandMode::FeedHold || !s.queuedExecutionItems)) {
                held = seen;
                sample(rest, s);
            }
        }
    };

    // Called after the corresponding writers quiesce.
    inline void dump() {
        if (count > std::size(records)) {
            std::fprintf(stderr, "OVERFLOW\n");
        }
        for (unsigned i = 0; i < count && i < std::size(records); ++i) {
            const auto &r = records[i];
            std::fprintf(stderr, "L %lld %s %lu %lu %lu %lu %lu %.10g %.10g %.10g\n", r.time, r.name, r.epoch,
                r.generation, r.mode, r.id, r.branch, r.speed, r.acceleration, r.rate);
        }
    }
}
