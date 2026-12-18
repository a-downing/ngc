#pragma once
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <unistd.h>
#include <sys/resource.h>

namespace bench {
    using Clock = std::chrono::steady_clock;

    inline long now() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
    }

    struct Trace {
        struct Sample {
            long time;
            const char *tag;
            long a;
            long b;
            long c;
        };

        Sample rows[65536];
        std::atomic<unsigned> count{};

        ~Trace() {
            char name[64];
            std::snprintf(name, sizeof(name), "%d.trace", getpid());
            auto file = std::fopen(name, "w");
            if (!file) {
                std::abort();
            }
            for (unsigned i = 0; i < count; ++i) {
                const auto &s = rows[i];
                std::fprintf(file, "%ld %s %ld %ld %ld\n", s.time, s.tag, s.a, s.b, s.c);
            }
            rusage usage{};
            getrusage(RUSAGE_SELF, &usage);
            std::fprintf(file, "%ld rss %ld %ld %ld\n", now(), usage.ru_maxrss,
                usage.ru_utime.tv_sec * 1000000 + usage.ru_utime.tv_usec,
                usage.ru_stime.tv_sec * 1000000 + usage.ru_stime.tv_usec);
            std::fclose(file);
        }
    };

    inline Trace trace;
    inline std::atomic<long> active{};
    inline std::atomic<int> scope{};
    inline std::atomic<bool> ended{};
    inline bool delay = false;

    inline void mark(const char *tag, long a = 0, long b = 0, long c = 0) {
        const auto time = now();
        const auto index = trace.count.fetch_add(1);
        if (index >= 65536) {
            std::abort();
        }
        trace.rows[index] = {time, tag, a, b, c};
    }

    inline void begin(int phase, bool last, long pieces) {
        mark("begin", phase, last, pieces);
        scope = phase;
        ended = last;
        active = now();
    }

    inline void finish() {
        active = 0;
        mark("end");
    }

    template<class Snapshot>
    void observe(const char *label, const Snapshot &s) {
        const auto mode = int(s.demandedMode);
        if (mode == 3 || mode == 4) {
            const bool held = s.state == decltype(s.state)::Held && !s.activeJoints
                && s.commanded.velocity.length() <= 1e-10 && s.commanded.acceleration.length() <= 1e-10
                && (mode == 3 || !s.queuedExecutionItems);
            mark(label, s.acknowledgedDemandGeneration, mode, held);
        }
    }
}
