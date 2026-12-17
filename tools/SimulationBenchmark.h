#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <print>
#include "machine/MotionBackend.h"

// Only in the isolated Simulation diagnostic. One program per process.
// The planning thread and servo thread own disjoint accumulators until join.
namespace ngc::benchmark {
    using Clock = std::chrono::steady_clock;
    inline Clock::time_point start;

    inline double elapsed(Clock::time_point from = start) {
        return std::chrono::duration<double>(Clock::now() - from).count();
    }

    struct Route {
        std::uint64_t chunks = 0;
        std::uint64_t spans = 0;
        std::uint64_t markers = 0;
        double seconds = 0;

        void add(const PlanChunk &chunk) {
            ++chunks;
            spans += chunk.normalMotion.size;
            markers += chunk.markers.size;
            for (const auto &span : chunk.normalMotion) {
                seconds += span.duration;
            }
        }

        void report(const char *name) const {
            std::println("METRIC {}Chunks={} {}Spans={} {}Markers={} {}Seconds={}",
                name, chunks, name, spans, name, markers, name, seconds);
        }
    };

    struct Planning {
        Route normal, alternative, published, committedAlternative;
        std::uint64_t verified = 0, unsuccessful = 0, fingerprint = 0;
        std::uint64_t peakChunks = 0, peakMarkers = 0;
        double successfulSeconds = 0, unsuccessfulSeconds = 0, maximumSolve = 0;
        double firstVerified = 0, firstPublication = 0, obsoleteSeconds = 0, lastSolve = 0;
        double minimumShared = 0;

        template<class Result>
        void solve(const Result &result, double seconds) {
            if (result && *result && !(*result)->window) {
                return;
            }
            lastSolve = seconds;
            maximumSolve = std::max(maximumSolve, seconds);
            if (!result || !*result) {
                ++unsuccessful;
                unsuccessfulSeconds += seconds;
                return;
            }
            if (!verified++) {
                firstVerified = elapsed();
            }
            successfulSeconds += seconds;
            const auto chunks = normal.chunks + alternative.chunks;
            const auto markers = normal.markers + alternative.markers;
            for (const auto &item : (*result)->items) {
                normal.add(std::get<PlanChunk>(item));
            }
            if (const auto &stop = (*result)->window->alternative) {
                for (const auto &chunk : stop->chunks) {
                    alternative.add(chunk);
                }
            }
            peakChunks = std::max(peakChunks, normal.chunks + alternative.chunks - chunks);
            peakMarkers = std::max(peakMarkers, normal.markers + alternative.markers - markers);
        }

        void publish(const ExecutionItem &item) {
            if (!firstPublication) {
                firstPublication = elapsed();
            }
            if (const auto chunk = std::get_if<PlanChunk>(&item)) {
                published.add(*chunk);
            }
        }
    };
    inline Planning planning;

    struct Servo {
        double firstMotion = 0, minimumLegacy = 0, waitBatch = 0, waitRefill = 0;
        double trigger = 0, braking = 0, tail = 0, polynomial = 0;
        double activation = 0, forkSum = 0, forkMin = 0, forkMax = 0;
        std::uint64_t tailSpans = 0, forks = 0;
        double supplyAt = 0, restartSum = 0, restartMax = 0;
        std::uint64_t spans = 0, markers = 0, chunks = 0, events = 0, restarts = 0;
        std::uint64_t peakLegacy = 0, peakRoute = 0, maxSpans = 0, maxMarkers = 0, maxEvents = 0;
        std::uint64_t priorSpans = 0, priorMarkers = 0, priorEvents = 0;

        void tick() {
            maxSpans = std::max(maxSpans, spans - priorSpans);
            maxMarkers = std::max(maxMarkers, markers - priorMarkers);
            maxEvents = std::max(maxEvents, events - priorEvents);
            priorSpans = spans;
            priorMarkers = markers;
            priorEvents = events;
        }
    };
    alignas(64) inline Servo servo;
}
