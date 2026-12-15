// Standalone Phase 1 host measurement. No backend is started.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <vector>

#include "machine/IpcProtocol.h"

int main() {
    using Clock = std::chrono::steady_clock;
    using Region = ngc::IpcSharedRegion;

    std::printf("ABI %u region %zu execution ring %zu event ring %zu\n",
                ngc::IPC_ABI_VERSION, sizeof(Region), sizeof(Region::executionItems), sizeof(Region::events));
    for (const auto count : {1, 4, 6, 33, 40}) {
        std::vector<ngc::PlanChunk> source(count), destination(count);
        std::array<double, 501> samples{};
        for (std::size_t i = 0; i < samples.size(); ++i) {
            source.front().id = i + 1;
            const auto start = Clock::now();
            std::memcpy(destination.data(), source.data(), source.size() * sizeof(ngc::PlanChunk));
            const auto finish = Clock::now();
            samples[i] = std::chrono::duration<double, std::micro>(finish - start).count();
            if (std::memcmp(destination.data(), source.data(), source.size() * sizeof(ngc::PlanChunk)) != 0) {
                return 1;
            }
        }

        std::ranges::sort(samples);
        std::printf("%d chunks %zu bytes median %.3f us p99 %.3f us max %.3f us\n",
                    count, source.size() * sizeof(ngc::PlanChunk), samples[250], samples[495], samples.back());
    }

    return 0;
}
