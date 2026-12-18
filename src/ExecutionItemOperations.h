#pragma once

#include <cstdint>

#include "machine/MotionBackend.h"

namespace ngc::execution_item {
    [[nodiscard]] bool valid(const PlanChunk &chunk) noexcept;
    [[nodiscard]] bool valid(const ExecutionItem &item) noexcept;
    [[nodiscard]] EpochId epoch(const ExecutionItem &item) noexcept;
    [[nodiscard]] ChunkId id(const ExecutionItem &item) noexcept;
    [[nodiscard]] EpochId epoch(const ServiceMove &item) noexcept;
    [[nodiscard]] ChunkId id(const ServiceMove &item) noexcept;
    [[nodiscard]] ServiceMove serviceMove(const ExecutionItem &item) noexcept;
}
