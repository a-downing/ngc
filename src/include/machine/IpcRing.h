#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace ngc {
    template<typename T, std::size_t Capacity>
    struct IpcRingStorage {
        static_assert(Capacity > 0);
        static_assert(std::is_trivially_copyable_v<T>);

        alignas(64) std::uint32_t head = 0;
        alignas(64) std::uint32_t tail = 0;
        alignas(T) std::array<std::array<std::byte, sizeof(T)>, Capacity + 1> values{};
    };

    template<typename T, std::size_t Capacity>
    bool ipcTryPush(IpcRingStorage<T, Capacity> &ring, const T &value) noexcept {
        auto head = std::atomic_ref(ring.head);
        auto tail = std::atomic_ref(ring.tail);
        const auto current = head.load(std::memory_order_relaxed);
        const auto next = current + 1 == Capacity + 1 ? 0 : current + 1;
        if (next == tail.load(std::memory_order_acquire)) {
            return false;
        }

        std::memcpy(ring.values[current].data(), &value, sizeof(T));
        head.store(next, std::memory_order_release);

        return true;
    }

    // Consumer only. Exact when a separate publication orders the last
    // push before this call and the producer waits for acknowledgement.
    template<typename T, std::size_t Capacity>
    std::size_t ipcPending(IpcRingStorage<T, Capacity> &ring) noexcept {
        const auto tail = std::atomic_ref(ring.tail).load(std::memory_order_relaxed);
        const auto head = std::atomic_ref(ring.head).load(std::memory_order_acquire);

        return head >= tail ? head - tail : Capacity + 1 - tail + head;
    }

    template<typename T, std::size_t Capacity>
    bool ipcTryPop(IpcRingStorage<T, Capacity> &ring, T &value) noexcept {
        auto head = std::atomic_ref(ring.head);
        auto tail = std::atomic_ref(ring.tail);
        const auto current = tail.load(std::memory_order_relaxed);
        if (current == head.load(std::memory_order_acquire)) {
            return false;
        }

        std::memcpy(&value, ring.values[current].data(), sizeof(T));
        tail.store(current + 1 == Capacity + 1 ? 0 : current + 1,
                   std::memory_order_release);

        return true;
    }
}
