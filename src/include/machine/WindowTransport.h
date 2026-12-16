#pragma once

#include <bitset>
#include <cmath>
#include <limits>

#include "machine/IpcProtocol.h"
#include "machine/PlanningWindowBackend.h"

namespace ngc::window_transport {
    using Pool = PlanningWindowPool;
    using Sequence = std::uint64_t;

    // Native ABI for the proposed extension. The running legacy region is
    // unchanged until both process endpoints implement the handshake.
    inline constexpr std::uint32_t ABI = 13;
    enum class Mode : std::uint32_t { Legacy, Shared };

    struct Connection {
        Sequence session;
        Mode mode;
        double referencePeriod;

        bool operator==(const Connection &) const = default;
    };

    inline bool advance(Sequence &value) noexcept {
        if (value == std::numeric_limits<Sequence>::max()) {
            return false;
        }
        ++value;

        return true;
    }

    // Absolute counts within one connection. Ring indices can wrap independently.
    // A bridge must acquire the source boundary before sampling these counts.
    struct Progress {
        Sequence legacy;
        Sequence routes;
        Sequence dispositions;
        Sequence failures;

        bool covers(const Progress &required) const noexcept {
            return legacy >= required.legacy && routes >= required.routes
                && dispositions >= required.dispositions && failures >= required.failures;
        }
    };

    template<typename T>
    struct Ordered {
        Progress through;
        T value;
    };

    struct Registration {
        DemandGeneration previous;
    };
    struct CancelRegistration { };
    struct Enter { };
    struct Leave {
        std::uint64_t completedSupply;
    };
    struct Reserve {
        Pool::Identity id;
        std::uint32_t normal;
        std::uint32_t alternative;
        MotionState entry;
        MotionState normalExit;
        MotionState rest;
        BranchSequence predecessor;
    };
    struct Finish {
        Pool::Handle handle;
        // Commit and cancellation both follow all prior indexed writes.
        Sequence uploadedThrough;
        bool cancel;
    };
    struct Request {
        Sequence session;
        Sequence request;
        EpochId epoch;
        Sequence legacyItemsThrough;
        Sequence controlsThrough;
        std::variant<Registration, CancelRegistration, Enter, Leave, Reserve, Finish> operation;
    };
    struct Reply {
        Sequence session;
        Sequence request;
        EpochId epoch;
        Pool::Status status;
        Pool::Handle handle;
        WindowOwnership owner;
    };
    struct Upload {
        Pool::Handle handle;
        std::uint32_t index;
        PlanChunk chunk;
    };

    // The peer is the only issuer. It cannot mirror another generation
    // until the frontend has acquired the previous one, even on cancellation.
    struct alignas(64) ReturnCell {
        Sequence released = 0;
        Sequence acquired = 0;
    };

    struct Returns {
        std::array<ReturnCell, Pool::SLOTS> cells{};

        bool valid(Sequence session, Pool::Handle handle) const noexcept {
            return session && session == handle.session && handle.slot < cells.size() && handle.generation;
        }

        bool canIssue(Sequence session, Pool::Handle handle) noexcept {
            if (!valid(session, handle)) {
                return false;
            }
            auto &cell = cells[handle.slot];

            return std::atomic_ref(cell.acquired).load(std::memory_order_acquire) == handle.generation - 1
                && std::atomic_ref(cell.released).load(std::memory_order_relaxed) == handle.generation - 1;
        }

        bool release(Sequence session, Pool::Handle handle) noexcept {
            if (!canIssue(session, handle)) {
                return false;
            }
            std::atomic_ref(cells[handle.slot].released).store(handle.generation, std::memory_order_release);

            return true;
        }

        bool acquire(Sequence session, Pool::Handle handle) noexcept {
            if (!valid(session, handle)) {
                return false;
            }
            auto &cell = cells[handle.slot];
            if (std::atomic_ref(cell.released).load(std::memory_order_acquire) != handle.generation
                    || std::atomic_ref(cell.acquired).load(std::memory_order_relaxed) != handle.generation - 1) {
                return false;
            }
            std::atomic_ref(cell.acquired).store(handle.generation, std::memory_order_release);

            return true;
        }
    };

    // One private writer. This tracks transfer completeness only. Neither
    // closing the upload nor a successful transport reply admits motion.
    class Transfer {
        const Sequence m_session;
        std::array<Sequence, Pool::SLOTS> m_issued{};
        Pool::Handle m_handle{};
        unsigned m_count = 0;
        std::bitset<Pool::CHUNKS> m_written;

    public:
        explicit Transfer(Sequence session) : m_session(session) { }

        Pool::Status begin(Returns &returns, Pool::Handle handle, unsigned normal, unsigned alternative) noexcept {
            if (m_count) {
                return Pool::Status::Busy;
            }
            if (!returns.valid(m_session, handle) || !normal) {
                return Pool::Status::Invalid;
            }
            if (normal > Pool::CHUNKS || alternative > Pool::CHUNKS - normal) {
                return Pool::Status::ChunkCapacity;
            }
            if (m_issued[handle.slot] != handle.generation - 1) {
                return Pool::Status::Stale;
            }
            if (!returns.canIssue(m_session, handle)) {
                return Pool::Status::Busy;
            }
            m_issued[handle.slot] = handle.generation;
            m_handle = handle;
            m_count = normal + alternative;
            m_written.reset();

            return Pool::Status::Ok;
        }

        Pool::Status write(Pool::Handle handle, unsigned index) noexcept {
            if (!m_count || m_handle != handle) {
                return Pool::Status::Stale;
            }
            if (index >= m_count) {
                return Pool::Status::Invalid;
            }
            if (m_written[index]) {
                return Pool::Status::Duplicate;
            }
            m_written[index] = true;

            return Pool::Status::Ok;
        }

        Pool::Status checkFinish(const Finish &request, Sequence consumed) const noexcept {
            if (!m_count || m_handle != request.handle) {
                return Pool::Status::Stale;
            }
            if (consumed < request.uploadedThrough) {
                return Pool::Status::Busy;
            }
            if (consumed > request.uploadedThrough) {
                return Pool::Status::Invalid;
            }
            if (!request.cancel && m_written.count() != m_count) {
                return Pool::Status::Incomplete;
            }

            return Pool::Status::Ok;
        }

        Pool::Status finish(const Finish &request, Sequence consumed) noexcept {
            const auto status = checkFinish(request, consumed);
            if (status == Pool::Status::Ok) {
                m_count = 0;
            }

            return status;
        }
    };

    // Derive the handshake layout from the actual channel declarations.
    template<typename T, unsigned Capacity>
    struct Ring : IpcRingStorage<T, Capacity> {
        static constexpr std::array<std::uint32_t, 2> layout{sizeof(T), Capacity};
    };

    struct Channels {
        Ring<Request, 8> requests;
        Ring<Ordered<Reply>, 8> replies;
        Ring<Upload, 8> uploads;
        Ring<Ordered<Pool::Disposition>, 8> dispositions;
        Ring<WindowEvent, 64> routes;
        Ring<WindowFailureRequest, 1> failures;
        Ring<Ordered<WindowFailureReply>, 2> failureReplies;
        Ring<Ordered<ExecutionEpochFence>, 1> fences;
        SharedLatestValueMailboxStorage<WindowSnapshot> snapshots;
        Returns returns;
    };

    struct Contract {
        std::uint32_t abi = ABI;
        std::uint32_t bytes = sizeof(Channels);
        std::uint32_t snapshot = sizeof(WindowSnapshot);
        std::uint32_t packet = sizeof(PlanChunk);
        std::uint32_t slots = Pool::SLOTS;
        std::uint32_t chunks = Pool::CHUNKS;
        std::uint32_t markers = Pool::MARKERS;
        std::uint32_t routeEvents = Pool::ROUTE_EVENTS;
        std::array<std::array<std::uint32_t, 2>, 8> rings{
            decltype(Channels::requests)::layout, decltype(Channels::replies)::layout,
            decltype(Channels::uploads)::layout, decltype(Channels::dispositions)::layout,
            decltype(Channels::routes)::layout, decltype(Channels::failures)::layout,
            decltype(Channels::failureReplies)::layout, decltype(Channels::fences)::layout,
        };

        bool operator==(const Contract &) const = default;
    };

    struct Handshake {
        Connection connection;
        Contract contract{};
    };

    // Both sides compare against independently selected settings. A shared
    // request cannot silently negotiate legacy execution.
    inline bool accepts(const Handshake &remote, Connection expected, bool supportsShared) noexcept {
        return expected.session && std::isfinite(expected.referencePeriod) && expected.referencePeriod > 0
            && (expected.mode == Mode::Legacy || (expected.mode == Mode::Shared && supportsShared))
            && remote.connection == expected && remote.contract == Contract{};
    }

    // Owned by the frontend across runtime starts. Failed handshakes also
    // consume their identity. Each new process uses a fresh mapping.
    class Connections {
        Sequence m_last = 0;

    public:
        std::optional<Handshake> issue(Mode mode, double referencePeriod) noexcept {
            if (!advance(m_last)) {
                return std::nullopt;
            }
            const Handshake offer{{m_last, mode, referencePeriod}};
            if (!accepts(offer, offer.connection, true)) {
                return std::nullopt;
            }

            return offer;
        }
    };

    static_assert(std::is_standard_layout_v<Channels> && std::is_trivially_copyable_v<Channels>);
    static_assert(std::is_standard_layout_v<Handshake> && std::is_trivially_copyable_v<Handshake>);
    static_assert(alignof(Sequence) >= std::atomic_ref<Sequence>::required_alignment);
}
