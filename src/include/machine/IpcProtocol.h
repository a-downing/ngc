#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "machine/EmergencyStop.h"
#include "machine/MotionBackend.h"
#include "machine/RealtimeTiming.h"
#include "machine/SharedLatestValueMailbox.h"
#include "machine/WindowTransport.h"

namespace ngc {
    inline constexpr std::uint64_t IPC_MAGIC = 0x4e47435f49504331ULL;
    inline constexpr std::uint32_t IPC_ABI_VERSION = window_transport::ABI;
    inline constexpr std::size_t IPC_EXECUTION_CAPACITY = 8;
    inline constexpr std::size_t IPC_CONTROL_CAPACITY = 16;
    inline constexpr std::size_t IPC_EVENT_CAPACITY = 64;
    inline constexpr std::size_t IPC_REALTIME_TIMING_CAPACITY = 64;

    enum class IpcConnectionState : std::uint32_t {
        Empty,
        FrontendReady,
        PeerReady,
        Running,
        StopRequested,
        PeerStopped,
        PeerStopFailed,
        Rejected,
        PeerLost,
    };

    enum class IpcRejection : std::uint32_t {
        None,
        InvalidMagic,
        AbiVersion,
        RegionLayout,
        ConfigurationFingerprint,
        SessionGeneration,
        EpochGeneration,
        AuthorityGeneration,
        WindowContract,
    };

    struct IpcIdentity {
        std::uint64_t configurationFingerprint = 0;
        std::uint64_t sessionGeneration = 0;
        std::uint64_t epochGeneration = 0;
        std::uint64_t authorityGeneration = 0;
    };

    enum class IpcStopStatus : std::uint32_t {
        None,
        Verified,
        Unverified,
    };

    struct IpcStopReport {
        ExecutionSnapshot snapshot{};
        std::uint32_t failureReason = 0;
        std::uint32_t faultCode = 0;
        std::uint32_t status = 0;
    };

    struct IpcSharedRegion {
        std::uint64_t magic = 0;
        std::uint32_t abiVersion = 0;
        std::uint32_t regionSize = 0;
        std::uint32_t executionItemSize = 0;
        std::uint32_t controlRequestSize = 0;
        std::uint32_t executorDemandSize = 0;
        std::uint32_t executionEventSize = 0;
        std::uint32_t executionSnapshotSize = 0;
        std::uint32_t realtimeTimingSummarySize = 0;
        IpcIdentity identity{};
        alignas(64) std::uint32_t connectionState = 0;
        std::uint32_t rejection = 0;
        std::uint32_t frontendProcessId = 0;
        std::uint32_t peerProcessId = 0;
        IpcStopReport stopReport;
        EmergencyStopControlBlock emergencyStop;
        SharedLatestValueMailboxStorage<ExecutorDemand> demand;
        IpcRingStorage<ExecutionItem, IPC_EXECUTION_CAPACITY> executionItems;
        IpcRingStorage<ControlRequest, IPC_CONTROL_CAPACITY> controls;
        IpcRingStorage<ExecutionEvent, IPC_EVENT_CAPACITY> events;
        SharedLatestValueMailboxStorage<ExecutionSnapshot> snapshots;
        IpcRingStorage<
            RealtimeTimingSummary,
            IPC_REALTIME_TIMING_CAPACITY> realtimeTiming;
        std::array<std::uint32_t, 4> capacities{};
        window_transport::Handshake offer{};
        window_transport::Handshake answer{};
        window_transport::Channels windows;
    };

    static_assert(std::is_standard_layout_v<IpcSharedRegion>);
    static_assert(std::atomic_ref<std::uint32_t>::is_always_lock_free);
    static_assert(std::atomic_ref<std::uint64_t>::is_always_lock_free);

    inline IpcConnectionState ipcConnectionState(IpcSharedRegion &region) noexcept {
        return static_cast<IpcConnectionState>(
            std::atomic_ref(region.connectionState).load(std::memory_order_acquire));
    }

    inline void setIpcConnectionState(IpcSharedRegion &region, const IpcConnectionState state) noexcept {
        std::atomic_ref(region.connectionState).store(
            static_cast<std::uint32_t>(state), std::memory_order_release);
    }

    inline IpcRejection ipcRejection(IpcSharedRegion &region) noexcept {
        return static_cast<IpcRejection>(
            std::atomic_ref(region.rejection).load(std::memory_order_acquire));
    }

    inline void setIpcRejection(IpcSharedRegion &region, const IpcRejection rejection) noexcept {
        std::atomic_ref(region.rejection).store(
            static_cast<std::uint32_t>(rejection), std::memory_order_release);
    }

    inline void publishIpcStopReport(IpcSharedRegion &region, const IpcStopReport &report) noexcept {
        region.stopReport.snapshot = report.snapshot;
        region.stopReport.failureReason = report.failureReason;
        region.stopReport.faultCode = report.faultCode;
        std::atomic_ref(region.stopReport.status).store(
            report.status, std::memory_order_release);
    }

    inline IpcStopReport ipcStopReport(IpcSharedRegion &region) noexcept {
        const auto status = std::atomic_ref(region.stopReport.status).load(
            std::memory_order_acquire);

        return {
            .snapshot = region.stopReport.snapshot,
            .failureReason = region.stopReport.failureReason,
            .faultCode = region.stopReport.faultCode,
            .status = status,
        };
    }

    inline constexpr std::array<std::uint32_t, 4> IPC_CAPACITIES{
        IPC_EXECUTION_CAPACITY, IPC_CONTROL_CAPACITY, IPC_EVENT_CAPACITY, IPC_REALTIME_TIMING_CAPACITY,
    };

    inline void initializeIpcSharedRegion(IpcSharedRegion &region, const IpcIdentity identity,
                                          const std::uint32_t frontendProcessId, const window_transport::Handshake &offer) noexcept {
        std::memset(&region, 0, sizeof(region));
        initializeSharedLatestValueMailbox(region.demand);
        initializeSharedLatestValueMailbox(region.snapshots);
        initializeSharedLatestValueMailbox(region.windows.snapshots);
        region.offer = offer;
        region.capacities = IPC_CAPACITIES;
        region.magic = IPC_MAGIC;
        region.abiVersion = IPC_ABI_VERSION;
        region.regionSize = sizeof(IpcSharedRegion);
        region.executionItemSize = sizeof(ExecutionItem);
        region.controlRequestSize = sizeof(ControlRequest);
        region.executorDemandSize = sizeof(ExecutorDemand);
        region.executionEventSize = sizeof(ExecutionEvent);
        region.executionSnapshotSize = sizeof(ExecutionSnapshot);
        region.realtimeTimingSummarySize =
            sizeof(RealtimeTimingSummary);
        region.identity = identity;
        region.demand.middle = 1;
        region.frontendProcessId = frontendProcessId;
        setIpcConnectionState(region, IpcConnectionState::FrontendReady);
    }

    inline IpcRejection validateIpcSharedRegion(
        const IpcSharedRegion &region, const IpcIdentity &expected) noexcept {
        if (region.magic != IPC_MAGIC) {
            return IpcRejection::InvalidMagic;
        }
        if (region.abiVersion != IPC_ABI_VERSION) {
            return IpcRejection::AbiVersion;
        }
        if (region.capacities != IPC_CAPACITIES || region.regionSize != sizeof(IpcSharedRegion)
            || region.executionItemSize != sizeof(ExecutionItem)
            || region.controlRequestSize != sizeof(ControlRequest)
            || region.executorDemandSize != sizeof(ExecutorDemand)
            || region.executionEventSize != sizeof(ExecutionEvent)
            || region.executionSnapshotSize != sizeof(ExecutionSnapshot)
            || region.realtimeTimingSummarySize
                != sizeof(RealtimeTimingSummary)) {
            return IpcRejection::RegionLayout;
        }
        if (region.identity.configurationFingerprint != expected.configurationFingerprint) {
            return IpcRejection::ConfigurationFingerprint;
        }
        if (region.identity.sessionGeneration != expected.sessionGeneration) {
            return IpcRejection::SessionGeneration;
        }
        if (region.identity.epochGeneration != expected.epochGeneration) {
            return IpcRejection::EpochGeneration;
        }
        if (region.identity.authorityGeneration != expected.authorityGeneration) {
            return IpcRejection::AuthorityGeneration;
        }

        return IpcRejection::None;
    }
}
