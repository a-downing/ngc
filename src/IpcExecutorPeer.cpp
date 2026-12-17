#include "machine/IpcExecutorPeer.h"

#include <chrono>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include "IpcPlatform.h"
#include "machine/WindowPeerBridge.h"

namespace ngc {
    namespace {
        void publishStopResult(IpcSharedRegion &region, const BackendStopResult &result) noexcept {
            if (result) {
                publishIpcStopReport(region, {
                    .snapshot = *result,
                    .status = static_cast<std::uint32_t>(IpcStopStatus::Verified),
                });
                setIpcConnectionState(region, IpcConnectionState::PeerStopped);

                return;
            }

            publishIpcStopReport(region, {
                .failureReason = static_cast<std::uint32_t>(result.error().reason),
                .faultCode = result.error().faultCode,
                .status = static_cast<std::uint32_t>(IpcStopStatus::Unverified),
            });
            setIpcConnectionState(region, IpcConnectionState::PeerStopFailed);
        }
    }

    std::uint64_t parseUnsignedCommandLineValue(
        const std::string_view value) {
        std::size_t consumed = 0;
        const auto result = std::stoull(std::string(value), &consumed);
        if (consumed != value.size()) {
            throw std::runtime_error("invalid unsigned integer");
        }

        return result;
    }

    bool parseIpcExecutorPeerOption(
        int &index, const int argc, char **argv,
        IpcExecutorPeerOptions &options) {
        const auto option = std::string_view(argv[index]);
        const auto value = [&]() -> std::string_view {
            if (++index == argc) {
                throw std::runtime_error(
                    "missing option value for " + std::string(option));
            }

            return argv[index];
        };

        if (option == "--mapping") {
            options.mapping = value();
        } else if (option == "--connection") {
            options.connection = parseUnsignedCommandLineValue(value());
        } else if (option == "--shared-windows") {
            options.mode = window_transport::Mode::Shared;
        } else if (option == "--session") {
            options.expected.sessionGeneration =
                parseUnsignedCommandLineValue(value());
        } else if (option == "--epoch") {
            options.expected.epochGeneration =
                parseUnsignedCommandLineValue(value());
        } else if (option == "--authority") {
            options.expected.authorityGeneration =
                parseUnsignedCommandLineValue(value());
        } else if (option == "--validate-config-only") {
            options.validateConfigurationOnly = true;
        } else {
            return false;
        }

        return true;
    }

    void validateIpcExecutorPeerOptions(
        const IpcExecutorPeerOptions &options) {
        if (!options.validateConfigurationOnly && options.mapping.empty()) {
            throw std::runtime_error("--mapping is required");
        }
    }

    int runIpcExecutorPeer(
        const IpcExecutorPeerOptions &options,
        const std::uint64_t configurationFingerprint,
        const double servoPeriod, const TrajectoryLimits *windowLimits,
        IpcExecutorPeerRuntimeFactory makeRuntime) {
        auto memory = ipc_detail::SharedMemory::open(
            options.mapping, sizeof(IpcSharedRegion));
        auto &region = *static_cast<IpcSharedRegion *>(memory.data());
        auto expected = options.expected;
        expected.configurationFingerprint = configurationFingerprint;
        if (ipcConnectionState(region) != IpcConnectionState::FrontendReady) {
            return 2;
        }
        const window_transport::Connection connection{options.connection, options.mode, servoPeriod};
        auto rejection = validateIpcSharedRegion(region, expected);
        if (rejection == IpcRejection::None && !window_transport::accepts(region.offer, connection, windowLimits != nullptr)) {
            rejection = IpcRejection::WindowContract;
        }
        if (rejection != IpcRejection::None) {
            setIpcRejection(region, rejection);
            setIpcConnectionState(region, IpcConnectionState::Rejected);

            return 2;
        }
        const auto frontend = region.frontendProcessId;
        if (ipc_detail::parentProcessId() != frontend) {
            setIpcConnectionState(region, IpcConnectionState::PeerLost);

            return 3;
        }

        // Only a change from the validated parent transfers name cleanup.
        // A rejected handshake or bridge failure alone leaves it with the frontend.
        const auto lostParent = [&] {
            if (ipc_detail::parentProcessId() == frontend) {
                return false;
            }
            memory.unlinkOnClose();

            return true;
        };

        auto peerRuntime = makeRuntime();
        if (!peerRuntime.runtime) {
            throw std::runtime_error(
                "IPC executor peer runtime factory returned no runtime");
        }
        auto &runtime = *peerRuntime.runtime;
        runtime.attachEmergencyStopControl(region.emergencyStop);
        if (lostParent()) {
            setIpcConnectionState(region, IpcConnectionState::PeerLost);

            return 3;
        }

        std::optional<window_transport::PeerBridge> windows;
        if (connection.mode == window_transport::Mode::Shared) {
            windows.emplace(runtime.endpoint(), region.windows, region.offer, *windowLimits);
        }
        region.answer = window_transport::Handshake{connection};
        runtime.start();
        const auto stopBeforeBridge = [&] {
            setIpcConnectionState(region, IpcConnectionState::PeerLost);
            static_cast<void>(runtime.stop());

            return 3;
        };
        if (lostParent()) {
            return stopBeforeBridge();
        }

        region.peerProcessId = ipc_detail::currentProcessId();
        setIpcConnectionState(region, IpcConnectionState::PeerReady);
        while (ipcConnectionState(region) == IpcConnectionState::PeerReady) {
            if (lostParent()) {
                return stopBeforeBridge();
            }
            std::this_thread::yield();
        }
        if (ipcConnectionState(region) != IpcConnectionState::Running) {
            publishStopResult(region, runtime.stop());

            return 0;
        }

        IpcExecutorBridge bridge(
            region, runtime, runtime.endpoint(), peerRuntime.policy, windows ? &*windows : nullptr);
        const auto stopAfterFrontendLoss = [&] {
            setIpcConnectionState(region, IpcConnectionState::PeerLost);
            static_cast<void>(bridge.shutdown());

            return 3;
        };
        const auto started = std::chrono::steady_clock::now();
        for (;;) {
            if (ipcConnectionState(region) == IpcConnectionState::StopRequested) {
                publishStopResult(region, bridge.shutdown());

                return 0;
            }
            if (lostParent()) {
                return stopAfterFrontendLoss();
            }

            if (options.exitAfterHandshake.has_value()
                && std::chrono::steady_clock::now() - started
                    >= *options.exitAfterHandshake) {
                return 3;
            }

            const auto progressed = bridge.service(options.consume);
            if (bridge.failed()) {
                return stopAfterFrontendLoss();
            }
            if (options.exitAfterControls.has_value()
                && bridge.completedControls() >= *options.exitAfterControls) {
                return 4;
            }
            if (!progressed) {
                std::this_thread::sleep_for(std::chrono::microseconds(100));
            }
        }
    }
}
