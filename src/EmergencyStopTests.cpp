#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include "machine/EmergencyStop.h"
#include "machine/MachineConfiguration.h"
#include "machine/MachineSessionManager.h"

namespace {
    void require(const bool condition, const std::string_view message) {
        if (!condition) {
            throw std::runtime_error(std::string(message));
        }
    }

    void testSharedLatchAndResetHandshake() {
        auto control = ngc::EmergencyStopControlBlock{};
        auto emergencyControl = ngc::EmergencyStopInterface(control);
        auto state = ngc::EmergencyStopState(control);

        emergencyControl.request(ngc::EmergencyStopSource::Gui);
        require(state.update(),
                "the shared emergency-stop state did not latch a GUI request");
        emergencyControl.release(ngc::EmergencyStopSource::Gui);
        require(state.update(),
                "releasing the GUI emergency stop cleared its latch");
        const auto resetGeneration = emergencyControl.requestReset();
        require(!state.update(),
                "an explicit clear-source reset did not clear the emergency stop");
        const auto resetStatus = emergencyControl.status();
        require(resetStatus.acknowledgedResetGeneration == resetGeneration
                    && resetStatus.resetResult
                        == ngc::EmergencyStopResetResult::Cleared,
                "the shared emergency-stop reset was not acknowledged");

        const auto physicalSource = ngc::emergencyStopSourceMask(
            ngc::EmergencyStopSource::PhysicalExternalEnable);
        require(state.update(physicalSource),
                "the shared emergency-stop state did not latch a physical source");
        const auto blockedGeneration = emergencyControl.requestReset();
        require(state.update(physicalSource),
                "reset cleared an active physical emergency-stop source");
        const auto blockedStatus = emergencyControl.status();
        require(blockedStatus.acknowledgedResetGeneration == blockedGeneration
                    && blockedStatus.resetResult
                        == ngc::EmergencyStopResetResult::BlockedByActiveSource,
                "reset did not report the active physical emergency-stop source");
        static_cast<void>(emergencyControl.requestReset());
        require(!state.update(),
                "reset did not clear the released physical emergency-stop source");
    }

    void testSimulationSessionRecoveryRequiresPowerOn() {
        ngc::MachineSessionManager manager;
        const auto authority = manager.state().authority;
        require(manager.powerOn(authority),
                "emergency-stop fixture could not power Simulation on");
        manager.setTickMultiplier(1);
        require(manager.start(
                    authority, {{"G1 F60 X10\n", "<MDI>"}}, {}, true),
                "emergency-stop fixture could not start Simulation motion");
        require(manager.emergencyStop(),
                "the global GUI emergency stop was rejected");
        const auto faulted = manager.snapshot();
        require(faulted.powerState == ngc::MachinePowerState::Faulted
                    && faulted.machineActivity
                        == ngc::MachineActivity::Faulted,
                "GUI emergency stop did not fault the Simulation session");
        require(!manager.powerOn(authority),
                "a latched GUI emergency stop allowed power on");

        auto reset = manager.resetEmergencyStop();
        for (auto attempt = 0; !reset && attempt < 2'000; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            reset = manager.resetEmergencyStop();
        }
        require(reset.has_value(), reset ? "" : reset.error());
        const auto off = manager.snapshot();
        require(off.powerState == ngc::MachinePowerState::Off
                    && off.emergencyStopLatchedSources == 0,
                "emergency-stop Reset did not leave Simulation off and clear");
        require(manager.powerOn(authority),
                "Simulation did not power on explicitly after emergency-stop Reset");
        require(manager.powerOff(authority),
                "emergency-stop fixture could not power Simulation off");
    }

    void testPendantEmergencyStopUsesSharedLatch() {
        ngc::MachineSessionManager manager;
        const auto authority = manager.state().authority;
        require(manager.powerOn(authority),
                "pendant emergency-stop fixture could not power Simulation on");
        manager.setTickMultiplier(1);
        require(manager.start(
                    authority, {{"G1 F60 X10\n", "<MDI>"}}, {}, true),
                "pendant emergency-stop fixture could not start Simulation motion");

        manager.setPendantEmergencyStop(true);
        const auto pendantSource = ngc::emergencyStopSourceMask(
            ngc::EmergencyStopSource::Pendant);
        auto faulted = manager.snapshot();
        for (auto attempt = 0; attempt < 2'000
             && ((faulted.emergencyStopActiveSources & pendantSource) == 0
                 || (faulted.emergencyStopLatchedSources & pendantSource) == 0);
             ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            faulted = manager.snapshot();
        }
        require(faulted.powerState == ngc::MachinePowerState::Faulted
                    && (faulted.emergencyStopActiveSources & pendantSource) != 0
                    && (faulted.emergencyStopLatchedSources & pendantSource) != 0,
                "pendant emergency stop did not fault and latch the Simulation session");
        require(manager.state().pendantEmergencyStopLatched,
                "the manager did not retain the pendant emergency-stop latch");
        require(!manager.resetEmergencyStop(),
                "Reset cleared an active pendant emergency-stop switch");

        manager.setPendantEmergencyStop(false);
        require(manager.state().pendantEmergencyStopLatched,
                "releasing the pendant switch cleared its emergency-stop latch");
        require(!manager.powerOn(authority),
                "releasing the pendant switch allowed power on without Reset");

        auto reset = manager.resetEmergencyStop();
        for (auto attempt = 0; !reset && attempt < 2'000; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            reset = manager.resetEmergencyStop();
        }
        require(reset.has_value(), reset ? "" : reset.error());
        require(manager.powerOn(authority),
                "Simulation did not power on after pendant emergency-stop Reset");
        require(manager.powerOff(authority),
                "pendant emergency-stop fixture could not power Simulation off");

        manager.setPendantEmergencyStop(true);
        manager.setPendantEmergencyStop(false);
        require(manager.state().pendantEmergencyStopLatched,
                "an Off-session pendant press did not latch emergency stop");
        require(!manager.powerOn(authority),
                "an Off-session pendant emergency-stop latch allowed power on");
        require(manager.resetEmergencyStop().has_value(),
                "an inactive Off-session pendant latch could not be reset");
    }

    void testEmergencyStopWhileProgramPaused() {
        ngc::MachineSessionManager manager;
        const auto authority = manager.state().authority;
        require(manager.powerOn(authority), "paused recovery should power on");
        require(manager.start(authority, {{"M0\nG0 X1\n", "paused.ngc"}}, {}, true),
                "paused recovery should start");
        for (int attempt = 0; attempt < 2000 && manager.snapshot().status != ngc::SimulationStatus::Paused; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(manager.snapshot().status == ngc::SimulationStatus::Paused, "M0 should pause the program");
        require(manager.emergencyStop(), "emergency stop should latch while paused");
        auto reset = manager.resetEmergencyStop();
        for (int attempt = 0; !reset && attempt < 2000; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            reset = manager.resetEmergencyStop();
        }
        require(reset.has_value(), reset ? "" : reset.error());
        require(manager.snapshot().machinePosition.x == 0.0, "recovery must not resume the abandoned program");
        require(manager.powerOn(authority), "recovered session should accept explicit power on");
    }

    void testSimulationEmergencyStopThenHoming() {
        auto configuration = ngc::loadMachineConfiguration(NGC_TEST_DIR "/machine.toml");
        require(configuration.has_value(),
                configuration ? "" : configuration.error());
        ngc::MachineSessionManager manager(*configuration);
        const auto authority = manager.state().authority;
        require(manager.powerOn(authority),
                "homing-after-reset fixture could not power Simulation on");
        manager.setTickMultiplier(1000);
        require(manager.start(
                    authority,
                    {{"G53 G1 F60 Z-1\nG53 G1 F60 Z-2\n",
                      "homing-after-reset.ngc"}},
                    {}, true),
                "homing-after-reset fixture could not start motion");
        auto snapshot = manager.snapshot();
        for (auto attempt = 0; attempt < 2'000
             && snapshot.status != ngc::SimulationStatus::Error
             && snapshot.machinePosition.z > -0.1; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = manager.snapshot();
        }
        require(snapshot.status != ngc::SimulationStatus::Error
                    && snapshot.machinePosition.z <= -0.1,
                snapshot.error.empty()
                    ? "homing-after-reset fixture did not begin motion"
                    : snapshot.error);
        require(manager.emergencyStop(),
                "homing-after-reset fixture emergency stop was rejected");
        auto reset = manager.resetEmergencyStop();
        for (auto attempt = 0; !reset && attempt < 2'000; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            reset = manager.resetEmergencyStop();
        }
        require(reset.has_value(), reset ? "" : reset.error());
        require(manager.powerOn(authority),
                "homing-after-reset fixture could not power back on");
        require(manager.home(authority),
                "homing-after-reset fixture could not start homing");
        snapshot = manager.snapshot();
        for (auto attempt = 0; attempt < 5'000
             && snapshot.status != ngc::SimulationStatus::Completed
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = manager.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Completed,
                snapshot.error.empty() ? "homing-after-reset failed"
                                        : snapshot.error);
        manager.join();
    }

    void testSimulationEmergencyStopClearsInterruptedToolCompensation() {
        auto configuration = ngc::loadMachineConfiguration(NGC_TEST_DIR "/machine.toml");
        require(configuration.has_value(),
                configuration ? "" : configuration.error());
        ngc::MachineSessionManager manager(*configuration);
        const auto authority = manager.state().authority;
        ngc::ToolTable tools;
        tools.set(2, {.number = 2, .x = 0.0, .y = 0.0, .z = 2.0,
                      .a = 0.0, .b = 0.0, .c = 0.0, .diameter = 0.25,
                      .comment = "adaptive test"});
        require(manager.powerOn(authority),
                "adaptive-origin fixture could not power Simulation on");
        manager.setTickMultiplier(1000);
        constexpr std::string_view source =
            "sub _tool_change[#tool] { return 1 }\n"
            "G10 L2 P1 Z-3\n"
            "G53 G0 Z0\n"
            "T2 M6\n"
            "G43 H2 Z0\n"
            "G1 F60 Z-1\n"
            "G1 F0.1 Z-2\n";
        require(manager.start(authority,
                              {{std::string(source), "adaptive-origin.ngc"}},
                              tools, true),
                "adaptive-origin fixture could not start motion");
        auto snapshot = manager.snapshot();
        for (auto attempt = 0; attempt < 2'000
             && snapshot.status != ngc::SimulationStatus::Error
             && (!snapshot.hasActiveMotion || snapshot.machinePosition.z > -0.2);
             ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = manager.snapshot();
        }
        require(snapshot.status != ngc::SimulationStatus::Error
                    && snapshot.hasActiveMotion
                    && snapshot.machinePosition.z <= -0.2,
                snapshot.error.empty()
                    ? "adaptive-origin fixture did not reach interrupted motion"
                    : snapshot.error);
        require(manager.emergencyStop(),
                "adaptive-origin fixture emergency stop was rejected");
        auto reset = manager.resetEmergencyStop();
        for (auto attempt = 0; !reset && attempt < 5'000; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            reset = manager.resetEmergencyStop();
        }
        require(reset.has_value(), reset ? "" : reset.error());
        snapshot = manager.snapshot();
        require(snapshot.activePresentation.tool.number == 2,
                "emergency-stop recovery forgot the mounted tool");
        require(snapshot.activePresentation.activeToolOffset.z == 0.0,
                "emergency-stop recovery retained interrupted tool compensation");
        require(manager.powerOn(authority),
                "adaptive-origin fixture could not power back on");
        require(manager.start(
                    authority,
                    {{std::string(source), "adaptive-origin-restart.ngc"}},
                    tools, true),
                "adaptive-origin restart could not start motion");
        snapshot = manager.snapshot();
        for (auto attempt = 0; attempt < 5'000
             && snapshot.status != ngc::SimulationStatus::Error
             && snapshot.status != ngc::SimulationStatus::Completed; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = manager.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Completed,
                snapshot.error.empty()
                    ? "adaptive-origin restart did not complete"
                    : snapshot.error);
        manager.join();
    }
}

int main() {
    try {
        testSharedLatchAndResetHandshake();
        testSimulationSessionRecoveryRequiresPowerOn();
        testPendantEmergencyStopUsesSharedLatch();
        testEmergencyStopWhileProgramPaused();
        testSimulationEmergencyStopThenHoming();
        testSimulationEmergencyStopClearsInterruptedToolCompensation();
    } catch (const std::exception &error) {
        std::cerr << "Emergency-stop test failure: " << error.what() << '\n';

        return 1;
    }

    std::cout << "Emergency-stop tests passed\n";

    return 0;
}
