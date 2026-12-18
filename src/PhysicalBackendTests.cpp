#include <atomic>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <format>
#include <memory>
#include <mutex>
#include <optional>
#include <print>
#include <span>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <vector>

#ifdef __linux__
#include <cstdlib>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#endif

#include "machine/PhysicalExecutorIo.h"
#include "physical/HuanyangSpindleHardware.h"
#include "physical/PhysicalBackendConfiguration.h"

namespace {
    using namespace std::chrono_literals;

    void require(const bool condition, const std::string_view message) {
        if (!condition) {
            throw std::runtime_error(std::string(message));
        }
    }

    const std::atomic<ngc::SpindleSafetyState> ARMED_SPINDLE{
        ngc::SpindleSafetyState::Armed};

    struct SpindleObservation {
        std::atomic<std::uint32_t> commands{0};
        std::atomic<std::uint32_t> polls{0};
        std::atomic<std::uint32_t> stops{0};
        std::atomic<bool> enabled{false};
        std::atomic<double> speed{0.0};
        std::atomic<bool> pauseCommand{false};
        std::atomic<bool> commandEntered{false};
        std::atomic<bool> releaseCommand{false};
        std::mutex historyMutex;
        std::vector<ngc::SpindleEvent> history;
    };

    class ObservedSpindle final : public ngc::SpindleHardware {
    public:
        explicit ObservedSpindle(
            std::shared_ptr<SpindleObservation> observation,
            const bool failCommands = false,
            const bool failSafeStop = false)
            : m_observation(std::move(observation)),
              m_failCommands(failCommands),
              m_failSafeStop(failSafeStop) { }

        bool applyDesired(
            const ngc::SpindleEvent &desired,
            const std::atomic<ngc::SpindleSafetyState> &safety) noexcept override {
            if (m_observation->pauseCommand.load(
                    std::memory_order_acquire)) {
                m_observation->commandEntered.store(
                    true, std::memory_order_release);
                m_observation->commandEntered.notify_one();
                m_observation->releaseCommand.wait(
                    false, std::memory_order_acquire);
            }
            if (safety.load(std::memory_order_acquire)
                != ngc::SpindleSafetyState::Armed) {
                return true;
            }
            m_observation->enabled.store(
                desired.enabled, std::memory_order_release);
            m_observation->speed.store(
                desired.speed, std::memory_order_release);
            m_observation->commands.fetch_add(
                1, std::memory_order_release);
            {
                std::scoped_lock lock(m_observation->historyMutex);
                m_observation->history.push_back(desired);
            }

            return !m_failCommands;
        }

        bool pollStatus(
            ngc::SpindleHardwareStatus &status) noexcept override {
            status = {
                .communicationHealthy = true,
                .atSpeed = m_observation->enabled.load(
                    std::memory_order_acquire),
                .speed = m_observation->speed.load(
                    std::memory_order_acquire),
            };
            m_observation->polls.fetch_add(
                1, std::memory_order_release);

            return true;
        }

        bool safeStop() noexcept override {
            m_observation->stops.fetch_add(
                1, std::memory_order_release);
            if (m_failSafeStop) {
                return false;
            }
            m_observation->enabled.store(
                false, std::memory_order_release);

            return true;
        }

    private:
        std::shared_ptr<SpindleObservation> m_observation;
        bool m_failCommands = false;
        bool m_failSafeStop = false;
    };

    class NullMotionIo final : public ngc::ProductionExecutorIo {
    public:
        void sampleDigitalInputs(
            const ngc::ProductionExecutorMotionContext &,
            ngc::ProductionExecutorDigitalInputs
                &inputs) noexcept override {
            inputs = {};
        }

        void applyOutputs(
            const ngc::ProductionExecutorOutputState
                &outputs) noexcept override {
            lastEnabled.store(
                outputs.executorEnabled,
                std::memory_order_release);
        }

        std::uint32_t establishSafeOutputs() noexcept override {
            lastEnabled.store(false, std::memory_order_release);

            return 0;
        }

        [[nodiscard]] bool executionReady() const noexcept override {
            return readyForExecution.load(std::memory_order_acquire);
        }

        std::atomic<bool> lastEnabled{false};
        std::atomic<bool> readyForExecution{true};
    };

    struct HuanyangObservation {
        std::uint8_t control = 0;
        std::uint16_t frequency = 0;
        std::uint16_t outputFrequency = 0;
        std::uint16_t outputCurrent = 0;
        std::uint32_t parameterReads = 0;
        bool failExchange = false;
        bool corruptCrc = false;
        bool corruptFunction = false;
        bool corruptEcho = false;
        std::uint8_t controlStatus = 0;
        bool controlException = false;
        bool extraControlByte = false;
        std::atomic<bool> pauseAfterFrequency{false};
        std::atomic<bool> frequencyWritten{false};
        std::atomic<bool> releaseFrequency{false};
    };

    class FakeSerialTransport final
        : public ngc::physical::SerialTransport {
    public:
        explicit FakeSerialTransport(
            std::shared_ptr<HuanyangObservation> observation)
            : m_observation(std::move(observation)) { }

        bool exchange(
            const std::span<const std::uint8_t> request,
            const std::span<std::uint8_t> response,
            std::size_t &responseSize) noexcept override {
            responseSize = 0;
            if (m_observation->failExchange
                || request.size() < 6
                || request[0] != 1) {
                return false;
            }
            const auto requestCrc =
                ngc::physical::huanyangCrc16(
                    request.first(request.size() - 2));
            if (request[request.size() - 2]
                    != static_cast<std::uint8_t>(requestCrc)
                || request[request.size() - 1]
                    != static_cast<std::uint8_t>(
                        requestCrc >> 8)) {
                return false;
            }

            auto payload = std::array<std::uint8_t, 6>{};
            auto payloadSize = std::size_t{0};
            switch (request[1]) {
                case 0x01: {
                    const auto value = parameter(request[3]);
                    if (!value.has_value()) {
                        return false;
                    }
                    payload = {
                        1, 0x01, 3, request[3],
                        static_cast<std::uint8_t>(*value >> 8),
                        static_cast<std::uint8_t>(*value),
                    };
                    payloadSize = 6;
                    ++m_observation->parameterReads;
                    break;
                }
                case 0x03:
                    m_observation->control = request[3];
                    payload = {
                        1, 0x03, 1,
                        m_observation->controlStatus, 0, 0,
                    };
                    if (m_observation->controlException) {
                        payload[1] = 0x83;
                    }
                    if (m_observation->extraControlByte) {
                        payload[2] = 2;
                    }
                    payloadSize = 3 + payload[2];
                    break;
                case 0x04: {
                    const auto value = request[3] == 1
                        ? m_observation->outputFrequency
                        : m_observation->outputCurrent;
                    payload = {
                        1, 0x04, 3, request[3],
                        static_cast<std::uint8_t>(value >> 8),
                        static_cast<std::uint8_t>(value),
                    };
                    payloadSize = 6;
                    break;
                }
                case 0x05:
                    m_observation->frequency =
                        static_cast<std::uint16_t>(
                            request[3] << 8 | request[4]);
                    if (m_observation->pauseAfterFrequency.load(
                            std::memory_order_acquire)) {
                        m_observation->frequencyWritten.store(
                            true, std::memory_order_release);
                        m_observation->frequencyWritten.notify_one();
                        m_observation->releaseFrequency.wait(
                            false, std::memory_order_acquire);
                    }
                    payload = {
                        1, 0x05, 2, request[3], request[4], 0,
                    };
                    payloadSize = 5;
                    break;
                default: return false;
            }
            if (payloadSize + 2 > response.size()) {
                return false;
            }
            if (m_observation->corruptFunction) {
                payload[1] ^= 1;
            }
            if (m_observation->corruptEcho
                && payloadSize > 3) {
                payload[3] ^= 1;
            }
            std::ranges::copy(
                std::span(payload).first(payloadSize),
                response.begin());
            auto crc = ngc::physical::huanyangCrc16(
                response.first(payloadSize));
            if (m_observation->corruptCrc) {
                crc ^= 1;
            }
            response[payloadSize] =
                static_cast<std::uint8_t>(crc);
            response[payloadSize + 1] =
                static_cast<std::uint8_t>(crc >> 8);
            responseSize = payloadSize + 2;

            return true;
        }

    private:
        static std::optional<std::uint16_t> parameter(
            const std::uint8_t number) noexcept {
            switch (number) {
                case 4: return 40000;
                case 5: return 40000;
                case 11: return 1000;
                case 141: return 2200;
                case 142: return 100;
                case 143: return 2;
                case 144: return 3000;
                default: return std::nullopt;
            }
        }

        std::shared_ptr<HuanyangObservation> m_observation;
    };

    void waitFor(
        const auto &predicate,
        const std::string_view message) {
        const auto deadline =
            std::chrono::steady_clock::now() + 1s;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) {
                return;
            }
            std::this_thread::sleep_for(1ms);
        }

        throw std::runtime_error(std::string(message));
    }

    void testLoadsPhysicalBackendConfiguration() {
        const auto configuration =
            ngc::physical::loadPhysicalBackendConfiguration(
                std::filesystem::path(NGC_TEST_DIR)
                / "physical_backend.toml");
        require(
            configuration.has_value(),
            configuration.error_or(
                "physical backend configuration did not load"));
        require(
            configuration->motion.expectedBoard == "7i96",
            "physical configuration lost its Mesa motion role");
        require(
            configuration->runtime.realtimeEnabled
                && configuration->runtime.realtimeCpu == 3
                && configuration->runtime.realtimePriority == 98
                && configuration->runtime.lockMemory,
            "physical configuration lost its executor host policy");
        require(
            configuration->spindle.has_value(),
            "physical configuration lost its spindle role");
        const auto &spindle = *configuration->spindle;
        require(
            !spindle.enabled,
            "disabled spindle setting should be preserved");
        require(
            spindle.device == "/dev/ttyUSB0"
                && spindle.baud == 9600
                && spindle.dataBits == 8
                && spindle.parity
                    == ngc::physical::SerialParity::None
                && spindle.stopBits == 1
                && spindle.slaveAddress == 1,
            "legacy Huanyang serial settings changed");
        require(
            spindle.maximumSpeed == 24000.0
                && spindle.atSpeedTolerance == 0.02,
            "legacy Huanyang speed settings changed");
    }

    void testPhysicalIoPublishesSpindleOffServoThread() {
        auto observation =
            std::make_shared<SpindleObservation>();
        {
            auto io = ngc::PhysicalExecutorIo(
                std::make_unique<NullMotionIo>(),
                std::make_unique<ObservedSpindle>(
                    observation));
            auto outputs =
                ngc::ProductionExecutorOutputState{};
            outputs.executorEnabled = true;
            outputs.safeOutputsRequired = false;
            outputs.spindle = {
                .enabled = true,
                .direction = ngc::Direction::CW,
                .speed = 12000.0,
            };
            io.applyOutputs(outputs);
            waitFor(
                [&] {
                    return observation->commands.load(
                        std::memory_order_acquire) == 1;
                },
                "spindle worker did not apply desired state");
            require(
                observation->enabled.load(
                    std::memory_order_acquire)
                    && observation->speed.load(
                        std::memory_order_acquire)
                        == 12000.0,
                "spindle worker changed desired state");

            io.applyOutputs(outputs);
            std::this_thread::sleep_for(30ms);
            require(
                observation->commands.load(
                    std::memory_order_acquire) == 1,
                "unchanged spindle state was republished");

            static_cast<void>(io.establishSafeOutputs());
            require(
                observation->stops.load(
                        std::memory_order_acquire) != 0
                    && !observation->enabled.load(
                        std::memory_order_acquire),
                "physical I/O returned before establishing its safe spindle state");
        }
        require(
            observation->stops.load(
                std::memory_order_acquire) != 0
                && !observation->enabled.load(
                    std::memory_order_acquire),
            "spindle worker shutdown did not establish safe stop");
    }

    void testPhysicalIoForwardsMotionExecutionReadiness() {
        auto motion = std::make_unique<NullMotionIo>();
        auto *const observation = motion.get();
        ngc::PhysicalExecutorIo io(std::move(motion));
        require(io.executionReady(),
                "physical I/O did not forward ready motion state");

        observation->readyForExecution.store(
            false, std::memory_order_release);
        require(!io.executionReady(),
                "physical I/O did not forward blocked motion state");
    }

    void testSpindleWorkerPreservesCommandOrder() {
        auto observation =
            std::make_shared<SpindleObservation>();
        ngc::SpindleWorker worker(
            std::make_unique<ObservedSpindle>(observation), 100ms);
        worker.start();
        waitFor(
            [&] {
                return observation->polls.load(
                    std::memory_order_acquire) != 0;
            },
            "spindle worker did not begin polling");

        require(worker.tryRearmAndCommand({
                    .enabled = true,
                    .direction = ngc::Direction::CW,
                    .speed = 12000.0,
                })
                && worker.tryRearmAndCommand({})
                && worker.tryRearmAndCommand({
                    .enabled = true,
                    .direction = ngc::Direction::CCW,
                    .speed = 6000.0,
                }),
            "spindle worker rejected an ordered command burst");
        waitFor(
            [&] {
                return observation->commands.load(
                    std::memory_order_acquire) == 3;
            },
            "spindle worker dropped an ordered command");
        worker.stop();

        std::scoped_lock lock(observation->historyMutex);
        require(
            observation->history.size() == 3
                && observation->history[0].enabled
                && observation->history[0].direction
                    == ngc::Direction::CW
                && !observation->history[1].enabled
                && observation->history[2].enabled
                && observation->history[2].direction
                    == ngc::Direction::CCW,
            "spindle worker changed command order");
    }

    ngc::physical::HuanyangSpindleConfiguration
    huanyangConfiguration();

    void testSpindleSafeStopSupersedesQueuedCommands() {
        auto observation =
            std::make_shared<SpindleObservation>();
        observation->pauseCommand.store(
            true, std::memory_order_release);
        ngc::SpindleWorker worker(
            std::make_unique<ObservedSpindle>(observation));
        worker.start();
        waitFor(
            [&] {
                return observation->polls.load(
                    std::memory_order_acquire) != 0;
            },
            "spindle worker did not begin polling");

        require(worker.tryRearmAndCommand({
                    .enabled = true,
                    .direction = ngc::Direction::CW,
                    .speed = 12000.0,
                }),
            "spindle worker rejected the safe-stop fixture command");
        waitFor(
            [&] {
                return observation->commandEntered.load(
                    std::memory_order_acquire);
            },
            "spindle worker did not enter the fixture command");
        worker.establishSafeStop();
        observation->releaseCommand.store(
            true, std::memory_order_release);
        observation->releaseCommand.notify_one();
        require(
            worker.waitForSafeStop(),
            "spindle worker rejected an acknowledged safe stop");
        require(
            observation->stops.load(
                    std::memory_order_acquire) != 0
                && observation->commands.load(
                    std::memory_order_acquire) == 0,
            "spindle worker executed queued commands before its safe stop");
        observation->pauseCommand.store(
            false, std::memory_order_release);
        require(worker.tryRearmAndCommand({
                    .enabled = true,
                    .direction = ngc::Direction::CW,
                    .speed = 12000.0,
                }),
            "rearmed spindle worker rejected a command");
        waitFor(
            [&] {
                return observation->commands.load(
                    std::memory_order_acquire) == 1;
            },
            "rearmed spindle worker did not execute its command");
        worker.stop();
    }

    void testHuanyangSafeStopSuppressesRunAfterFrequency() {
        auto observation =
            std::make_shared<HuanyangObservation>();
        auto hardware =
            ngc::physical::HuanyangSpindleHardware::create(
                huanyangConfiguration(),
                std::make_unique<FakeSerialTransport>(
                    observation));
        require(hardware.has_value(),
                "Huanyang spindle did not initialize");

        auto safety = std::atomic<ngc::SpindleSafetyState>{
            ngc::SpindleSafetyState::Armed};
        observation->pauseAfterFrequency.store(
            true, std::memory_order_release);
        auto applied = std::atomic<bool>{false};
        auto command = std::thread([&] {
            applied.store((*hardware)->applyDesired({
                .enabled = true,
                .direction = ngc::Direction::CW,
                .speed = 12000.0,
            }, safety), std::memory_order_release);
        });
        observation->frequencyWritten.wait(
            false, std::memory_order_acquire);
        safety.store(
            ngc::SpindleSafetyState::StopRequested,
            std::memory_order_release);
        observation->releaseFrequency.store(
            true, std::memory_order_release);
        observation->releaseFrequency.notify_one();
        command.join();

        require(applied.load(std::memory_order_acquire)
                    && observation->control == 0x08,
                "Huanyang spindle issued Run after a safe-stop request");
    }

    void testSpindleBackpressureDiscardsQueuedCommands() {
        auto observation =
            std::make_shared<SpindleObservation>();
        ngc::SpindleWorker worker(
            std::make_unique<ObservedSpindle>(observation));
        const auto run = ngc::SpindleEvent{
            .enabled = true,
            .direction = ngc::Direction::CW,
            .speed = 12000.0,
        };
        for (auto index = 0; index < 16; ++index) {
            require(worker.tryRearmAndCommand(run),
                    "spindle backpressure fixture filled early");
        }
        require(!worker.tryRearmAndCommand(run)
                    && worker.faultCode()
                        == ngc::SPINDLE_COMMAND_BACKPRESSURE_FAULT,
                "full spindle queue did not latch backpressure");

        worker.start();
        waitFor(
            [&] {
                return observation->stops.load(
                    std::memory_order_acquire) != 0;
            },
            "spindle backpressure did not establish a safe stop");
        require(
            observation->commands.load(
                std::memory_order_acquire) == 0,
            "spindle backpressure executed an abandoned command");
        worker.stop();
    }

    void testSpindleCommunicationFailureEstablishesSafeStop() {
        auto observation =
            std::make_shared<SpindleObservation>();
        auto io = ngc::PhysicalExecutorIo(
            std::make_unique<NullMotionIo>(),
            std::make_unique<ObservedSpindle>(
                observation, true));
        auto outputs =
            ngc::ProductionExecutorOutputState{};
        outputs.executorEnabled = true;
        outputs.safeOutputsRequired = false;
        outputs.spindle = {
            .enabled = true,
            .direction = ngc::Direction::CCW,
            .speed = 6000.0,
        };
        io.applyOutputs(outputs);
        waitFor(
            [&] {
                return io.faultCode()
                    == ngc::SPINDLE_COMMUNICATION_FAULT;
            },
            "spindle communication failure did not latch");
        waitFor(
            [&] {
                return observation->stops.load(
                    std::memory_order_acquire) != 0;
            },
            "spindle communication failure did not stop hardware");
        require(
            !observation->enabled.load(
                std::memory_order_acquire),
            "faulted spindle did not retain safe state");
    }

    void testSpindleSafeStopFailureIsNotAcknowledged() {
        auto observation =
            std::make_shared<SpindleObservation>();
        auto io = ngc::PhysicalExecutorIo(
            std::make_unique<NullMotionIo>(),
            std::make_unique<ObservedSpindle>(
                observation, false, true));
        auto outputs =
            ngc::ProductionExecutorOutputState{};
        outputs.executorEnabled = true;
        outputs.safeOutputsRequired = false;
        outputs.spindle = {
            .enabled = true,
            .direction = ngc::Direction::CW,
            .speed = 12000.0,
        };
        io.applyOutputs(outputs);
        waitFor(
            [&] {
                return observation->enabled.load(
                    std::memory_order_acquire);
            },
            "safe-stop failure fixture did not start its spindle");

        static_cast<void>(io.establishSafeOutputs());

        require(
            io.faultCode() == ngc::SPINDLE_SAFE_STOP_FAULT,
            "failed spindle safe stop was not reported as a fault");
        require(
            observation->enabled.load(std::memory_order_acquire),
            "failed spindle safe stop was reported as successful");
    }

    ngc::physical::HuanyangSpindleConfiguration
    huanyangConfiguration() {
        return {
            .enabled = true,
            .device = "fake",
            .baud = 9600,
            .dataBits = 8,
            .parity = ngc::physical::SerialParity::None,
            .stopBits = 1,
            .slaveAddress = 1,
            .maximumSpeed = 24000.0,
            .atSpeedTolerance = 0.02,
        };
    }

    void testHuanyangCrcAndProtocolScaling() {
        const std::array stopRequest{
            std::uint8_t{1}, std::uint8_t{3},
            std::uint8_t{1}, std::uint8_t{8},
        };
        require(
            ngc::physical::huanyangCrc16(stopRequest) == 0x8EF1,
            "Huanyang CRC changed");

        auto observation =
            std::make_shared<HuanyangObservation>();
        auto hardware =
            ngc::physical::HuanyangSpindleHardware::create(
                huanyangConfiguration(),
                std::make_unique<FakeSerialTransport>(
                    observation));
        require(
            hardware.has_value(),
            hardware.error_or(
                "Huanyang spindle did not initialize"));
        require(
            observation->control == 0x08
                && observation->parameterReads == 7,
            "Huanyang initialization did not stop and read setup");
        const auto &setup = (*hardware)->setup();
        require(
            setup.baseFrequency == 400.0
                && setup.maximumFrequency == 400.0
                && setup.minimumFrequency == 10.0
                && setup.ratedVoltage == 220.0
                && setup.ratedCurrent == 10.0
                && setup.motorPoles == 2
                && setup.ratedSpeedAt50Hz == 3000.0
                && setup.ratedMaximumSpeed == 24000.0,
            "Huanyang setup values were scaled incorrectly");

        observation->controlStatus = 0x01;
        require(
            (*hardware)->applyDesired({
                .enabled = true,
                .direction = ngc::Direction::CW,
                .speed = 12000.0,
            }, ARMED_SPINDLE),
            "Huanyang forward command failed");
        require(
            observation->frequency == 20000
                && observation->control == 0x01,
            "Huanyang forward command used incorrect wire values");

        observation->outputFrequency = 20000;
        observation->outputCurrent = 75;
        auto status = ngc::SpindleHardwareStatus{};
        require(
            (*hardware)->pollStatus(status),
            "Huanyang status polling failed");
        require(
            status.communicationHealthy
                && status.atSpeed
                && std::abs(status.speed - 12000.0) < 1e-9
                && std::abs(status.current - 7.5) < 1e-9,
            "Huanyang status scaling was incorrect");

        observation->controlStatus = 0x0D;
        require(
            (*hardware)->applyDesired({
                .enabled = true,
                .direction = ngc::Direction::CCW,
                .speed = 6000.0,
            }, ARMED_SPINDLE),
            "Huanyang reverse command failed");
        require(
            observation->frequency == 10000
                && observation->control == 0x11,
            "Huanyang reverse command used incorrect wire values");

        // Stop accepted while reverse motion and braking are still reported.
        observation->controlStatus = 0x6C;
        require(
            (*hardware)->applyDesired({}, ARMED_SPINDLE),
            "Huanyang stop command failed");
        require(
            observation->control == 0x08,
            "Huanyang stop command used incorrect wire value");
        require((*hardware)->pollStatus(status) && status.speed > 0.0 && !status.atSpeed,
                "Stop acknowledgement replaced measured speed with zero");
    }

    void testHuanyangRejectsInvalidResponsesAndCommands() {
        auto observation =
            std::make_shared<HuanyangObservation>();
        auto hardware =
            ngc::physical::HuanyangSpindleHardware::create(
                huanyangConfiguration(),
                std::make_unique<FakeSerialTransport>(
                    observation));
        require(
            hardware.has_value(),
            "Huanyang spindle did not initialize");
        require(
            !(*hardware)->applyDesired({
                .enabled = true,
                .direction = ngc::Direction::CW,
                .speed = 24000.1,
            }, ARMED_SPINDLE),
            "Huanyang spindle accepted excessive speed");

        observation->corruptCrc = true;
        auto status = ngc::SpindleHardwareStatus{};
        require(
            !(*hardware)->pollStatus(status),
            "Huanyang spindle accepted a corrupt response");
        observation->corruptCrc = false;
        observation->corruptFunction = true;
        require(
            !(*hardware)->pollStatus(status),
            "Huanyang spindle accepted the wrong function");
        observation->corruptFunction = false;
        observation->corruptEcho = true;
        require(
            !(*hardware)->pollStatus(status),
            "Huanyang spindle accepted the wrong selector echo");
        observation->corruptEcho = false;
        observation->failExchange = true;
        require(
            !(*hardware)->safeStop(),
            "Huanyang safe stop accepted a failed exchange");
        require(
            observation->control == 0x08,
            "failed Huanyang safe stop changed prior safe state");
    }

    void testHuanyangRejectsControlErrorAcknowledgements() {
        auto startupObservation =
            std::make_shared<HuanyangObservation>();
        startupObservation->controlStatus = 1;
        const auto rejectedStartup =
            ngc::physical::HuanyangSpindleHardware::create(
                huanyangConfiguration(),
                std::make_unique<FakeSerialTransport>(
                    startupObservation));
        require(
            !rejectedStartup.has_value() && startupObservation->parameterReads == 0,
            "Huanyang spindle accepted a rejected startup stop");

        auto observation =
            std::make_shared<HuanyangObservation>();
        auto hardware =
            ngc::physical::HuanyangSpindleHardware::create(
                huanyangConfiguration(),
                std::make_unique<FakeSerialTransport>(
                    observation));
        require(
            hardware.has_value(),
            "Huanyang spindle did not initialize");

        const auto forward = ngc::SpindleEvent{
            .enabled = true,
            .direction = ngc::Direction::CW,
            .speed = 12000.0,
        };
        auto reverse = forward;
        reverse.direction = ngc::Direction::CCW;

        observation->controlStatus = 0x08;
        require(!(*hardware)->applyDesired(forward, ARMED_SPINDLE), "running alone acknowledged forward Run");
        observation->controlStatus = 0x05;
        require(!(*hardware)->applyDesired(forward, ARMED_SPINDLE), "reverse acknowledged forward Run");
        observation->controlStatus = 0x01;
        require(!(*hardware)->applyDesired(reverse, ARMED_SPINDLE), "forward acknowledged reverse Run");
        require(!(*hardware)->applyDesired({}, ARMED_SPINDLE), "Huanyang spindle accepted a rejected stop command");
        require(!(*hardware)->safeStop(), "Run acknowledged a safe stop");
        observation->controlStatus = 0x02;
        require(!(*hardware)->safeStop(), "Jog acknowledged a safe stop");
        observation->controlStatus = 0x03;
        require(!(*hardware)->applyDesired(forward, ARMED_SPINDLE), "Jog acknowledged forward Run");

        observation->controlStatus = 0;
        observation->controlException = true;
        require(!(*hardware)->safeStop(), "Huanyang exception acknowledged Stop");
        observation->controlException = false;
        observation->extraControlByte = true;
        require(!(*hardware)->safeStop(), "oversized CNST payload acknowledged Stop");
        observation->extraControlByte = false;
        observation->corruptCrc = true;
        require(!(*hardware)->safeStop(), "corrupt CNST acknowledged Stop");
        observation->corruptCrc = false;

        // A stopped CNST rejects Run but acknowledges the worker's recovery Stop.
        ngc::SpindleWorker worker(std::move(*hardware));
        require(worker.tryRearmAndCommand(forward), "worker rejected fixture command");
        worker.start();
        waitFor([&] { return worker.faultCode() == ngc::SPINDLE_COMMUNICATION_FAULT; },
                "rejected Run did not fault the worker");
        worker.stop();
        require(worker.waitForSafeStop() && observation->control == 0x08, "worker did not recover with Stop");

        auto shutdownObservation = std::make_shared<HuanyangObservation>();
        auto shutdown = ngc::physical::HuanyangSpindleHardware::create(
            huanyangConfiguration(), std::make_unique<FakeSerialTransport>(shutdownObservation));
        require(shutdown.has_value(), "shutdown fixture did not initialize");
        shutdownObservation->controlStatus = 0x01;
        shutdownObservation->outputFrequency = 20000;
        ngc::SpindleWorker shutdownWorker(std::move(*shutdown));
        require(shutdownWorker.tryRearmAndCommand(forward), "worker rejected shutdown fixture Run");
        shutdownWorker.start();
        waitFor([&] { return shutdownWorker.status().atSpeed; }, "shutdown fixture did not reach speed");
        shutdownWorker.stop();
        require(!shutdownWorker.waitForSafeStop() && shutdownWorker.faultCode() == ngc::SPINDLE_SAFE_STOP_FAULT,
                "worker acknowledged rejected shutdown Stop");
    }

#ifdef __linux__
    void testPosixSerialTransportWithPseudoTerminal() {
        const auto master = posix_openpt(
            O_RDWR | O_NOCTTY | O_CLOEXEC);
        require(master >= 0, "failed to open pseudo-terminal");
        require(
            grantpt(master) == 0 && unlockpt(master) == 0,
            "failed to prepare pseudo-terminal");
        const auto *slaveName = ptsname(master);
        require(
            slaveName != nullptr,
            "failed to resolve pseudo-terminal slave");

        auto configuration = huanyangConfiguration();
        configuration.device = slaveName;
        auto transport = ngc::physical::openSerialTransport(
            configuration, 50ms);
        require(
            transport.has_value(),
            transport.error_or(
                "failed to open pseudo-terminal transport"));

        const std::array request{
            std::uint8_t{1}, std::uint8_t{3},
            std::uint8_t{1}, std::uint8_t{8},
            std::uint8_t{0xF1}, std::uint8_t{0x8E},
        };
        auto responderSucceeded = std::atomic<bool>{false};
        auto responder = std::thread([&] {
            auto descriptor = pollfd{
                .fd = master,
                .events = POLLIN,
                .revents = 0,
            };
            if (poll(&descriptor, 1, 1000) <= 0) {
                return;
            }
            auto received =
                std::array<std::uint8_t, request.size()>{};
            const auto count = read(
                master, received.data(), received.size());
            if (count != static_cast<ssize_t>(received.size())
                || received != request) {
                return;
            }
            auto response = std::array<std::uint8_t, 6>{
                1, 3, 1, 8, 0, 0,
            };
            const auto crc = ngc::physical::huanyangCrc16(
                std::span(response).first(4));
            response[4] = static_cast<std::uint8_t>(crc);
            response[5] =
                static_cast<std::uint8_t>(crc >> 8);
            if (write(
                    master, response.data(), response.size())
                == static_cast<ssize_t>(response.size())) {
                responderSucceeded.store(
                    true, std::memory_order_release);
            }
        });

        auto response = std::array<std::uint8_t, 8>{};
        auto responseSize = std::size_t{0};
        const auto exchanged = (*transport)->exchange(
            request, response, responseSize);
        responder.join();
        require(
            exchanged
                && responderSucceeded.load(
                    std::memory_order_acquire)
                && responseSize == 6
                && response[0] == 1
                && response[1] == 3
                && response[2] == 1
                && response[3] == 8,
            "pseudo-terminal serial exchange failed");

        const auto timeoutStart =
            std::chrono::steady_clock::now();
        require(
            !(*transport)->exchange(
                request, response, responseSize),
            "serial transport did not time out");
        require(
            std::chrono::steady_clock::now() - timeoutStart
                < 500ms,
            "serial timeout exceeded its bound");

        close(master);
        require(
            !(*transport)->exchange(
                request, response, responseSize),
            "serial transport accepted a disconnected peer");
    }
#endif
}

int main() {
    try {
        testLoadsPhysicalBackendConfiguration();
        testPhysicalIoPublishesSpindleOffServoThread();
        testPhysicalIoForwardsMotionExecutionReadiness();
        testSpindleWorkerPreservesCommandOrder();
        testSpindleSafeStopSupersedesQueuedCommands();
        testSpindleBackpressureDiscardsQueuedCommands();
        testSpindleCommunicationFailureEstablishesSafeStop();
        testSpindleSafeStopFailureIsNotAcknowledged();
        testHuanyangSafeStopSuppressesRunAfterFrequency();
        testHuanyangCrcAndProtocolScaling();
        testHuanyangRejectsInvalidResponsesAndCommands();
        testHuanyangRejectsControlErrorAcknowledgements();
#ifdef __linux__
        testPosixSerialTransportWithPseudoTerminal();
#endif
    } catch (const std::exception &error) {
        std::println(
            stderr, "physical backend test failed: {}",
            error.what());

        return 1;
    }

    std::println("physical backend tests passed");

    return 0;
}
