#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <exception>
#include <expected>
#include <format>
#include <fstream>
#include <filesystem>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <mutex>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_set>
#include <vector>

#include "evaluator/Evaluator.h"
#include "evaluator/InterpreterSession.h"
#include "evaluator/Preamble.h"
#include "machine/Machine.h"
#include "machine/MachineAxis.h"
#include "machine/MachineConfiguration.h"
#include "machine/ArcInterpolation.h"
#include "machine/BackendLifecycleController.h"
#include "machine/HomingController.h"
#include "machine/InProcessSimulationRuntime.h"
#include "machine/MachineSession.h"
#include "machine/TrajectoryCompiler.h"
#include "machine/MockMotionBackend.h"
#include "machine/OwningSpscChannel.h"
#include "machine/PreparedGeometry.h"
#include "machine/PresentationTracker.h"
#include "machine/WindowExecutionAccounting.h"
#include "machine/SimulationExecutor.h"
#ifdef __linux__
#include "machine/HostedExecutorRuntime.h"
#include "machine/IpcExecutorBridge.h"
#endif
#include "machine/SpscChannel.h"
#include "machine/SplineHandleOptimization.h"
#include "machine/ToolTable.h"
#include "memory/Memory.h"
#include "memory/ParameterStore.h"
#include "parser/Program.h"
#include "path_tempo/Planner.h"
#include "path_tempo/Types.h"
#include "machine/MachineSessionManager.h"
#include "Worker.h"
#include "gui/MachineSessionView.h"
#include "test/BackendConformance.h"

namespace {
    constexpr double EPSILON = 1e-9;
    constexpr ngc::Machine::Unit UNIT = ngc::Machine::Unit::Inch;

    void require(const bool condition, const std::string_view message);

    void testMachineAxisPositionComponentAccess() {
        ngc::position_t position{1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
        constexpr std::array axes{
            ngc::Machine::Axis::X,
            ngc::Machine::Axis::Y,
            ngc::Machine::Axis::Z,
            ngc::Machine::Axis::A,
            ngc::Machine::Axis::B,
            ngc::Machine::Axis::C,
        };

        const auto &constPosition = position;
        for (std::size_t index = 0; index < axes.size(); ++index) {
            require(ngc::machineAxisPositionComponent(constPosition, axes[index])
                        == static_cast<double>(index + 1),
                    "const machine-axis component access should select the requested axis");
            ngc::machineAxisPositionComponent(position, axes[index]) += 10.0;
        }

        require(position.x == 11.0 && position.y == 12.0 && position.z == 13.0
                    && position.a == 14.0 && position.b == 15.0 && position.c == 16.0,
                "mutable machine-axis component access should select the requested axis");
    }

    class CountingBackendRuntime final : public ngc::BackendRuntime {
    public:
        explicit CountingBackendRuntime(const bool failStart = false)
            : m_failStart(failStart) { }

        ngc::MotionBackend &endpoint() noexcept override {
            return m_backend;
        }

        void start() override {
            ++startCalls;
            if (m_failStart) {
                throw std::runtime_error("fixture runtime failed to start");
            }
            started = true;
        }

        ngc::BackendStopResult stop() noexcept override {
            ++stopCalls;
            started = false;
            m_backend.advance(0.0);
            auto snapshot = ngc::ExecutionSnapshot{};
            while (m_backend.tryTakeSnapshot(snapshot)) { }

            return snapshot;
        }

        [[nodiscard]] ngc::BackendCapabilities capabilities() const noexcept override {
            return {};
        }

        [[nodiscard]] bool prepareTriggeredJointMove(
            const ngc::TriggeredJointMove &) noexcept override {
            return true;
        }

        void serviceImmediate() override {
            m_backend.advance(0.0);
        }

        [[nodiscard]] std::uint64_t advanceServiceMotionPeriod() override {
            static_cast<void>(m_backend.advanceTick(0.001, true));

            return 1;
        }

        void waitForServiceMotion() override { }

        ngc::MockMotionBackend m_backend;
        std::size_t startCalls = 0;
        std::size_t stopCalls = 0;
        bool started = false;

    private:
        bool m_failStart;
    };

    class NoTriggerSimulationRuntime final : public ngc::BackendRuntime {
    public:
        explicit NoTriggerSimulationRuntime(
            const ngc::MachineConfiguration &configuration)
            : m_executor(configuration.simulation.servoPeriod, configuration) { }

        ngc::MotionBackend &endpoint() noexcept override {
            return m_executor;
        }

        void start() override { }
        ngc::BackendStopResult stop() noexcept override {
            m_executor.serviceImmediate();
            auto snapshot = ngc::ExecutionSnapshot{};
            while (m_executor.tryTakeSnapshot(snapshot)) { }

            return snapshot;
        }

        [[nodiscard]] ngc::BackendCapabilities capabilities() const noexcept override {
            return {};
        }

        [[nodiscard]] bool prepareTriggeredJointMove(
            const ngc::TriggeredJointMove &) noexcept override {
            return true;
        }

        void serviceImmediate() override {
            m_executor.serviceImmediate();
        }

        [[nodiscard]] std::uint64_t advanceServiceMotionPeriod() override {
            (void)m_executor.advanceTick();

            return 1;
        }

        void waitForServiceMotion() override { }

    private:
        ngc::SimulationExecutor m_executor;
    };

    class FailingControlBackend final : public ngc::MotionBackend {
    public:
        enum class Failure { JogUpdate, JogStop, JogUpdateAndStopDemand };

        FailingControlBackend(ngc::MotionBackend &backend, const Failure failure)
            : m_backend(backend), m_failure(failure) { }

        ngc::PublishResult tryPublish(const ngc::ExecutionItem &item) noexcept override {
            return m_backend.tryPublish(item);
        }

        ngc::DemandPublishResult publishDemand(
            const ngc::ExecutorDemand &demand) noexcept override {
            if (demandCount < demands.size()) {
                demands[demandCount++] = demand;
            }
            if (m_failure == Failure::JogUpdateAndStopDemand
                && demand.mode == ngc::ExecutorDemandMode::Stop) {
                return ngc::DemandPublishResult::Unavailable;
            }

            return m_backend.publishDemand(demand);
        }

        ngc::SubmitResult trySubmit(const ngc::ControlRequest &request) noexcept override {
            const auto shouldFail = !failed && (m_failure != Failure::JogStop
                ? std::holds_alternative<ngc::SetContinuousJogVelocityRequest>(request)
                : std::holds_alternative<ngc::StopJogRequest>(request));
            if (shouldFail) {
                failed = true;

                return ngc::SubmitResult::Full;
            }

            return m_backend.trySubmit(request);
        }

        bool tryTakeEvent(ngc::ExecutionEvent &event) noexcept override {
            return m_backend.tryTakeEvent(event);
        }

        bool tryTakeSnapshot(ngc::ExecutionSnapshot &snapshot) noexcept override {
            return m_backend.tryTakeSnapshot(snapshot);
        }

        std::array<ngc::ExecutorDemand, 16> demands{};
        std::size_t demandCount = 0;
        bool failed = false;

    private:
        ngc::MotionBackend &m_backend;
        Failure m_failure;
    };

#ifdef __linux__
    class ScheduledTriggerProductionExecutorIo final
        : public ngc::ProductionExecutorIo {
    public:
        void sampleDigitalInputs(
            const ngc::ProductionExecutorMotionContext &,
            ngc::ProductionExecutorDigitalInputs &inputs) noexcept override {
            std::scoped_lock lock(m_mutex);
            if (m_ticksUntilTrigger != 0 && --m_ticksUntilTrigger == 0) {
                for (const auto &trigger : m_triggers) {
                    m_inputs[trigger.input] =
                        trigger.condition == ngc::InputCondition::Active
                        || trigger.condition == ngc::InputCondition::RisingEdge;
                }
            }
            inputs = m_inputs;
        }

        void applyOutputs(
            const ngc::ProductionExecutorOutputState &) noexcept override { }

        std::uint32_t establishSafeOutputs() noexcept override {
            return 0;
        }

        [[nodiscard]] bool prepareTriggeredJointMove(
            const ngc::TriggeredJointMove &move) noexcept override {
            std::scoped_lock lock(m_mutex);
            m_triggers.assign(move.triggers.begin(), move.triggers.end());
            m_ticksUntilTrigger = (move.checkTriggersAtStart
                || m_triggers.empty()) ? 0 : 20;
            for (const auto &trigger : m_triggers) {
                m_inputs[trigger.input] =
                    move.checkTriggersAtStart
                    ? trigger.condition == ngc::InputCondition::Active
                        || trigger.condition == ngc::InputCondition::RisingEdge
                    : trigger.condition == ngc::InputCondition::Inactive
                        || trigger.condition == ngc::InputCondition::FallingEdge;
            }

            return true;
        }

    private:
        std::mutex m_mutex;
        ngc::ProductionExecutorDigitalInputs m_inputs;
        std::vector<ngc::JointTrigger> m_triggers;
        std::uint32_t m_ticksUntilTrigger = 0;
    };

    class ObservingProductionExecutorIo final
        : public ngc::ProductionExecutorIo {
    public:
        explicit ObservingProductionExecutorIo(
            const std::uint32_t fault = 0,
            const std::uint32_t safeOutputFault = 0) noexcept
            : m_fault(fault), m_safeOutputFault(safeOutputFault) { }

        void sampleDigitalInputs(
            const ngc::ProductionExecutorMotionContext &,
            ngc::ProductionExecutorDigitalInputs &inputs) noexcept override {
            inputs.reset();
        }

        void applyOutputs(
            const ngc::ProductionExecutorOutputState &outputs) noexcept override {
            lastOutputs = outputs;
        }

        std::uint32_t establishSafeOutputs() noexcept override {
            lastOutputs = {};
            safeOutputsEstablished = true;

            return m_safeOutputFault;
        }

        [[nodiscard]] bool executionReady() const noexcept override {
            return readyForExecution;
        }

        [[nodiscard]] std::uint32_t faultCode() const noexcept override {
            return m_fault;
        }

        static constexpr std::uint32_t TEST_FAULT = 0x1234'5678;
        static constexpr std::uint32_t TEST_SAFE_OUTPUT_FAULT = 0x1234'5679;
        ngc::ProductionExecutorOutputState lastOutputs;
        bool safeOutputsEstablished = false;
        bool readyForExecution = true;

    private:
        std::uint32_t m_fault;
        std::uint32_t m_safeOutputFault;
    };
#endif

    constexpr std::string_view HELLO_FIXTURE=R"NGC(
%
let #hello = 12345
print["hello.ngc"]
%nothing after here matters
)NGC";

    constexpr std::string_view WORLD_FIXTURE="let #world = 12345\n";

    constexpr std::string_view TOOL_CHANGE_FIXTURE=R"NGC(
sub _tool_change[#tool_number] {
    G90
    G49
    G20
    G53 G0 Z#5163
    G10 L2 P9 X#5381 Y#5382 Z#5383
    G59.3
    G0 X0 Y0
    G0 Z4
    G38.3 F50 Z0
    if #5070 == 0 { return 0 }
    G91 G0 Z0.25
    G90 G38.3 F10 Z0
    if #5070 == 0 { return 0 }
    G53 G0 Z#5163
    return 1
}
)NGC";

    ngc::ToolTable fixtureToolTable() {
        ngc::ToolTable tools;
        tools.set(1,{.number=1,.x=0,.y=0,.z=2.0,.a=0,.b=0,.c=0,
                     .diameter=0.1,.comment={}});
        tools.set(2,{.number=2,.x=0,.y=0,.z=2.0,.a=0,.b=0,.c=0,
                     .diameter=0.25,.comment="fixture tool"});
        tools.set(13,{.number=13,.x=0,.y=0,.z=2.0,.a=0,.b=0,.c=0,
                      .diameter=0.125,.comment={}});
        return tools;
    }

    std::vector<std::tuple<std::string,std::string>> fixturePrograms(std::string main,
                                                                      std::string name) {
        return {{std::string(HELLO_FIXTURE),"fixture/hello.ngc"},
                {std::string(WORLD_FIXTURE),"fixture/world.ngc"},
                {std::string(TOOL_CHANGE_FIXTURE),"fixture/tool_change.ngc"},
                {std::move(main),std::move(name)}};
    }

    void compileSession(ngc::InterpreterSession &session, std::string_view source);

    std::string boundedPreviewFixture(const int commands,const bool exactStop) {
        std::string source=exactStop?"G61\n":"G64 P0.005\n";
        source+="G90 G1 F60\n";
        for(int command=0;command<commands;++command)
            source+=std::format("G1 X{} Y{}\n",command%2,(command/2)%2);
        return source;
    }

    std::expected<ngc::MachineConfiguration, std::string> fixtureMachineConfiguration() {
        return ngc::loadMachineConfiguration(NGC_TEST_DIR "/simulation.toml");
    }

    void require(const bool condition, const std::string_view message) {
        if(!condition) {
            throw std::runtime_error(std::string(message));
        }
    }

    void requireNear(const double actual, const double expected, const std::string_view message) {
        require(std::abs(actual - expected) < EPSILON, message);
    }

    std::vector<ngc::MachineCommand> execute(ngc::Machine &machine, const std::string_view source) {
        ngc::Program program(std::string(source), "test.ngc");
        const auto compiled = program.compile();
        require(compiled.has_value(), compiled ? "" : compiled.error().text());
        std::vector<ngc::MachineCommand> commands;

        const std::function callback = [&](std::unique_ptr<const ngc::EvaluatorMessage> message, ngc::Evaluator &) {
            if(const auto block = message->as<ngc::BlockMessage>()) {
                auto emitted = machine.executeBlock(block->block());
                commands.insert(commands.end(), std::make_move_iterator(emitted.begin()), std::make_move_iterator(emitted.end()));
            }
        };

        ngc::Evaluator evaluator(machine.memory(), callback);
        const ngc::Preamble preamble(machine.memory());
        evaluator.executeFirstPass(preamble.statements());
        evaluator.executeFirstPass(program.statements());
        evaluator.executeSecondPass(program.statements());
        return commands;
    }

    std::vector<ngc::MachineCommand> run(const std::string_view source) {
        ngc::Machine machine(UNIT);
        return execute(machine, source);
    }

    void testRapidAndFeedMove() {
        const auto commands = run("G0 X10\nG1 F120 X20\n");
        require(commands.size() == 2, "expected two line moves");

        const auto *rapid = std::get_if<ngc::MoveLine>(&commands[0]);
        const auto *feed = std::get_if<ngc::MoveLine>(&commands[1]);
        require(rapid != nullptr && feed != nullptr, "expected line moves");
        requireNear(rapid->speed(), -1.0, "G0 must retain the rapid sentinel");
        requireNear(rapid->to().x, 10.0, "G0 endpoint is incorrect");
        requireNear(feed->speed(), 120.0, "G1 must use the programmed feedrate");
        requireNear(feed->from().x, 10.0, "G1 start point is incorrect");
        requireNear(feed->to().x, 20.0, "G1 endpoint is incorrect");
    }

    void testMachineCommandMotionHelpers() {
        const ngc::position_t from{1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
        const ngc::position_t to{7.0, 8.0, 9.0, 10.0, 11.0, 12.0};
        struct ClassificationCase {
            ngc::MachineCommand command;
            bool continuous;
        };
        const std::array cases{
            ClassificationCase{ngc::MoveLine{from, to, 60.0}, true},
            ClassificationCase{ngc::MoveLine{from, to, -1.0}, false},
            ClassificationCase{ngc::MoveLine{from, to, 0.0}, false},
            ClassificationCase{ngc::MoveLine{from, to, 60.0, true}, false},
            ClassificationCase{ngc::MoveArc{from, to, {}, {0.0, 0.0, 1.0}, 60.0}, true},
            ClassificationCase{ngc::MoveArc{from, to, {}, {0.0, 0.0, 1.0}, 0.0}, false},
            ClassificationCase{ngc::ProbeMove{1, from, to, 60.0, true, true}, false},
            ClassificationCase{ngc::SpindleStop{}, false},
        };
        for (const auto &[command, continuous] : cases) {
            require(!ngc::isContinuousMotion(command, ngc::ExecutablePathMode::ExactStop),
                    "exact-stop mode classified a command as continuous motion");
            require(ngc::isContinuousMotion(command, ngc::ExecutablePathMode::Continuous) == continuous,
                    "continuous-path command classification mismatch");
        }

        for (const auto &command : {cases[0].command, cases[4].command}) {
            require(ngc::motionStart(command).has_value() && ngc::motionStart(command)->x == from.x,
                    "ordinary motion start extraction failed");
            require(ngc::motionEnd(command).has_value() && ngc::motionEnd(command)->c == to.c,
                    "ordinary motion end extraction failed");
        }
        for (const auto &command : {cases[6].command, cases[7].command}) {
            require(!ngc::motionStart(command) && !ngc::motionEnd(command),
                    "nonordinary command exposed ordinary motion endpoints");
        }
    }

    void testG64IsAnInertPathModeFlag() {
        ngc::Machine machine(UNIT);
        const auto commands = execute(machine, "G21 G64 P1\nG1 F120 X1\n");
        require(commands.size() == 1 && std::holds_alternative<ngc::MoveLine>(commands.front()),
                "G64 should not alter or add machine commands");
        require(machine.state().modePath == ngc::GCPath::G64, "G64 should become the active path mode");
        const auto modalCodes = machine.activeModalGCodes();
        require(std::ranges::find(modalCodes, "G64") != modalCodes.end(),
                "G64 should be reported in active modal state");
        require(machine.pathTolerance().has_value(), "G64 P should establish a path tolerance");
        requireNear(*machine.pathTolerance(), 1.0 / 25.4,
                    "G64 P should be converted into configured machine units");

        execute(machine, "G61\n");
        require(!machine.pathTolerance(), "leaving G64 should clear its path tolerance");
    }

    void testG64BlendScaleGeometryProgramIsValid() {
        auto source=boundedPreviewFixture(35,false);
        source+="G0 X3 Y0\nG3 X4 Y1 I0 J1\nG1 X5 Y1\n";
        ngc::Machine machine(UNIT);
        const auto commands=execute(machine,source);
        require(commands.size()>=30,"G64 blend-scale test should retain all geometry sections");
        require(std::ranges::any_of(commands,[](const auto &command) {
            return std::holds_alternative<ngc::MoveArc>(command);
        }),"G64 blend-scale test should exercise arc junctions");
    }

    void testMemoryStackBounds() {
        ngc::Memory memory;
        const auto address = memory.push(12.5);
        requireNear(*memory.read(address), 12.5, "stack value should be readable");

        const auto invalid = memory.read(address + 1);
        require(!invalid && invalid.error() == ngc::Memory::Error::INVALID_STACK_ADDRESS,
                "an out-of-range stack address should return INVALID_STACK_ADDRESS");

        requireNear(memory.pop(), 12.5, "stack pop should return the last value");
        try {
            static_cast<void>(memory.pop());
            require(false, "popping an empty stack should fail");
        } catch(const std::logic_error &) {
        }
    }

    void testNumericParameterAddressesMustBeIntegers() {
        const auto commands = run("#[100.0] = 2\nG1 F60 X#100\n");
        require(commands.size() == 1 && std::get<ngc::MoveLine>(commands.front()).to().x == 2.0,
                "an exactly integral parameter address should be accepted");

        for (const std::string_view source : { "#[100.5] = 1\n", "G1 F60 X#[100.5]\n", "#[0/0] = 1\n" }) {
            bool rejected = false;
            try {
                static_cast<void>(run(source));
            } catch (const std::exception &) {
                rejected = true;
            }
            require(rejected, "an invalid parameter address should be rejected");
        }
    }

    void testPersistentParameterCodec() {
        ngc::Memory memory;
        memory.init(ngc::gVars);
        const auto g54X = memory.deref(ngc::Var::G54_X);
        const auto exactValue = std::nextafter(7.25, 8.0);
        require(memory.write(g54X, exactValue, true).has_value(),
                "persistent fixture value should be writable internally");
        require(memory.write(1, 123.0).has_value(),
                "volatile user parameter should be writable");

        const auto persistent = memory.persistentParameters();
        require(std::ranges::find(persistent, g54X, &ngc::Memory::PersistentParameter::address)
                    != persistent.end(),
                "predefined nonvolatile parameters should be exported");
        require(std::ranges::find(persistent, 1U, &ngc::Memory::PersistentParameter::address)
                    == persistent.end(),
                "ordinary user parameters should not be exported");
        require(std::ranges::find(
                    persistent, memory.deref(ngc::Var::TASK),
                    &ngc::Memory::PersistentParameter::address) == persistent.end(),
                "_task should not be exported");

        const auto serialized = ngc::serializePersistentParameters(UNIT, persistent);
        require(serialized.starts_with("NGC_PARAMETERS 1\nunit inch\n"),
                "persistent parameters should use the version-1 header");
        auto parsed = ngc::parsePersistentParameters(serialized, UNIT, memory);
        require(parsed.has_value(), parsed ? "" : parsed.error());
        require(*parsed == persistent, "persistent doubles should round trip exactly");

        ngc::Machine restored(UNIT);
        require(restored.memory().applyPersistentParameters(*parsed).has_value(),
                "validated persistent parameters should apply");
        restored.beginProgramRun();
        requireNear(restored.workOffset().x, exactValue,
                    "a new program run should activate the restored WCS memory");

        const auto withComments = std::format(
            "# saved values\n\nNGC_PARAMETERS 1\nunit inch\n{} {} # active X offset",
            g54X, exactValue);
        parsed = ngc::parsePersistentParameters(withComments, UNIT, memory);
        require(parsed.has_value() && parsed->size() == 1,
                "comments, blank lines, and a final unterminated record should be accepted");

        require(!ngc::parsePersistentParameters(
                    "NGC_PARAMETERS 2\nunit inch\n", UNIT, memory),
                "unknown parameter-file versions should be rejected");
        require(!ngc::parsePersistentParameters(
                    "NGC_PARAMETERS 1\nunit mm\n", UNIT, memory),
                "parameter-file unit mismatches should be rejected");
        require(!ngc::parsePersistentParameters(
                    "NGC_PARAMETERS 1\nunit inch\n1 5\n", UNIT, memory),
                "volatile parameter addresses should be rejected");
        require(!ngc::parsePersistentParameters(
                    std::format("NGC_PARAMETERS 1\nunit inch\n{} 1\n{} 2\n", g54X, g54X),
                    UNIT, memory),
                "duplicate parameter addresses should be rejected");
        require(!ngc::parsePersistentParameters(
                    std::format("NGC_PARAMETERS 1\nunit inch\n{} 1garbage\n", g54X),
                    UNIT, memory),
                "parameter values with trailing text should be rejected");
        require(!ngc::parsePersistentParameters(
                    std::format("NGC_PARAMETERS 1\nunit inch\n{} inf\n", g54X),
                    UNIT, memory),
                "non-finite parameter values should be rejected");
        require(!ngc::parsePersistentParameters(
                    std::format("NGC_PARAMETERS 1\nunit inch\n{} 10\n",
                                memory.deref(ngc::Var::COORDSYS)),
                    UNIT, memory),
                "invalid active coordinate systems should be rejected before application");
    }

    void testPersistentParameterFilesAreAtomicAndIsolated() {
        const auto root = std::filesystem::temp_directory_path();
        const auto simulationPath = root / "ngc-simulation-parameters-test.var";
        const auto machinePath = root / "ngc-machine-parameters-test.var";
        std::filesystem::remove(simulationPath);
        std::filesystem::remove(machinePath);

        ngc::Memory simulation;
        ngc::Memory machine;
        simulation.init(ngc::gVars);
        machine.init(ngc::gVars);
        const auto address = simulation.deref(ngc::Var::G54_X);
        require(simulation.write(address, 12.5, true).has_value()
                && machine.write(address, -3.25, true).has_value(),
                "isolated parameter fixtures should be writable internally");
        require(ngc::savePersistentParameters(simulationPath, UNIT, simulation).has_value(),
                "Simulation parameter store should save");
        require(ngc::savePersistentParameters(machinePath, UNIT, machine).has_value(),
                "Machine parameter store should save");

        ngc::Memory loadedSimulation;
        ngc::Memory loadedMachine;
        loadedSimulation.init(ngc::gVars);
        loadedMachine.init(ngc::gVars);
        require(ngc::loadPersistentParameters(
                    simulationPath, UNIT, loadedSimulation).has_value(),
                "Simulation parameter store should load");
        require(ngc::loadPersistentParameters(machinePath, UNIT, loadedMachine).has_value(),
                "Machine parameter store should load");
        requireNear(*loadedSimulation.read(address), 12.5,
                    "Simulation parameters should remain isolated");
        requireNear(*loadedMachine.read(address), -3.25,
                    "Machine parameters should remain isolated");

        {
            std::ofstream corrupt(simulationPath, std::ios::binary | std::ios::trunc);
            corrupt << "NGC_PARAMETERS 1\nunit inch\n" << address << " 99\n"
                    << address << " truncated";
        }
        const auto prior = *loadedSimulation.read(address);
        require(!ngc::loadPersistentParameters(simulationPath, UNIT, loadedSimulation),
                "a corrupt parameter store should fail");
        requireNear(*loadedSimulation.read(address), prior,
                    "a failed load should not apply a valid prefix");

        std::filesystem::remove(simulationPath);
        std::filesystem::remove(machinePath);
    }

    void testSimulationPersistsCoordinateSystemAtCompletion() {
        const auto path = std::filesystem::temp_directory_path()
            / "ngc-simulation-coordinate-system-test.var";
        std::filesystem::remove(path);

        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        require(worker.setPersistentParameterStorePath(authority, path).has_value(),
                "idle Simulation should accept its parameter-store path");
        require(worker.start(
                    authority, {{"G59.3\n", "persistent-coordinate-system.ngc"}}, {}),
                "coordinate-system persistence program should start");

        auto snapshot = worker.snapshot();
        for (auto attempt = 0; attempt < 5000
             && snapshot.status != ngc::SimulationStatus::Completed
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Completed,
                snapshot.error.empty() ? "coordinate-system persistence program should complete"
                                       : snapshot.error);
        const auto stored = ngc::readFile(path);
        require(stored.has_value(), stored ? "" : stored.error().what());
        require(stored->find("\n5220 9\n") != std::string::npos,
                "G59.3 completion should persist active coordinate-system parameter #5220 as 9");

        worker.join();
        std::filesystem::remove(path);
    }

    void testSessionCommandQueueIsBoundedAndOrdered() {
        ngc::SessionCommandQueue commands(2);
        require(commands.capacity() == 2 && commands.empty(),
                "session command queue should expose its configured empty capacity");
        require(commands.tryPush(ngc::FeedHold{}),
                "session command queue should accept its first command");
        require(commands.tryPush(ngc::Resume{}),
                "session command queue should accept commands through capacity");
        require(!commands.tryPush(ngc::Stop{}),
                "session command queue should reject rather than drop when full");

        auto first = commands.tryPop();
        auto second = commands.tryPop();
        require(first && std::holds_alternative<ngc::FeedHold>(*first),
                "session commands should retain FIFO order");
        require(second && std::holds_alternative<ngc::Resume>(*second),
                "session commands should retain FIFO order through the final entry");
        require(!commands.tryPop() && commands.empty(),
                "taking every session command should leave the queue empty");

        require(commands.tryPush(ngc::StartProgram{
                    .programs = {{"G0 X1\n", "queued-program.ngc"}},
                    .preserveState = true,
                }),
                "session command queue should own program request data");
        auto program = commands.tryPop();
        const auto *start = program ? std::get_if<ngc::StartProgram>(&*program) : nullptr;
        require(start && start->preserveState && start->programs.size() == 1,
                "queued program requests should retain their epoch inputs");
    }

    void testMachineSessionOwnsPowerActivityAndExecutionEpoch() {
        ngc::ExecutionCoordinator coordinator;
        require(coordinator.powerState() == ngc::MachinePowerState::Off
                    && coordinator.activity() == ngc::MachineActivity::Idle,
                "a new execution coordinator should be powered off and idle");
        require(!coordinator.beginActivity(ngc::MachineActivity::Program),
                "a powered-off coordinator should reject motion activity");
        require(coordinator.powerOn(),
                "the execution coordinator should enter its powered lifetime");
        require(!coordinator.powerOn(),
                "power-on should not restart an already powered coordinator");
        require(coordinator.beginActivity(ngc::MachineActivity::Mdi),
                "the powered coordinator should accept an MDI activity");
        require(!coordinator.powerOff(),
                "power-off should reject an active execution epoch");
        coordinator.finishActivity();
        require(coordinator.powerOff(),
                "an idle coordinator should end its powered lifetime");

        CountingBackendRuntime runtime;
        auto *const endpoint = &runtime.endpoint();
        ngc::MachineSession session(
            UNIT, ngc::InterpretationMode::Simulation, runtime, {});
        require(session.powerOn(), "a machine session should power on explicitly");
        require(runtime.started && runtime.startCalls == 1,
                "powering on a machine session should start its backend runtime once");
        require(session.queueProgram(
                    ngc::StartProgram {
                        .programs = {{"G90\n", "<MDI>"}},
                        .preserveState = true,
                        .activity = ngc::MachineActivity::Mdi,
                    }),
                "MachineSession should admit an MDI operation");
        auto dispatched = session.dispatchNextOperation();
        require(dispatched.has_value() && *dispatched,
                dispatched ? "MachineSession should dispatch its queued MDI operation"
                           : dispatched.error());
        auto *start = std::get_if<ngc::StartProgram>(&**dispatched);
        require(start && start->activity == ngc::MachineActivity::Mdi
                    && start->preserveState,
                "session dispatch should retain MDI epoch inputs");
        auto epoch = session.beginExecutionEpoch(
            std::move(*start),
            {});
        require(epoch.has_value(), epoch ? "" : epoch.error());
        require(session.executionEpochActive(),
                "MachineSession should own the prepared-geometry producer epoch");
        require(session.programExecution().active()
                    && session.programExecution().state()
                        == ngc::ProgramExecutionState::Running,
                "MachineSession should own active Program/MDI execution control");
        ngc::ExecutionSnapshot stationary;
        stationary.epoch = *epoch;
        stationary.state = ngc::BackendState::Held;
        stationary.commanded.position.x = 0.25;
        const auto deferred = session.serviceProgramOperation(
            stationary, false, 4,
            [] {
                return false;
            },
            [](auto &&updatePresentation) {
                updatePresentation();
            },
            [](const auto &, const auto &, const auto &, const auto) {});
        require(deferred.update.state == ngc::ProgramOperationState::Running
                    && deferred.update.workDeferred && deferred.update.pumped == 0,
                "session program servicing should defer backend work at its runtime boundary");
        require(session.coordinator().commands().tryPush(ngc::Stop {}),
                "the active session should accept a queued program Stop");
        const auto service = [&](const ngc::ExecutionSnapshot &observation) {
            return session.serviceProgramOperation(
                observation, false, 0, [] { return true; },
                [](auto &&update) { update(); },
                [](const auto &, const auto &, const auto &, const auto) {}).update;
        };
        require(service(stationary).state == ngc::ProgramOperationState::Holding
                    && service(stationary).state == ngc::ProgramOperationState::Holding,
                "a held observation predating Stop must not release the session");
        runtime.serviceImmediate();
        ngc::ExecutionSnapshot acknowledged;
        require(endpoint->tryTakeSnapshot(acknowledged) && acknowledged.demandedMode == ngc::ExecutorDemandMode::Stop,
                "Stop should supersede Run even before the first servo tick");
        const auto operation = service(acknowledged);
        require(operation.state == ngc::ProgramOperationState::StopComplete
                    && operation.stoppedPosition && operation.stoppedPosition->x == acknowledged.commanded.position.x,
                "Stop must use the executor's acknowledged position");
        require(session.coordinator().activity() == ngc::MachineActivity::Mdi,
                "MachineSession should expose the active MDI operation");
        (void)session.finishExecutionEpoch(ngc::ExecutionEpochOutcome::Stopped);
        require(!session.executionEpochActive(),
                "finishing an epoch should cancel and join prepared geometry");
        require(!session.programExecution().active()
                    && session.programExecution().state()
                        == ngc::ProgramExecutionState::Inactive,
                "finishing an epoch should retire session-owned program execution control");
        require(session.coordinator().activity() == ngc::MachineActivity::Idle,
                "finishing an epoch should return operation coordination to idle");
        require(session.queueProgram(
                    ngc::StartProgram {
                        .programs = {{"G0 X1\n", "cancel-before-dispatch.ngc"}},
                    }),
                "idle session should admit a later program operation");
        session.coordinator().commands().clear();
        require(session.coordinator().commands().tryPush(ngc::Stop {}),
                "session should accept Stop in place of a queued start");
        auto stopped = session.dispatchNextOperation();
        require(stopped.has_value() && *stopped
                    && std::holds_alternative<ngc::Stop>(**stopped)
                    && session.coordinator().activity() == ngc::MachineActivity::Idle,
                stopped ? "dispatching Stop should cancel queued operation ownership"
                        : stopped.error());
        require(session.powerOff(),
                "the idle MachineSession should power off independently of Stop");
        require(!runtime.started && runtime.stopCalls == 1,
                "powering off a machine session should stop its backend runtime once");
        require(session.powerOff() && runtime.stopCalls == 1,
                "repeated power-off should not stop an already stopped runtime again");
        require(session.powerOn() && runtime.started && runtime.startCalls == 2
                    && &runtime.endpoint() == endpoint,
                "a later power cycle should reuse and restart the same backend runtime");
        runtime.m_backend.latchEmergencyStop();
        session.fault();
        require(session.coordinator().powerState()
                    == ngc::MachinePowerState::Faulted,
                "a backend fault should fault the owning machine session");
        const auto reset = session.resetBackendFault();
        require(reset.has_value(), reset ? "" : reset.error());
        require(session.coordinator().powerState() == ngc::MachinePowerState::Off
                    && !runtime.started && runtime.stopCalls == 2,
                "backend fault reset should stop the runtime and leave the session off");
        require(session.powerOn()
                    && session.coordinator().powerState()
                        == ngc::MachinePowerState::On,
                "a verified power on should succeed after backend fault reset");
        require(session.queueProgram(ngc::StartProgram {
                    .programs = {{"G1 F1 X0.1\n", "recovered-motion.ngc"}},
                }),
                "the recovered session should admit a new motion operation");
        session.coordinator().commands().clear();
        session.coordinator().finishActivity();
        require(session.powerOff() && runtime.stopCalls == 3,
                "the recovered session should complete a later power cycle");

        CountingBackendRuntime failingRuntime(true);
        ngc::MachineSession failingSession(
            UNIT, ngc::InterpretationMode::Simulation, failingRuntime, {});
        require(!failingSession.powerOn()
                    && failingSession.coordinator().powerState()
                        == ngc::MachinePowerState::Unavailable
                    && failingSession.coordinator().activity()
                        == ngc::MachineActivity::Unavailable,
                "an unverifiable runtime start failure should make the session unavailable");
        require(failingRuntime.startCalls == 1 && failingRuntime.stopCalls == 1,
                "a runtime start failure should attempt runtime cleanup exactly once");
        require(!failingSession.resetBackendFault().has_value()
                    && !failingSession.powerOn()
                    && !failingSession.powerOff(),
                "an unavailable session should reject Reset and later power transitions");
    }

    void testMachineSessionOwnsControllerDataPersistence() {
        const auto root = std::filesystem::temp_directory_path();
        const auto parameterPath = root / "ngc-session-controller-data.var";
        const auto toolPath = root / "ngc-session-controller-tools.txt";
        std::filesystem::remove(parameterPath);
        std::filesystem::remove(toolPath);

        CountingBackendRuntime runtime;
        ngc::MachineSession session(
            UNIT, ngc::InterpretationMode::Simulation, runtime, {});
        const auto initial = fixtureToolTable();
        require(session.setToolTable(initial),
                "an idle session should accept its live tool table");
        require(session.setToolTableStorePath(toolPath).has_value(),
                "an idle session should own its isolated tool-table store");
        require(session.setPersistentParameterStorePath(parameterPath).has_value(),
                "an idle session should own its isolated parameter store");
        const auto initialRevision = session.toolTableSnapshot().second;

        auto calibrated = initial;
        auto tool = calibrated.get(1);
        require(tool.has_value(), "session persistence fixture tool should exist");
        tool->z = 3.25;
        calibrated.set(1, *tool);
        session.interpreter().machine().toolTable() = calibrated;
        const auto activeWcs = session.interpreter().machine().memory().deref(ngc::Var::COORDSYS);
        require(session.interpreter().machine().memory().write(activeWcs, 9.0, true).has_value(),
                "session persistence fixture should update its canonical parameter bank");
        requireNear(session.parameterSnapshot().at(ngc::Var::COORDSYS), 9.0,
                    "MachineSession should snapshot its owned canonical parameter bank");

        require(session.powerOn(), "controller-data session should power on");
        require(session.queueProgram(ngc::StartProgram {
                    .programs = {{"G90\n", "<MDI>"}},
                    .preserveState = true,
                    .activity = ngc::MachineActivity::Mdi,
                }),
                "controller-data session should admit an MDI epoch");
        auto dispatched = session.dispatchNextOperation();
        auto *start = dispatched && *dispatched
            ? std::get_if<ngc::StartProgram>(&**dispatched) : nullptr;
        require(start, "controller-data session should dispatch its MDI epoch");
        const auto epoch = session.beginExecutionEpoch(std::move(*start), {});
        require(epoch.has_value(), epoch ? "" : epoch.error());
        require(!session.setToolTable(initial),
                "an active epoch must reject replacement of the session-owned live tool table");
        const auto finished =
            session.finishExecutionEpoch(ngc::ExecutionEpochOutcome::Completed);
        require(!finished.persistenceError,
                finished.persistenceError.value_or(""));

        const auto [retained, retainedRevision] = session.toolTableSnapshot();
        require(retained == calibrated && retainedRevision == initialRevision + 1,
                "epoch completion should retain and publish an interpreter-mutated live tool table");
        ngc::ToolTable storedTools;
        require(storedTools.load(toolPath).has_value() && storedTools == calibrated,
                "epoch completion should persist the session-owned complete tool table");
        const auto storedParameters = ngc::readFile(parameterPath);
        require(storedParameters.has_value(),
                storedParameters ? "" : storedParameters.error().what());
        require(storedParameters->find("\n5220 9\n") != std::string::npos,
                "epoch completion should persist the session-owned canonical parameter bank");

        require(session.queueProgram(ngc::StartProgram {
                    .programs = {{"G91\n", "<MDI>"}},
                    .preserveState = true,
                    .activity = ngc::MachineActivity::Mdi,
                }),
                "the same session should admit a later MDI epoch");
        dispatched = session.dispatchNextOperation();
        start = dispatched && *dispatched
            ? std::get_if<ngc::StartProgram>(&**dispatched) : nullptr;
        require(start, "the same session should dispatch its later MDI epoch");
        require(session.beginExecutionEpoch(std::move(*start), {}).has_value(),
                "the later MDI epoch should reuse session-owned controller data");
        const auto stopped =
            session.finishExecutionEpoch(ngc::ExecutionEpochOutcome::Stopped);
        require(!stopped.persistenceError
                    && session.toolTableSnapshot().first == calibrated
                    && session.toolTableSnapshot().second == retainedRevision,
                "a later stopped epoch should retain the same table without a false revision");
        require(session.powerOff(), "controller-data session should power off");

        const auto blockerPath = root / "ngc-session-controller-store-blocker";
        std::filesystem::remove(blockerPath);
        {
            std::ofstream blocker(blockerPath, std::ios::binary | std::ios::trunc);
            blocker << "not a directory";
        }
        require(session.setToolTableStorePath(blockerPath / "tools.txt").has_value(),
                "an idle session should accept a replacement tool-table store path");
        auto failedMutation = calibrated;
        tool = failedMutation.get(1);
        require(tool.has_value(), "failed-persistence fixture tool should exist");
        tool->z = 4.5;
        failedMutation.set(1, *tool);
        session.interpreter().machine().toolTable() = failedMutation;
        require(session.powerOn(), "failed-persistence session should power on");
        require(session.queueProgram(ngc::StartProgram {
                    .programs = {{"G90\n", "<MDI>"}},
                    .preserveState = true,
                    .activity = ngc::MachineActivity::Mdi,
                }),
                "failed-persistence session should admit an MDI epoch");
        dispatched = session.dispatchNextOperation();
        start = dispatched && *dispatched
            ? std::get_if<ngc::StartProgram>(&**dispatched) : nullptr;
        require(start, "failed-persistence session should dispatch its MDI epoch");
        require(session.beginExecutionEpoch(std::move(*start), {}).has_value(),
                "failed-persistence MDI epoch should begin");
        const auto failed =
            session.finishExecutionEpoch(ngc::ExecutionEpochOutcome::Failed);
        require(failed.persistenceError.has_value(),
                "a terminal epoch must surface session-owned tool-table persistence failure");
        require(session.toolTableSnapshot().first == failedMutation,
                "persistence failure must not discard the session-owned live tool table");
        require(session.powerOff(), "failed-persistence session should power off");

        std::filesystem::remove(parameterPath);
        std::filesystem::remove(toolPath);
        std::filesystem::remove(blockerPath);
    }

    void testMachineSessionManagerOwnsStandaloneSimulation() {
        ngc::MachineSessionManager manager;
        const auto state = manager.state();
        require(state.simulationAvailable && !state.machineAvailable,
                "the manager should expose a standalone Simulation session");
        require(state.authority.target == ngc::MachineControlTarget::Simulation
                    && state.authority.generation != 0,
                "standalone Simulation should begin with generation-tagged control authority");
        require(manager.hasControlAuthority(state.authority),
                "the current manager authority should be accepted");
        const auto unavailableMachine =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(!unavailableMachine
                    && unavailableMachine.error() == "the Machine session is not configured",
                "standalone Simulation should reject selecting an unavailable Machine session");
        require(manager.state().authority == state.authority,
                "a rejected control-target change must not advance control authority");

#ifndef __linux__
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(),
                configuration ? "" : configuration.error());
        ngc::MachineSessionManager configuredManager(*configuration);
        const auto configuredState = configuredManager.state();
        require(configuredState.simulationAvailable && !configuredState.machineAvailable,
                "non-Linux builds should ignore configured external Machine sessions");
#endif

        const auto authority = state.authority;
        auto staleAuthority = authority;
        ++staleAuthority.generation;
        const auto stalePowerOn = manager.powerOn(staleAuthority);
        require(!stalePowerOn
                    && stalePowerOn.rejection
                        == ngc::SessionCommandRejection::StaleControlAuthority,
                "a stale authority must be rejected before a power command changes state");
        const std::array staleControls {
            manager.powerOff(staleAuthority),
            manager.feedHold(staleAuthority),
            manager.resume(staleAuthority),
            manager.stop(staleAuthority),
        };
        require(std::ranges::all_of(staleControls, [](const auto result) {
                    return result.rejection
                        == ngc::SessionCommandRejection::StaleControlAuthority;
                }),
                "stale authority must take precedence for every structured control command");
        const auto staleStart =
            manager.start(staleAuthority, {{"G0 X1\n", "stale.ngc"}}, {});
        require(!staleStart
                    && staleStart.rejection
                        == ngc::SessionCommandRejection::StaleControlAuthority,
                "a stale authority must be rejected before a program is queued");
        const auto staleHome = manager.home(staleAuthority);
        require(!staleHome
                    && staleHome.rejection
                        == ngc::SessionCommandRejection::StaleControlAuthority,
                "a stale authority must be rejected before homing is queued");
        const auto staleJog = manager.startJog(
            staleAuthority, ngc::ControlRequest { ngc::StartIncrementalJogRequest {} });
        require(!staleJog
                    && staleJog.rejection
                        == ngc::SessionCommandRejection::StaleControlAuthority,
                "a stale authority must be rejected before jogging is queued");
        require(!manager.setToolTable(staleAuthority, {})
                    && !manager.setActiveWorkCoordinate(
                        staleAuthority, ngc::Machine::Axis::X, 1.0)
                    && !manager.saveToolTable(
                        staleAuthority, std::filesystem::path("unused-stale-tools.txt"))
                    && !manager.setToolTableStorePath(
                        staleAuthority, std::filesystem::path("unused-stale-tools.txt"))
                    && !manager.setPersistentParameterStorePath(
                        staleAuthority, std::filesystem::path("unused-stale.var"))
                    && !manager.loadPersistentParameters(
                        staleAuthority, std::filesystem::path("unused-stale.var"))
                    && !manager.savePersistentParameters(
                        staleAuthority, std::filesystem::path("unused-stale.var")),
                "stale authority must reject controller-data mutations");
        auto wrongTargetAuthority = authority;
        wrongTargetAuthority.target = ngc::MachineControlTarget::Machine;
        const auto wrongTargetStart =
            manager.start(wrongTargetAuthority, {{"G0 X1\n", "wrong-target.ngc"}}, {});
        require(!wrongTargetStart
                    && wrongTargetStart.rejection
                        == ngc::SessionCommandRejection::StaleControlAuthority,
                "authority for another target must be rejected before admission");
        require(manager.snapshot().powerState == ngc::MachinePowerState::Off,
                "rejected stale commands must leave the controlled session unchanged");

        require(manager.snapshot().powerState == ngc::MachinePowerState::Off,
                "a new manager should leave its persistent Simulation session powered off");
        const auto unpoweredStart =
            manager.start(authority, {{"G0 X1\n", "unpowered.ngc"}}, {});
        require(!unpoweredStart
                    && unpoweredStart.rejection
                        == ngc::SessionCommandRejection::SessionNotPowered,
                "an unpowered manager should reject program start");
        require(manager.powerOn(authority), "the manager should power Simulation on explicitly");
        const auto duplicatePowerOn = manager.powerOn(authority);
        require(!duplicatePowerOn
                    && duplicatePowerOn.rejection
                        == ngc::SessionCommandRejection::SessionAlreadyPowered,
                "powering on an already powered session should retain its structured reason");

        const auto snapshot = manager.snapshot();
        require(snapshot.powerState == ngc::MachinePowerState::On,
                "the manager should publish completed Simulation power-on");
        require(snapshot.machineActivity == ngc::MachineActivity::Idle,
                "a newly powered Simulation session should be idle");
        require(snapshot.simulationDiagnostics
                    && snapshot.simulationDiagnostics->servoPeriodSeconds > 0.0,
                "the generic session snapshot should attach Simulation-only diagnostics");
        const auto emptyProgram = manager.start(authority, {}, {});
        require(!emptyProgram
                    && emptyProgram.rejection == ngc::SessionCommandRejection::EmptyProgram,
                "an empty program rejection should retain its structured reason");
        const auto unavailableHoming = manager.home(authority);
        require(!unavailableHoming
                    && unavailableHoming.rejection
                        == ngc::SessionCommandRejection::HomingUnavailable,
                "unconfigured homing should retain its structured rejection reason");
        const auto inactiveFeedHold = manager.feedHold(authority);
        require(!inactiveFeedHold
                    && inactiveFeedHold.rejection
                        == ngc::SessionCommandRejection::ProgramNotRunning,
                "Feed Hold without a program should report that no program is running");
        const auto inactiveResume = manager.resume(authority);
        require(!inactiveResume
                    && inactiveResume.rejection
                        == ngc::SessionCommandRejection::ProgramNotRunning,
                "Resume without a program should report that no program is running");
        const auto inactiveStop = manager.stop(authority);
        require(!inactiveStop
                    && inactiveStop.rejection
                        == ngc::SessionCommandRejection::NoMotionOwner,
                "Stop without a motion owner should retain its structured rejection reason");
        const auto invalidJog = manager.startJog(
            authority, ngc::ControlRequest { ngc::StartIncrementalJogRequest {} });
        require(!invalidJog
                    && invalidJog.rejection
                        == ngc::SessionCommandRejection::InvalidJogRequest,
                "an invalid jog token should retain its structured rejection reason");
        require(manager.start(authority, {{"G0 X0.01\n", "session-state.ngc"}}, {}),
                "the powered manager session should accept a program epoch");
        const auto activePowerOff = manager.powerOff(authority);
        require(!activePowerOff
                    && activePowerOff.rejection == ngc::SessionCommandRejection::MotionOwned,
                "power-off should reject while a program owns motion");
        auto completed = manager.snapshot();
        for (auto attempt = 0; attempt < 2000
             && completed.status != ngc::SimulationStatus::Completed
             && completed.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            completed = manager.snapshot();
        }
        require(completed.status == ngc::SimulationStatus::Completed,
                completed.error.empty() ? "session-state program should complete"
                                        : completed.error);
        require(completed.powerState == ngc::MachinePowerState::On
                    && completed.machineActivity == ngc::MachineActivity::Idle,
                "program completion should return to the same powered idle session");
        require(manager.powerOff(authority), "the idle manager should power Simulation off");
        require(manager.snapshot().powerState == ngc::MachinePowerState::Off,
                "the manager should publish completed Simulation power-off");
        const auto duplicatePowerOff = manager.powerOff(authority);
        require(!duplicatePowerOff
                    && duplicatePowerOff.rejection
                        == ngc::SessionCommandRejection::SessionAlreadyOff,
                "powering off an already off session should retain its structured reason");
        require(manager.powerOn(authority),
                "the persistent Simulation session should power on again");
        manager.join();
        require(manager.snapshot().powerState == ngc::MachinePowerState::Off,
                "joining the manager should end its powered Simulation lifetime");
    }

    void testMachineSessionManagerRoutesDualSessionControl() {
        ngc::MachineSessionManager manager(
            ngc::MachineSessionManager::inProcessDualSessionForTesting);
        const auto initialState = manager.state();
        require(initialState.simulationAvailable && initialState.machineAvailable,
                "a dual-session manager should expose both independently owned sessions");
        require(initialState.authority.target == ngc::MachineControlTarget::Simulation,
                "a dual-session manager should initially control Simulation");

        ngc::ToolTable simulationTools;
        simulationTools.set(1, { 1, 0, 0, 1, 0, 0, 0, 0.25, "Simulation tool" });
        require(manager.setToolTable(initialState.authority, simulationTools),
                "Simulation controller data should be writable under Simulation authority");
        require(manager.powerOn(initialState.authority),
                "Simulation should power on under its initial authority");

        const auto machineAuthority =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(machineAuthority.has_value(),
                machineAuthority ? "" : machineAuthority.error());
        require(machineAuthority->target == ngc::MachineControlTarget::Machine
                    && machineAuthority->generation
                        == initialState.authority.generation + 1,
                "control transfer should select Machine and advance the generation");
        const auto staleSimulationPowerOff =
            manager.powerOff(initialState.authority);
        require(!staleSimulationPowerOff
                    && staleSimulationPowerOff.rejection
                        == ngc::SessionCommandRejection::StaleControlAuthority,
                "Simulation authority should become stale immediately after transfer");

        const auto afterMachineTransfer = manager.snapshots();
        require(afterMachineTransfer.simulation && afterMachineTransfer.machine
                    && afterMachineTransfer.simulation->powerState
                        == ngc::MachinePowerState::On
                    && afterMachineTransfer.machine->powerState
                        == ngc::MachinePowerState::Off,
                "target transfer should retain independent session power state");
        require(manager.powerOn(*machineAuthority),
                "Machine should accept a command routed through current Machine authority");
        ngc::ToolTable machineTools;
        machineTools.set(1, { 1, 0, 0, 2, 0, 0, 0, 0.5, "Machine tool" });
        require(manager.setToolTable(*machineAuthority, machineTools)
                    && manager.toolTable() == machineTools,
                "controller-data access should route to the selected Machine session");

        const auto simulationAuthority =
            manager.selectControlTarget(ngc::MachineControlTarget::Simulation);
        require(simulationAuthority.has_value(),
                simulationAuthority ? "" : simulationAuthority.error());
        require(simulationAuthority->generation == machineAuthority->generation + 1
                    && manager.toolTable() == simulationTools,
                "returning to Simulation should expose its unchanged isolated tool table");
        const auto staleMachineStart =
            manager.start(*machineAuthority, {{"G0 X1\n", "stale-machine.ngc"}}, machineTools);
        require(!staleMachineStart
                    && staleMachineStart.rejection
                        == ngc::SessionCommandRejection::StaleControlAuthority,
                "commands carrying prior Machine authority must not reach Simulation");

        require(manager.start(
                    *simulationAuthority, {{"G0 X0.01\n", "routed-simulation.ngc"}}, simulationTools),
                "current Simulation authority should route a program to Simulation");
        const auto transferDuringMotion =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(!transferDuringMotion
                    && transferDuringMotion.error()
                        == "control transfer requires both machine sessions to be stationary and idle",
                "control transfer should reject while the selected session owns motion");
        require(manager.state().authority == *simulationAuthority,
                "a rejected transfer must not advance or change authority");

        auto completed = manager.snapshot();
        for (auto attempt = 0; attempt < 2000
             && completed.status != ngc::SimulationStatus::Completed
             && completed.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            completed = manager.snapshot();
        }
        require(completed.status == ngc::SimulationStatus::Completed,
                completed.error.empty() ? "routed Simulation program should complete"
                                        : completed.error);
        const auto separated = manager.snapshots();
        require(separated.simulation && separated.machine
                    && separated.simulation->machinePosition.x > 0.009
                    && std::abs(separated.machine->machinePosition.x) <= 1e-12,
                "Simulation motion must not alter the concurrently owned Machine session");

        const auto finalMachineAuthority =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(finalMachineAuthority.has_value(),
                finalMachineAuthority ? "" : finalMachineAuthority.error());
        require(manager.powerOff(*finalMachineAuthority),
                "Machine should power off through final Machine authority");
        const auto finalSimulationAuthority =
            manager.selectControlTarget(ngc::MachineControlTarget::Simulation);
        require(finalSimulationAuthority.has_value(),
                finalSimulationAuthority ? "" : finalSimulationAuthority.error());
        require(manager.powerOff(*finalSimulationAuthority),
                "Simulation should power off through final Simulation authority");
        manager.join();
    }

    void testMachineSessionManagerBranchesMachineIntoIsolatedSimulation() {
        ngc::MachineSessionManager manager(
            ngc::MachineSessionManager::inProcessDualSessionForTesting);
        const auto simulationParameterPath =
            std::filesystem::temp_directory_path()
            / "ngc-machine-branch-simulation-parameters.var";
        const auto simulationToolPath =
            std::filesystem::temp_directory_path()
            / "ngc-machine-branch-simulation-tools.txt";
        std::filesystem::remove(simulationParameterPath);
        std::filesystem::remove(simulationToolPath);
        const auto initialSimulation = manager.state().authority;
        require(manager.setPersistentParameterStorePath(
                    initialSimulation, simulationParameterPath).has_value()
                    && manager.setToolTableStorePath(
                        initialSimulation, simulationToolPath).has_value(),
                "checkpoint target should configure isolated Simulation stores");
        const auto machineAuthority =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(machineAuthority.has_value(),
                machineAuthority ? "" : machineAuthority.error());
        require(manager.powerOn(*machineAuthority),
                "checkpoint source Machine session should power on");
        manager.setTickMultiplier(1000);

        ngc::ToolTable machineTools;
        machineTools.set(1, {1, 0, 0, 2, 0, 0, 0, 0.5, "Machine checkpoint tool"});
        require(manager.setToolTable(*machineAuthority, machineTools),
                "checkpoint source Machine tool table should be initialized");
        require(manager.start(
                    *machineAuthority,
                    {{"G10 L2 P1 X7\nG54\nG0 X0.02\n", "machine-checkpoint.ngc"}},
                    machineTools),
                "checkpoint source Machine program should start");

        const auto activeBranch = manager.simulateFromMachine(*machineAuthority);
        require(!activeBranch
                    && activeBranch.error()
                        == "Machine-to-Simulation branching requires Machine to be stationary and idle",
                "checkpoint export must reject while Machine owns motion");
        require(manager.state().authority == *machineAuthority,
                "rejected checkpoint export must not transfer control");

        auto machineCompleted = manager.snapshot();
        for (auto attempt = 0; attempt < 2000
             && machineCompleted.status != ngc::SimulationStatus::Completed
             && machineCompleted.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            machineCompleted = manager.snapshot();
        }
        require(machineCompleted.status == ngc::SimulationStatus::Completed,
                machineCompleted.error.empty() ? "checkpoint source program should complete"
                                            : machineCompleted.error);
        const auto machinePosition = machineCompleted.machinePosition;
        const auto machineParameters = manager.parameterSnapshot();
        requireNear(machineParameters.at(ngc::Var::G54_X), 7.0,
                    "checkpoint source should publish its persistent WCS value");

        const auto simulationAuthority = manager.simulateFromMachine(*machineAuthority);
        require(simulationAuthority.has_value(),
                simulationAuthority ? "" : simulationAuthority.error());
        require(simulationAuthority->target == ngc::MachineControlTarget::Simulation
                    && simulationAuthority->generation == machineAuthority->generation + 1,
                "successful checkpoint import should power Simulation and advance authority");
        const auto imported = manager.snapshots();
        require(imported.machine && imported.simulation
                    && imported.machine->powerState == ngc::MachinePowerState::On
                    && imported.simulation->powerState == ngc::MachinePowerState::On,
                "checkpoint import should leave Machine powered and power Simulation on");
        requireNear(imported.simulation->machinePosition.x, machinePosition.x,
                    "Simulation should begin at the stationary Machine position");
        require(manager.toolTable() == machineTools,
                "Simulation should receive a complete copy of the live Machine tool table");
        requireNear(manager.parameterSnapshot().at(ngc::Var::G54_X),
                    machineParameters.at(ngc::Var::G54_X),
                    "Simulation should receive the complete persistent Machine parameter bank");
        ngc::ToolTable storedSimulationTools;
        require(storedSimulationTools.load(simulationToolPath).has_value()
                    && storedSimulationTools == machineTools,
                "checkpoint import should persist the complete copied Simulation tool table");
        const auto storedSimulationParameters =
            ngc::readFile(simulationParameterPath);
        require(storedSimulationParameters.has_value()
                    && storedSimulationParameters->find("\n5221 7\n")
                        != std::string::npos,
                "checkpoint import should persist the copied Simulation parameter bank");

        auto simulationTools = machineTools;
        simulationTools.set(
            1, {1, 0, 0, 3, 0, 0, 0, 0.75, "Simulation-only checkpoint tool"});
        require(manager.setToolTable(*simulationAuthority, simulationTools),
                "imported Simulation tool table should remain independently mutable");
        const auto changedWorkCoordinate = manager.setActiveWorkCoordinate(
            *simulationAuthority, ngc::Machine::Axis::X, 3.0);
        require(changedWorkCoordinate.has_value(),
                changedWorkCoordinate ? "" : changedWorkCoordinate.error());
        require(manager.start(
                    *simulationAuthority,
                    {{"G91\nG0 X0.01\n", "<MDI>"}},
                    simulationTools, true),
                "imported Simulation should continue from checkpoint modal and position state");

        auto simulationCompleted = manager.snapshot();
        for (auto attempt = 0; attempt < 2000
             && simulationCompleted.status != ngc::SimulationStatus::Completed
             && simulationCompleted.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            simulationCompleted = manager.snapshot();
        }
        require(simulationCompleted.status == ngc::SimulationStatus::Completed,
                simulationCompleted.error.empty()
                    ? "checkpoint-derived Simulation MDI should complete"
                    : simulationCompleted.error);
        require(simulationCompleted.machinePosition.x > machinePosition.x + 0.009,
                "checkpoint-derived Simulation motion should evolve independently");
        require(manager.parameterSnapshot().at(ngc::Var::G54_X)
                    != machineParameters.at(ngc::Var::G54_X),
                "Simulation WCS mutation should change only its copied parameter bank");

        require(manager.powerOff(*simulationAuthority),
                "checkpoint-derived Simulation should power off before returning to Machine");
        const auto returnedMachine =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(returnedMachine.has_value(),
                returnedMachine ? "" : returnedMachine.error());
        require(manager.toolTable() == machineTools,
                "returning to Machine must discard Simulation tool-table mutations");
        requireNear(manager.parameterSnapshot().at(ngc::Var::G54_X),
                    machineParameters.at(ngc::Var::G54_X),
                    "returning to Machine must expose its unchanged parameter bank");
        const auto unchangedMachine = manager.snapshot();
        requireNear(unchangedMachine.machinePosition.x, machinePosition.x,
                    "Simulation motion must not alter the stationary Machine endpoint");

        const auto refreshedSimulation = manager.simulateFromMachine(*returnedMachine);
        require(refreshedSimulation.has_value(),
                refreshedSimulation ? "" : refreshedSimulation.error());
        require(manager.toolTable() == machineTools,
                "a new Machine checkpoint should replace discarded Simulation tool changes");
        requireNear(manager.parameterSnapshot().at(ngc::Var::G54_X),
                    machineParameters.at(ngc::Var::G54_X),
                    "a new Machine checkpoint should replace discarded Simulation parameter changes");
        requireNear(manager.snapshot().machinePosition.x, machinePosition.x,
                    "a new Machine checkpoint should refresh the Simulation endpoint");

        require(manager.powerOff(*refreshedSimulation),
                "refreshed Simulation should power off cleanly");
        const auto finalMachine =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(finalMachine.has_value(), finalMachine ? "" : finalMachine.error());
        require(manager.powerOff(*finalMachine),
                "checkpoint source Machine session should power off cleanly");
        manager.join();
        std::filesystem::remove(simulationParameterPath);
        std::filesystem::remove(simulationToolPath);
    }

    void testMachineSessionCheckpointRequiresAndCopiesHoming() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        ngc::MachineSessionManager manager(
            ngc::MachineSessionManager::inProcessDualSessionForTesting,
            *configuration);
        const auto machineAuthority =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(machineAuthority.has_value(), machineAuthority ? "" : machineAuthority.error());
        require(manager.powerOn(*machineAuthority),
                "configured checkpoint source Machine session should power on");
        manager.setTickMultiplier(1000);

        const auto unhomedBranch = manager.simulateFromMachine(*machineAuthority);
        require(!unhomedBranch
                    && unhomedBranch.error()
                        == "Machine-to-Simulation branching requires every configured Machine joint to be homed",
                "configured Machine checkpoint should reject an unhomed source");
        require(manager.home(*machineAuthority),
                "configured checkpoint source Machine session should begin homing");
        auto homedMachine = manager.snapshot();
        for (auto attempt = 0; attempt < 5000
             && homedMachine.status != ngc::SimulationStatus::Completed
             && homedMachine.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            homedMachine = manager.snapshot();
        }
        require(homedMachine.status == ngc::SimulationStatus::Completed,
                homedMachine.error.empty() ? "configured checkpoint homing should complete"
                                        : homedMachine.error);

        const auto simulationAuthority = manager.simulateFromMachine(*machineAuthority);
        require(simulationAuthority.has_value(),
                simulationAuthority ? "" : simulationAuthority.error());
        const auto homedSimulation = manager.snapshot();
        require(homedSimulation.homedJoints == homedMachine.homedJoints,
                "checkpoint import should copy Machine homed-joint confidence");
        for (const auto &joint : configuration->joints) {
            requireNear(homedSimulation.joints.position[joint.id],
                        homedMachine.joints.position[joint.id],
                        "checkpoint import should copy each stationary Machine joint position");
        }

        require(manager.powerOff(*simulationAuthority),
                "homing-derived Simulation should power off cleanly");
        const auto finalMachine =
            manager.selectControlTarget(ngc::MachineControlTarget::Machine);
        require(finalMachine.has_value(), finalMachine ? "" : finalMachine.error());
        require(manager.powerOff(*finalMachine),
                "configured checkpoint source Machine should power off cleanly");
        manager.join();
    }

    void testMachineSessionManagerPublishesOwnedParameterSnapshot() {
        ngc::MachineSessionManager manager;
        const auto authority = manager.state().authority;
        const auto initial = manager.parameterSnapshot();
        requireNear(initial.at(ngc::Var::G54_X), 0.0,
                    "a new Simulation parameter snapshot should contain canonical defaults");

        Worker preview(UNIT);
        require(preview.compile({{"G10 L2 P1 X7\n", "parameter-preview.ngc"}}),
                "parameter-isolation Preview should compile");
        for (auto attempt = 0; attempt < 3000 && !preview.compiled(); ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(preview.compiled(), "parameter-isolation Preview compilation should finish");
        const auto initialRevision = preview.lock([&] {
            return preview.preparedPreview().revision;
        });
        require(preview.execute(), "parameter-isolation Preview should execute");
        auto previewFinished = false;
        for (auto attempt = 0; attempt < 3000; ++attempt) {
            if (preview.lock([&] {
                    return preview.preparedPreview().revision > initialRevision;
                }) && !preview.busy()) {
                previewFinished = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(previewFinished, "parameter-isolation Preview should finish");
        requireNear(preview.read(ngc::Var::G54_X), 7.0,
                    "Preview should retain its independent parameter mutation");
        require(manager.powerOn(authority), "parameter Simulation should power on explicitly");
        manager.setTickMultiplier(1000);
        requireNear(manager.parameterSnapshot().at(ngc::Var::G54_X), 0.0,
                    "Preview evaluation must not alter the Simulation parameter snapshot");
        preview.join();

        ngc::ToolTable tools;
        require(manager.start(authority, {
                    {"G10 L2 P1 X3\nG1 F60 X0.05\n", "<MDI>"},
                }, tools, true),
                "Simulation MDI should accept a parameter mutation");
        require(!manager.controllerDataMutable(),
                "an active MDI epoch should inhibit controller-data edits");
        auto completed = manager.snapshot();
        for (auto attempt = 0; attempt < 3000
             && completed.status != ngc::SimulationStatus::Completed
             && completed.status != ngc::SimulationStatus::Error; ++attempt) {
            (void)manager.parameterSnapshot();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            completed = manager.snapshot();
        }
        require(completed.status == ngc::SimulationStatus::Completed,
                completed.error.empty() ? "parameter-mutating MDI should complete"
                                        : completed.error);
        require(manager.controllerDataMutable(),
                "an idle completed Simulation epoch should allow controller-data edits");
        requireNear(manager.parameterSnapshot().at(ngc::Var::G54_X), 3.0,
                    "the manager snapshot should publish the completed MDI parameter mutation");

        require(manager.start(authority, {
                    {"G10 L2 P1 X4\n", "parameter-program.ngc"},
                }, tools, true),
                "Simulation Program should accept a later parameter mutation");
        completed = manager.snapshot();
        for (auto attempt = 0; attempt < 3000
             && completed.status != ngc::SimulationStatus::Completed
             && completed.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            completed = manager.snapshot();
        }
        require(completed.status == ngc::SimulationStatus::Completed,
                completed.error.empty() ? "parameter-mutating Program should complete"
                                        : completed.error);
        requireNear(manager.parameterSnapshot().at(ngc::Var::G54_X), 4.0,
                    "the manager snapshot should publish the completed Program mutation");
        manager.join();
    }

    void testPreviewImportsSelectedPersistentWorkOffsets() {
        auto parameters = std::unordered_map<ngc::Var, double>{};
        for (const auto &[var, _name, _address, _flags, value] : ngc::gVars) {
            parameters.emplace(var, value);
        }
        parameters[ngc::Var::G54_X] = 7.0;
        parameters[ngc::Var::G54_Y] = -2.0;

        Worker preview(UNIT);
        require(preview.setPersistentParameters(parameters),
                "Preview should accept the selected session's persistent parameters");
        require(preview.compile({{
                    "G54\nG61\nG0 X1 Y3\nG53 G0 X2 Y4\n",
                    "preview-work-offset.ngc",
                }}),
                "work-offset Preview should compile");
        for (auto attempt = 0; attempt < 3000 && !preview.compiled(); ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(preview.compiled(), "work-offset Preview compilation should finish");

        const auto initialRevision = preview.lock([&] {
            return preview.preparedPreview().revision;
        });
        require(preview.execute(), "work-offset Preview should execute");
        auto finished = false;
        for (auto attempt = 0; attempt < 3000; ++attempt) {
            if (preview.lock([&] {
                    return preview.preparedPreview().revision > initialRevision;
                }) && !preview.busy()) {
                finished = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(finished, "work-offset Preview should finish");

        preview.lock([&] {
            const auto &scene = preview.preparedPreview();
            auto moves = std::vector<const ngc::MoveLine *>{};
            for (const auto &slice : scene.continuousSlices) {
                for (const auto &record : slice.commands) {
                    if (const auto *move = std::get_if<ngc::MoveLine>(&record.command)) {
                        moves.push_back(move);
                    }
                }
            }

            require(moves.size() == 2,
                    "work-offset Preview should retain both source moves");
            requireNear(moves[0]->to().x, 8.0,
                        "Preview should apply the selected session's G54 X offset");
            requireNear(moves[0]->to().y, 1.0,
                        "Preview should apply the selected session's G54 Y offset");
            require(!moves[0]->machineCoordinates(),
                    "ordinary Preview motion should remain work-coordinate motion");
            requireNear(moves[1]->to().x, 2.0,
                        "Preview G53 motion should bypass the selected G54 X offset");
            requireNear(moves[1]->to().y, 4.0,
                        "Preview G53 motion should bypass the selected G54 Y offset");
            require(moves[1]->machineCoordinates(),
                    "Preview G53 motion should retain machine-coordinate metadata");
        });
        preview.join();
    }

    void testMachineSessionViewDerivesOperatorControls() {
        ngc::MachineSessionManagerState managerState;
        require(ngc::gui::controlTargetName(managerState.authority.target) == "Simulation"
                    && ngc::gui::controlTargetAvailable(
                        managerState, ngc::MachineControlTarget::Simulation),
                "the session view should identify the available Simulation control target");
        require(!ngc::gui::controlTargetAvailable(
                    managerState, ngc::MachineControlTarget::Machine)
                    && ngc::gui::unavailableControlTargetReason(
                        managerState, ngc::MachineControlTarget::Machine)
                        == "The Machine session is not configured.",
                "the session view should explain an unavailable Machine control target");
        require(ngc::gui::sessionCommandRejectionReason(
                    ngc::SessionCommandRejection::StaleControlAuthority)
                    == "control has transferred or the command targets another session",
                "the session view should explain stale control authority");
        managerState.machineAvailable = true;
        require(ngc::gui::controlTargetAvailable(
                    managerState, ngc::MachineControlTarget::Machine)
                    && ngc::gui::unavailableControlTargetReason(
                        managerState, ngc::MachineControlTarget::Machine).empty(),
                "the session view should permit a configured Machine control target");

        ngc::MachineSessionManagerSnapshots sessions;
        auto simulateFromMachine = ngc::gui::simulateFromMachineControl(
            managerState, sessions.simulation, sessions.machine,
            ngc::JointMask { 1 });
        require(!simulateFromMachine.available
                    && simulateFromMachine.unavailableReason
                        == "The Machine session is not configured.",
                "the session view should require a Machine snapshot for checkpoint control");

        sessions.simulation.emplace();
        sessions.machine.emplace();
        simulateFromMachine = ngc::gui::simulateFromMachineControl(
            managerState, sessions.simulation, sessions.machine,
            ngc::JointMask { 1 });
        require(!simulateFromMachine.available
                    && simulateFromMachine.unavailableReason
                        == "Select the Machine control target before creating a Simulation checkpoint.",
                "the session view should require Machine control before checkpointing");

        managerState.authority.target = ngc::MachineControlTarget::Machine;
        sessions.machine->powerState = ngc::MachinePowerState::On;
        simulateFromMachine = ngc::gui::simulateFromMachineControl(
            managerState, sessions.simulation, sessions.machine,
            ngc::JointMask { 1 });
        require(!simulateFromMachine.available
                    && simulateFromMachine.unavailableReason
                        == "Every configured Machine joint must be homed.",
                "the session view should explain the Machine homing requirement");

        sessions.machine->homedJoints = ngc::JointMask { 1 };
        simulateFromMachine = ngc::gui::simulateFromMachineControl(
            managerState, sessions.simulation, sessions.machine,
            ngc::JointMask { 1 });
        require(simulateFromMachine.available
                    && simulateFromMachine.unavailableReason.empty(),
                "stationary homed Machine state and powered-off Simulation should enable checkpointing");

        sessions.simulation->powerState = ngc::MachinePowerState::On;
        simulateFromMachine = ngc::gui::simulateFromMachineControl(
            managerState, sessions.simulation, sessions.machine,
            ngc::JointMask { 1 });
        require(!simulateFromMachine.available
                    && simulateFromMachine.unavailableReason
                        == "Simulation must be powered off and idle.",
                "the session view should require Simulation to be powered off");

        ngc::SimulationSnapshot snapshot;
        auto controls = ngc::gui::machineSessionControls(snapshot, true);
        require(!controls.powered && !controls.canStart && !controls.canHome
                    && !controls.canJog && !controls.canStop && controls.canPowerOn
                    && !controls.canPowerOff,
                "an unpowered session must reject motion-producing controls");
        require(ngc::gui::powerStateName(snapshot.powerState) == "Off"
                    && ngc::gui::machineActivityName(snapshot.machineActivity) == "Idle",
                "session view should name power and activity independently");

        snapshot.powerState = ngc::MachinePowerState::Starting;
        controls = ngc::gui::machineSessionControls(snapshot, true);
        require(!controls.canPowerOn && !controls.canPowerOff && !controls.canStart
                    && ngc::gui::powerStateName(snapshot.powerState) == "Starting",
                "a starting session should inhibit competing power and motion commands");

        snapshot.powerState = ngc::MachinePowerState::Stopping;
        snapshot.machineActivity = ngc::MachineActivity::Stopping;
        controls = ngc::gui::machineSessionControls(snapshot, true);
        require(!controls.canPowerOn && !controls.canPowerOff && !controls.canStart
                    && ngc::gui::powerStateName(snapshot.powerState) == "Stopping",
                "a stopping session should inhibit competing power and motion commands");

        snapshot.powerState = ngc::MachinePowerState::Unavailable;
        snapshot.machineActivity = ngc::MachineActivity::Unavailable;
        controls = ngc::gui::machineSessionControls(snapshot, true);
        require(!controls.canPowerOn && !controls.canPowerOff && !controls.canStart
                    && !controls.canHome && !controls.canJog
                    && ngc::gui::powerStateName(snapshot.powerState) == "Unavailable"
                    && ngc::gui::machineActivityName(snapshot.machineActivity)
                        == "Unavailable",
                "an unavailable session should expose a terminal inhibited state");

        snapshot.powerState = ngc::MachinePowerState::On;
        snapshot.machineActivity = ngc::MachineActivity::Idle;
        controls = ngc::gui::machineSessionControls(snapshot, true);
        require(controls.powered && controls.idle && controls.canStart
                    && controls.canHome && controls.canJog && controls.canPowerOff
                    && !controls.canPowerOn,
                "a powered idle session should accept ordinary operator starts");

        snapshot.status = ngc::SimulationStatus::Running;
        snapshot.activity = ngc::SimulationActivity::Program;
        snapshot.programOperation = ngc::ProgramOperationPresentation::Running;
        controls = ngc::gui::machineSessionControls(snapshot, true);
        require(!controls.idle && !controls.canStart && controls.canFeedHold
                    && controls.canStop,
                "a queued program must own the GUI before coordinator dispatch catches up");

        snapshot.machineActivity = ngc::MachineActivity::Holding;
        snapshot.status = ngc::SimulationStatus::Holding;
        snapshot.programOperation =
            ngc::ProgramOperationPresentation::FeedHoldPending;
        controls = ngc::gui::machineSessionControls(snapshot, true);
        require(!controls.canFeedHold && !controls.canResume && controls.canStop,
                "a feed-hold transition should allow Stop but not another hold or early Resume");

        snapshot.status = ngc::SimulationStatus::Paused;
        snapshot.programOperation = ngc::ProgramOperationPresentation::Held;
        controls = ngc::gui::machineSessionControls(snapshot, true);
        require(controls.canResume && controls.canStop,
                "a held program should expose Resume and Stop");

        snapshot.programOperation =
            ngc::ProgramOperationPresentation::ProgramPaused;
        controls = ngc::gui::machineSessionControls(snapshot, true);
        require(controls.canResume && controls.canStop
                    && ngc::gui::programOperationName(snapshot.programOperation)
                        == "M0 pause",
                "an M0 pause should be named distinctly and expose Resume and Stop");

        snapshot.programOperation = ngc::ProgramOperationPresentation::Resuming;
        controls = ngc::gui::machineSessionControls(snapshot, true);
        require(!controls.canFeedHold && !controls.canResume && controls.canStop,
                "a feed-resume transition should allow Stop but no competing feed control");

        snapshot.status = ngc::SimulationStatus::Running;
        snapshot.activity = ngc::SimulationActivity::Homing;
        snapshot.machineActivity = ngc::MachineActivity::Homing;
        snapshot.programOperation = ngc::ProgramOperationPresentation::Inactive;
        controls = ngc::gui::machineSessionControls(snapshot, true);
        require(!controls.canStart && !controls.canHome && !controls.canJog
                    && !controls.canFeedHold && controls.canStop,
                "homing should exclusively own motion-producing GUI controls");
        require(ngc::gui::controllerDataUnavailableReason(snapshot)
                    == "Homing currently owns the Simulation session.",
                "controller-data inhibition should identify its Simulation motion owner");

        snapshot.status = ngc::SimulationStatus::Error;
        snapshot.machineActivity = ngc::MachineActivity::Faulted;
        snapshot.programOperation = ngc::ProgramOperationPresentation::Failed;
        controls = ngc::gui::machineSessionControls(snapshot, true);
        require(!controls.canPowerOn && !controls.canPowerOff && !controls.canStop,
                "a stationary faulted session should inhibit power and motion commands");
        require(ngc::gui::unavailableMotionReason(snapshot)
                    == "The Simulation session is faulted.",
                "faulted sessions should explain why motion is unavailable");
        require(ngc::gui::sessionCommandRejectionReason(
                    ngc::SessionCommandRejection::MotionOwned)
                    == "another operation owns the controlled session",
                "the GUI should translate structured command rejection details");

        const std::string previewModalText = "G21 G90 G64";
        snapshot.activePresentation.modalGCodes = {"G20", "G91", "G61"};
        require(ngc::gui::machineModalText(snapshot) == "G20 G91 G61",
                "machine modal presentation should use only the controlled session snapshot");
        require(ngc::gui::machineModalText(snapshot) != previewModalText,
                "Preview modal state must not affect machine modal presentation");

        snapshot.machinePosition = {10.0, 20.0, 30.0, 40.0, 50.0, 60.0};
        snapshot.activePresentation.workCoordinateSystem =
            ngc::WorkCoordinateSystem {"G55", {1.0, 2.0, 3.0, 4.0, 5.0, 6.0}};
        snapshot.activePresentation.tool =
            ngc::ToolGeometry {7, {0.1, 0.2, 0.3, 0.4, 0.5, 0.6}, 0.25};
        snapshot.activePresentation.activeToolOffset =
            {0.5, 1.0, 1.5, 2.0, 2.5, 3.0};
        snapshot.spindleRunning = true;
        snapshot.spindleSpeed = 1200.0;
        snapshot.spindleDirection = ngc::Direction::CCW;
        const auto dro = ngc::gui::operatorDro(snapshot);
        require(dro.workCoordinateSystem == "G55" && dro.tool == 7,
                "the operator DRO should identify the active WCS and tool");
        requireNear(dro.workPosition.x, 8.5,
                    "the operator DRO should remove WCS and applied tool offsets");
        requireNear(dro.workPosition.c, 51.0,
                    "the operator DRO should derive rotary work coordinates");
        requireNear(dro.toolTipPosition.z, 29.7,
                    "the operator DRO should derive the physical tool-tip position");
        require(dro.spindleRunning && dro.spindleSpeed == 1200.0
                    && dro.spindleDirection == ngc::Direction::CCW
                    && dro.motionOwner == ngc::MachineActivity::Faulted,
                "the operator DRO should retain live spindle and motion-owner state");
    }

    void testInProcessSimulationRuntimePersistsAcrossTimedEpochs() {
        ngc::InProcessSimulationRuntime runtime(
            {}, { .servoPeriod = 0.001, .schedulerPeriod = 0.002 });
        auto *const endpoint = &runtime.endpoint();
        runtime.start();
        runtime.setTickMultiplier(2);

        require(runtime.beginTimedExecution(),
                "Simulation runtime should start its first timed epoch");
        auto first = runtime.snapshot();
        for (auto attempt = 0; attempt < 1000 && first.servoTicks == 0; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            first = runtime.snapshot();
        }
        require(first.servoTicks > 0,
                "persistent Simulation scheduler should execute servo ticks");
        require(first.tickMultiplier == 2,
                "Simulation runtime should own accelerated playback configuration");
        runtime.endTimedExecution();

        const auto stoppedTicks = runtime.snapshot().servoTicks;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        require(runtime.snapshot().servoTicks == stoppedTicks,
                "idle Simulation runtime should not advance a timed epoch");
        require(&runtime.endpoint() == endpoint,
                "Simulation runtime should preserve its backend between epochs");

        require(runtime.beginTimedExecution(),
                "Simulation runtime should start a second timed epoch");
        auto second = runtime.snapshot();
        for (auto attempt = 0; attempt < 1000 && second.servoTicks == 0; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            second = runtime.snapshot();
        }
        require(second.servoTicks > 0,
                "persistent Simulation scheduler should execute a later epoch");
        runtime.endTimedExecution();
        static_cast<void>(runtime.stop());
    }

    void testInProcessSimulationServiceRequestsSerializeEmergencyStop() {
        ngc::InProcessSimulationRuntime runtime(
            {}, { .servoPeriod = 0.001, .schedulerPeriod = 0.002 });
        runtime.start();
        runtime.serviceImmediate();
        runtime.setTickMultiplier(1000);

        std::uint64_t servicedTicks = 0;
        std::thread service([&] {
            servicedTicks = runtime.advanceServiceMotionPeriod();
        });
        runtime.requestEmergencyStop(ngc::EmergencyStopSource::Gui);
        service.join();

        const auto guiSource = ngc::emergencyStopSourceMask(
            ngc::EmergencyStopSource::Gui);
        auto status = runtime.emergencyStopStatus();
        for (auto attempt = 0;
             attempt < 1000 && (status.latchedSources & guiSource) == 0;
             ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            status = runtime.emergencyStopStatus();
        }
        require((status.latchedSources & guiSource) != 0,
                "started Simulation service motion should acknowledge an emergency stop");
        require(servicedTicks
                    == runtime.servoTicksPerSchedulerPeriod() * 1000,
                "started Simulation service motion should acknowledge its complete request");
        static_cast<void>(runtime.stop());
    }

#ifdef __linux__
    void testHostedExecutorRuntimeOwnsFixedPeriodLifecycle() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        ngc::HostedExecutorRuntime runtime(*configuration);

        runtime.start();
        for (auto attempt = 0;
             attempt < 1000 && runtime.servoTicks() < 2; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(runtime.started() && runtime.servoTicks() >= 2,
                "production executor runtime should advance its fixed-period servo host");

        ngc::StationaryBackendState stationary;
        stationary.commanded.position.x = 0.25;
        stationary.feedback = stationary.commanded;
        stationary.commandedJoints.position[0] = 0.5;
        stationary.feedbackJoints = stationary.commandedJoints;
        require(!runtime.restoreStationaryState(stationary),
                "running production executor runtime should reject state restoration");

        static_cast<void>(runtime.stop());
        const auto stoppedTicks = runtime.servoTicks();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        require(!runtime.started() && runtime.servoTicks() == stoppedTicks,
                "stopped production executor runtime should stop its servo host");
        require(runtime.restoreStationaryState(stationary),
                "stopped production executor runtime should restore stationary state");
        runtime.serviceImmediate();
        ngc::ExecutionSnapshot snapshot;
        require(runtime.endpoint().tryTakeSnapshot(snapshot),
                "restored production executor runtime should publish a snapshot");
        requireNear(snapshot.commanded.position.x, 0.25,
                    "production runtime should restore commanded axis position");
        requireNear(snapshot.commandedJoints.position[0], 0.5,
                    "production runtime should restore commanded joint position");
    }

    void testHostedExecutorRuntimePublishesBoundedTiming() {
        ngc::HostedExecutorRuntimeConfiguration configuration;
        configuration.servoPeriod = 0.0001;
        configuration.timingPublicationTicks = 4;
        ngc::HostedExecutorRuntime runtime(configuration);

        runtime.start();
        for (auto attempt = 0;
             attempt < 1000 && runtime.servoTicks() < 8; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        ngc::RealtimeTimingSummary timing;
        require(runtime.tryTakeRealtimeTiming(timing),
                "production executor runtime should publish bounded timing summaries");
        require(timing.sampleCount == 4 && timing.lastTick >= timing.firstTick,
                "production timing summary should cover its configured publication interval");
        require(timing.maximumExecutionNanoseconds > 0,
                "production timing summary should measure executor work");
        require(timing.minimumDeadlineSlackNanoseconds
                    <= static_cast<std::int64_t>(100'000),
                "production timing summary should measure remaining deadline slack");
        const auto wakeSamples = std::accumulate(
            timing.wakeLatenessHistogram.begin(),
            timing.wakeLatenessHistogram.end(), std::uint64_t{0});
        const auto executionSamples = std::accumulate(
            timing.executionHistogram.begin(),
            timing.executionHistogram.end(), std::uint64_t{0});
        require(wakeSamples == timing.sampleCount
                    && executionSamples == timing.sampleCount,
                "production timing histograms should account for every measured tick");

        static_cast<void>(runtime.stop());
    }

    void testHostedExecutorRuntimeReportsIoFault() {
        ngc::HostedExecutorRuntimeConfiguration configuration;
        auto io = std::make_unique<ObservingProductionExecutorIo>(
            ObservingProductionExecutorIo::TEST_FAULT);
        const auto *observation = io.get();
        ngc::HostedExecutorRuntime runtime(
            configuration, std::move(io));

        require(runtime.advanceServiceMotionPeriod() == 1,
                "production runtime did not execute its faulting I/O period");
        ngc::ExecutionSnapshot snapshot;
        require(runtime.endpoint().tryTakeSnapshot(snapshot)
                    && snapshot.state == ngc::BackendState::Faulted
                    && snapshot.faultCode
                        == ObservingProductionExecutorIo::TEST_FAULT,
                "production runtime did not report its I/O fault");
        require(!observation->lastOutputs.executorEnabled,
                "production runtime retained enabled outputs after an I/O fault");

        const auto stopped = runtime.stop();
        require(stopped && stopped->state == ngc::BackendState::Faulted
                    && stopped->faultCode
                        == ObservingProductionExecutorIo::TEST_FAULT,
                "faulted executor shutdown should preserve the terminal fault state");

        runtime.start();
        static_cast<void>(runtime.stop());
        require(observation->safeOutputsEstablished,
                "faulted runtime stop did not establish safe physical outputs");
    }

    void testHostedExecutorRuntimeWaitsForIoExecutionReadiness() {
        ngc::HostedExecutorRuntimeConfiguration configuration;
        configuration.servoPeriod = 0.25;
        auto io = std::make_unique<ObservingProductionExecutorIo>();
        auto *const observation = io.get();
        observation->readyForExecution = false;
        ngc::HostedExecutorRuntime runtime(
            configuration, std::move(io));
        auto &backend = runtime.endpoint();
        const auto submit = [&](const ngc::ControlRequest &request) {
            require(backend.trySubmit(request)
                        == ngc::SubmitResult::Submitted,
                    "execution-readiness setup control should fit");
            runtime.serviceImmediate();
        };

        submit(ngc::ResetRequest{1, 81});
        submit(ngc::EnableRequest{2});

        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = 81;
        chunk.id = 811;
        chunk.branch = 1;
        ngc::AxisPolynomialSpan motion;
        motion.id = 1;
        motion.duration = 1.0;
        motion.inverseDuration = 1.0;
        motion.inverseDurationSquared = 1.0;
        motion.inverseDurationCubed = 1.0;
        motion.coefficients[0].x = 1.0;
        require(chunk.normalMotion.push(motion),
                "execution-readiness motion should fit");
        auto stop = motion;
        stop.id = 2;
        stop.duration = 0.25;
        stop.inverseDuration = 4.0;
        stop.inverseDurationSquared = 16.0;
        stop.inverseDurationCubed = 64.0;
        stop.origin.x = 1.0;
        stop.coefficients[0].x = 0.0;
        require(chunk.stopTail.push(stop),
                "execution-readiness stop tail should fit");
        chunk.branchState.position.x = 1.0;
        chunk.stopState.position.x = 1.0;
        require(backend.tryPublish(chunk)
                    == ngc::PublishResult::Published,
                "execution-readiness plan should publish");
        require(backend.trySubmit(ngc::StartRequest{3, chunk.epoch})
                    == ngc::SubmitResult::Submitted,
                "execution-readiness start should fit");

        require(runtime.advanceServiceMotionPeriod() == 1,
                "blocked execution-readiness tick did not run");
        ngc::ExecutionSnapshot snapshot;
        auto foundSnapshot = false;
        while (backend.tryTakeSnapshot(snapshot)) {
            foundSnapshot = true;
        }
        require(foundSnapshot
                    && snapshot.state == ngc::BackendState::Running
                    && snapshot.activeChunk == 0
                    && snapshot.commanded.position.x == 0.0,
                "unready physical I/O allowed logical motion to advance");

        observation->readyForExecution = true;
        require(runtime.advanceServiceMotionPeriod() == 1,
                "released execution-readiness tick did not run");
        foundSnapshot = false;
        while (backend.tryTakeSnapshot(snapshot)) {
            foundSnapshot = true;
        }
        require(foundSnapshot && snapshot.activeChunk == chunk.id
                    && snapshot.commanded.position.x > 0.0,
                "ready physical I/O did not release logical motion");
    }

    void testHostedExecutorRuntimeMakesDirectStopTerminalAndSafe() {
        ngc::HostedExecutorRuntimeConfiguration configuration;
        auto io = std::make_unique<ObservingProductionExecutorIo>();
        const auto *observation = io.get();
        ngc::HostedExecutorRuntime runtime(
            configuration, std::move(io));
        auto &backend = runtime.endpoint();
        const auto submit = [&](const ngc::ControlRequest &request) {
            require(backend.trySubmit(request) == ngc::SubmitResult::Submitted,
                    "direct-stop setup control should fit");
            runtime.serviceImmediate();
        };

        submit(ngc::ResetRequest{1, 1});
        submit(ngc::EnableRequest{2});
        submit(ngc::StartRequest{3, 1});
        ngc::ExecutionSnapshot snapshot;
        while (backend.tryTakeSnapshot(snapshot)) { }
        require(snapshot.state == ngc::BackendState::Running
                    && observation->lastOutputs.executorEnabled,
                "direct-stop fixture did not enable its executor outputs");

        runtime.start();
        const auto stopped = runtime.stop();

        require(stopped && stopped->state == ngc::BackendState::Faulted
                    && stopped->faultCode
                        == ngc::PRODUCTION_EXECUTOR_RUNTIME_STOP_FAULT
                    && observation->safeOutputsEstablished
                    && !observation->lastOutputs.executorEnabled,
                "direct runtime stop did not become terminal with safe outputs");
    }

    void testMachineSessionRejectsUnverifiedSafeShutdown() {
        ngc::HostedExecutorRuntimeConfiguration configuration;
        auto io = std::make_unique<ObservingProductionExecutorIo>(
            0, ObservingProductionExecutorIo::TEST_SAFE_OUTPUT_FAULT);
        const auto *observation = io.get();
        ngc::HostedExecutorRuntime runtime(configuration, std::move(io));
        ngc::MachineSession session(
            UNIT, ngc::InterpretationMode::MachineRun, runtime, {});

        require(session.powerOn(),
                "safe-shutdown failure fixture did not power on");
        require(!session.powerOff()
                    && session.coordinator().powerState()
                        == ngc::MachinePowerState::Unavailable
                    && observation->safeOutputsEstablished,
                "unverified physical safe shutdown was reported as Off");
        const auto repeated = runtime.stop();
        require(!repeated && repeated.error().reason
                    == ngc::BackendStopFailureReason::SafeOutputsUnverified,
                "repeated runtime stop lost its terminal safe-output failure");
    }

    void testProductionExecutorTimingBackpressureDoesNotBlockServo() {
        ngc::HostedExecutorRuntimeConfiguration configuration;
        configuration.servoPeriod = 0.0001;
        configuration.timingPublicationTicks = 1;
        ngc::HostedExecutorRuntime runtime(configuration);

        runtime.start();
        for (auto attempt = 0;
             attempt < 1000 && runtime.servoTicks() < 80; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(runtime.servoTicks() >= 80,
                "full production timing channel should not stop servo progress");

        ngc::RealtimeTimingSummary timing;
        require(runtime.tryTakeRealtimeTiming(timing),
                "production timing backpressure fixture should fill its channel");
        const auto releaseTick = runtime.servoTicks();
        for (auto attempt = 0;
             attempt < 1000
                 && runtime.servoTicks() < releaseTick + 2; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        auto observedBackpressure = false;
        while (runtime.tryTakeRealtimeTiming(timing)) {
            observedBackpressure = observedBackpressure
                || timing.failedPublications != 0;
        }
        require(observedBackpressure,
                "production timing should report failed nonblocking publications after recovery");

        static_cast<void>(runtime.stop());
    }

    void testFrontendLossDisablesRunningExecutorWithoutPlan() {
        ngc::HostedExecutorRuntimeConfiguration configuration;
        ngc::HostedExecutorRuntime runtime(configuration);
        auto &backend = runtime.endpoint();
        const auto submit = [&](const ngc::ControlRequest &request) {
            require(backend.trySubmit(request) == ngc::SubmitResult::Submitted,
                    "frontend-loss setup control should fit");
            runtime.serviceImmediate();
        };

        submit(ngc::ResetRequest{1, 1});
        submit(ngc::EnableRequest{2});
        submit(ngc::StartRequest{3, 1});

        ngc::ExecutionSnapshot snapshot;
        while (backend.tryTakeSnapshot(snapshot)) { }
        require(snapshot.state == ngc::BackendState::Running
                    && snapshot.activeChunk == 0,
                "frontend-loss setup should be running without a plan");

        ngc::ExecutorDemandController demand(backend);
        ngc::BackendLifecycleController lifecycle(runtime, demand);
        require(lifecycle.disableAndStop().has_value(),
                "frontend loss should converge executor shutdown");
        const auto stopped = runtime.stop();
        require(stopped && stopped->state == ngc::BackendState::Disabled,
                "frontend loss should disable a running executor without a plan");
    }

    void testIpcBridgeShutdownContinuesForwardedDemandGeneration() {
        ngc::HostedExecutorRuntimeConfiguration configuration;
        ngc::HostedExecutorRuntime runtime(configuration);
        auto region = std::make_unique<ngc::IpcSharedRegion>();
        ngc::initializeIpcSharedRegion(*region, {}, 1, {{1, ngc::window_transport::Mode::Legacy, 0.001}});
        ngc::IpcExecutorBridge bridge(*region, runtime, runtime.endpoint());

        // Leave observations unread while lifecycle demands cross the bridge.
        runtime.serviceImmediate();
        require(bridge.service(false), "IPC bridge should publish its initial observation");

        ngc::SharedLatestValueProducer<ngc::ExecutorDemand> producer(region->demand);
        producer.publish({
            .generation = 17,
            .epoch = 1,
            .mode = ngc::ExecutorDemandMode::Idle,
        });
        require(bridge.service(true),
                "IPC bridge should forward the remote demand");

        runtime.serviceImmediate();
        require(bridge.service(false), "IPC bridge should replace the unread observation");
        ngc::SharedLatestValueConsumer<ngc::ExecutionSnapshot> reader(region->snapshots);
        ngc::ExecutionSnapshot snapshot;
        require(reader.consumeLatest(snapshot) && snapshot.acknowledgedDemandGeneration == 17,
                "a delayed IPC reader must see the acknowledged generation");

        const auto stopped = bridge.shutdown();
        require(stopped
                    && stopped->state == ngc::BackendState::Disabled
                    && stopped->acknowledgedDemandGeneration == 18,
                "IPC bridge shutdown should continue the forwarded demand generation");
    }
#endif

    void resetEmergencyStopLeavingBackendEvents(ngc::BackendRuntime &runtime) {
        runtime.requestEmergencyStop(ngc::EmergencyStopSource::Gui);
        static_cast<void>(runtime.advanceServiceMotionPeriod());
        require(runtime.emergencyStopStatus().latchedSources != 0,
                "homing stale-event fixture did not latch its emergency stop");

        runtime.releaseEmergencyStop(ngc::EmergencyStopSource::Gui);
        const auto resetGeneration = runtime.requestEmergencyStopReset();
        static_cast<void>(runtime.advanceServiceMotionPeriod());
        const auto reset = runtime.emergencyStopStatus();
        require(reset.acknowledgedResetGeneration == resetGeneration
                    && reset.latchedSources == 0
                    && reset.resetResult == ngc::EmergencyStopResetResult::Cleared,
                "homing stale-event fixture did not reset its emergency stop");
    }

    void testHomingControllerOwnsBackendNeutralSequence() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        ngc::InProcessSimulationRuntime runtime(*configuration);
        ngc::ExecutorDemandController demand(runtime.endpoint());
        ngc::HomingController controller(
            configuration->axes, configuration->joints, configuration->homing,
            runtime.endpoint(), demand);
        const ngc::HomingRuntimeCallbacks callbacks {
            .stopRequested = [] {
                return false;
            },
            .prepareTriggeredMove = [&](const ngc::TriggeredJointMove &move) {
                for (const auto &trigger : move.triggers) {
                    const auto joint = std::ranges::find(
                        configuration->joints, trigger.joint,
                        &ngc::JointConfiguration::id);
                    if (joint == configuration->joints.end()) {
                        return false;
                    }
                    const auto position =
                        joint->homing.switchPosition * joint->coordinateScale;
                    if (!runtime.configureSyntheticJointInput(
                            move.moveId, trigger.joint, position)) {
                        return false;
                    }
                }

                return true;
            },
            .serviceImmediate = [&] {
                runtime.advanceImmediate(0.0);
            },
            .advanceServiceMotionPeriod = [&] {
                return runtime.advanceServiceMotionPeriod();
            },
            .waitForServiceMotion = [] { },
            .stopRuntime = [&] {
                return runtime.stop();
            },
            .faultSession = [] { },
            .unavailableSession = [] { },
            .observe = {},
        };
        const ngc::position_t startingPosition {
            6.0, 6.0, -6.0, 0.0, 0.0, 0.0,
        };

        resetEmergencyStopLeavingBackendEvents(runtime);
        runtime.setTickMultiplier(1000);
        const auto homing = controller.run(1, startingPosition, callbacks);
        require(homing.has_value(), homing ? ""
            : "mock homing after emergency-stop reset failed: " + homing.error());
        require(homing->outcome == ngc::HomingOutcome::Completed,
                "backend-neutral homing controller should complete its sequence");
        ngc::JointMask configuredJoints = 0;
        for (const auto &joint : configuration->joints) {
            configuredJoints |= ngc::JointMask {1} << joint.id;
        }
        require(homing->homedJoints == configuredJoints,
                "homing controller should mark every completed configured joint homed");
        for (const auto &axis : configuration->axes) {
            double expected = 0.0;
            for (const auto id : axis.joints) {
                const auto joint = std::ranges::find(
                    configuration->joints, id, &ngc::JointConfiguration::id);
                require(joint != configuration->joints.end(),
                        "homing-controller fixture joint should exist");
                expected += joint->homing.homePosition;
            }
            expected /= static_cast<double>(axis.joints.size());
            const auto actual = [&] {
                switch (axis.axis) {
                    case ngc::Machine::Axis::X: return homing->observation.machinePosition.x;
                    case ngc::Machine::Axis::Y: return homing->observation.machinePosition.y;
                    case ngc::Machine::Axis::Z: return homing->observation.machinePosition.z;
                    case ngc::Machine::Axis::A: return homing->observation.machinePosition.a;
                    case ngc::Machine::Axis::B: return homing->observation.machinePosition.b;
                    case ngc::Machine::Axis::C: return homing->observation.machinePosition.c;
                }

                return 0.0;
            }();
            requireNear(actual, expected,
                        "homing controller should finish each axis at configured home");
        }
    }

    void testHomingControllerRejectsSwitchThatRemainsActiveAfterBackoff() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(),
                configuration ? "" : configuration.error());
        ngc::InProcessSimulationRuntime runtime(*configuration);
        runtime.setTickMultiplier(1000);
        ngc::ExecutorDemandController demand(runtime.endpoint());
        ngc::HomingController controller(
            configuration->axes, configuration->joints,
            configuration->homing, runtime.endpoint(), demand);
        const ngc::HomingRuntimeCallbacks callbacks {
            .stopRequested = [] {
                return false;
            },
            .prepareTriggeredMove = [&](
                const ngc::TriggeredJointMove &move) {
                for (const auto &trigger : move.triggers) {
                    const auto joint = std::ranges::find(
                        configuration->joints, trigger.joint,
                        &ngc::JointConfiguration::id);
                    if (joint == configuration->joints.end()) {
                        return false;
                    }
                    auto position = joint->homing.switchPosition
                        * joint->coordinateScale;
                    if (move.checkTriggersAtStart) {
                        const auto direction = std::copysign(
                            1.0, joint->homing.searchVelocity
                                * joint->coordinateScale);
                        position = direction > 0.0 ? -1.0e6 : 1.0e6;
                    }
                    if (!runtime.configureSyntheticJointInput(
                            move.moveId, trigger.joint, position)) {
                        return false;
                    }
                }

                return true;
            },
            .serviceImmediate = [&] {
                runtime.advanceImmediate(0.0);
            },
            .advanceServiceMotionPeriod = [&] {
                return runtime.advanceServiceMotionPeriod();
            },
            .waitForServiceMotion = [] { },
            .stopRuntime = [&] {
                return runtime.stop();
            },
            .faultSession = [] { },
            .unavailableSession = [] { },
            .observe = {},
        };

        const auto homing = controller.run(1, {}, callbacks);
        require(!homing
                    && homing.error().find("homing backend fault")
                        != std::string::npos,
                "homing accepted a switch that did not release after backoff");
    }

    void testJoggingControllerQuiescesAfterControlBackpressure(
            const FailingControlBackend::Failure failure) {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(),
                configuration ? "" : configuration.error());
        ngc::InProcessSimulationRuntime runtime(*configuration);
        FailingControlBackend backend(runtime.endpoint(), failure);
        ngc::ExecutorDemandController demand(backend);
        ngc::JoggingController controller(
            configuration->axes, configuration->joints, backend, demand);

        const auto axis = std::ranges::find(
            configuration->axes, ngc::Machine::Axis::Y,
            &ngc::AxisConfiguration::axis);
        require(axis != configuration->axes.end(),
                "backpressure fixture should find configured Y");
        ngc::JointMask joints = 0;
        double stopJerk = std::numeric_limits<double>::infinity();
        for (const auto id : axis->joints) {
            joints |= ngc::JointMask {1} << id;
            const auto joint = std::ranges::find(
                configuration->joints, id, &ngc::JointConfiguration::id);
            require(joint != configuration->joints.end(),
                    "backpressure fixture should find each Y joint");
            stopJerk = std::min(stopJerk, joint->maxJerk);
        }

        constexpr std::uint32_t leaseTicks = 10000;
        constexpr ngc::JogId jog = 711;
        const ngc::StartContinuousJogRequest start {
            .id = 710,
            .jog = jog,
            .target = {ngc::JogTargetType::JointGroup, ngc::AxisId::Y, joints},
            .signedVelocity = 0.5,
            .limits = {
                axis->maxVelocity,
                configuration->jogging.acceleration,
                configuration->jogging.jerk,
            },
            .stopLimits = {
                axis->maxVelocity,
                axis->maxAcceleration,
                stopJerk,
            },
            .leaseTicks = leaseTicks,
        };
        ngc::JoggingObservation observation;
        bool controlIssued = false;
        std::uint64_t failureTick = 0;
        const auto nextControl = [&]() -> std::optional<ngc::ControlRequest> {
            if (!observation.hasActiveMotion || controlIssued) {
                return std::nullopt;
            }
            controlIssued = true;
            failureTick = observation.servoTicks;
            if (failure != FailingControlBackend::Failure::JogStop) {
                return ngc::SetContinuousJogVelocityRequest {712, jog, 0.25};
            }

            return ngc::StopJogRequest {712, jog};
        };
        bool runtimeStopped = false;
        bool sessionFaulted = false;
        const ngc::JoggingRuntimeCallbacks callbacks {
            .shutdownRequested = [] {
                return false;
            },
            .serviceImmediate = [&] {
                runtime.advanceImmediate(0.0);
            },
            .advanceServiceMotionPeriod = [&] {
                return runtime.advanceServiceMotionPeriod();
            },
            .waitForServiceMotion = [] { },
            .stopRuntime = [&] {
                runtimeStopped = true;
                return runtime.stop();
            },
            .faultSession = [&] {
                sessionFaulted = true;
            },
            .unavailableSession = [] { },
            .observe = [&](const ngc::JoggingObservation &value) {
                observation = value;
            },
        };

        const auto result = controller.run(
            1, {}, ngc::ControlRequest {start}, nextControl, callbacks);
        require(!result, "injected jog control backpressure should fail the operation");
        require(result.error().find("motion backend jog control channel is full")
                    != std::string::npos,
                "jog cleanup should preserve the original submission error");
        require(controlIssued && backend.failed,
                "backpressure should be injected only after the jog became active");
        require(std::ranges::any_of(
                    backend.demands.begin(),
                    backend.demands.begin() + backend.demandCount,
                    [](const ngc::ExecutorDemand &value) {
                        return value.mode == ngc::ExecutorDemandMode::Stop;
                    }),
                "failed jog control should publish lifecycle Stop through the demand mailbox");
        if (failure == FailingControlBackend::Failure::JogUpdateAndStopDemand) {
            require(runtimeStopped && sessionFaulted
                        && result.error().find("cleanup failed") != std::string::npos,
                    "failed cleanup Stop should stop the runtime, fault the session, and augment diagnostics");
        } else {
            require(!runtimeStopped && !sessionFaulted,
                    "successful explicit cleanup should not use the runtime-stop fallback");
            require(!observation.hasActiveMotion
                        && observation.servoTicks - failureTick < leaseTicks,
                    "explicit cleanup should reach rest before dead-man lease expiry");
            for (const auto id : axis->joints) {
                require(std::abs(observation.joints.velocity[id]) <= 1e-10
                            && std::abs(observation.joints.acceleration[id]) <= 1e-10,
                        "failed jog cleanup should return every participating joint at rest");
            }
        }
    }

    void testHomingControllerQuiescesAfterPostStartFailure() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(),
                configuration ? "" : configuration.error());
        ngc::InProcessSimulationRuntime runtime(*configuration);
        FailingControlBackend backend(
            runtime.endpoint(), FailingControlBackend::Failure::JogStop);
        ngc::ExecutorDemandController demand(backend);
        ngc::HomingController controller(
            configuration->axes, configuration->joints,
            configuration->homing, backend, demand);
        ngc::HomingObservation observation;
        bool runtimeStopped = false;
        bool sessionFaulted = false;
        const ngc::HomingRuntimeCallbacks callbacks {
            .stopRequested = [] {
                return false;
            },
            .prepareTriggeredMove = [](const ngc::TriggeredJointMove &) {
                return false;
            },
            .serviceImmediate = [&] {
                runtime.advanceImmediate(0.0);
            },
            .advanceServiceMotionPeriod = [&] {
                return runtime.advanceServiceMotionPeriod();
            },
            .waitForServiceMotion = [] { },
            .stopRuntime = [&] {
                runtimeStopped = true;
                return runtime.stop();
            },
            .faultSession = [&] {
                sessionFaulted = true;
            },
            .unavailableSession = [] { },
            .observe = [&](const ngc::HomingObservation &value) {
                observation = value;
            },
        };

        const auto result = controller.run(1, {}, callbacks);
        require(!result
                    && result.error().find(
                        "homing runtime failed to prepare a triggered move")
                        != std::string::npos,
                "homing cleanup should preserve a post-start operation error");
        require(std::ranges::any_of(
                    backend.demands.begin(),
                    backend.demands.begin() + backend.demandCount,
                    [](const ngc::ExecutorDemand &value) {
                        return value.mode == ngc::ExecutorDemandMode::Stop;
                    }),
                "post-start homing failure should publish lifecycle Stop");
        require(!runtimeStopped && !sessionFaulted
                    && !observation.hasActiveMotion,
                "post-start homing failure should quiesce without the runtime fallback");
    }

#ifdef __linux__
    void testHostedExecutorRuntimeRunsHomingController() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        ngc::HostedExecutorRuntime runtime(
            *configuration,
            std::make_unique<ScheduledTriggerProductionExecutorIo>());
        ngc::ExecutorDemandController demand(runtime.endpoint());
        ngc::HomingController controller(
            configuration->axes, configuration->joints, configuration->homing,
            runtime.endpoint(), demand);
        const ngc::HomingRuntimeCallbacks callbacks {
            .stopRequested = [] {
                return false;
            },
            .prepareTriggeredMove = [&](const ngc::TriggeredJointMove &move) {
                return runtime.prepareTriggeredJointMove(move);
            },
            .serviceImmediate = [&] {
                runtime.serviceImmediate();
            },
            .advanceServiceMotionPeriod = [&] {
                return runtime.advanceServiceMotionPeriod();
            },
            .waitForServiceMotion = [&] {
                runtime.waitForServiceMotion();
            },
            .stopRuntime = [&] {
                return runtime.stop();
            },
            .faultSession = [] { },
            .unavailableSession = [] { },
            .observe = {},
        };
        const ngc::position_t startingPosition {
            6.0, 6.0, -6.0, 0.0, 0.0, 0.0,
        };

        resetEmergencyStopLeavingBackendEvents(runtime);
        const auto homing = controller.run(1, startingPosition, callbacks);
        require(homing.has_value(), homing ? ""
            : "hosted homing after emergency-stop reset failed: " + homing.error());
        require(homing->outcome == ngc::HomingOutcome::Completed,
                "production executor runtime should complete backend-neutral homing");
        ngc::JointMask configuredJoints = 0;
        for (const auto &joint : configuration->joints) {
            configuredJoints |= ngc::JointMask{1} << joint.id;
            requireNear(
                homing->observation.joints.position[joint.id],
                joint.homing.homePosition * joint.coordinateScale,
                "production executor runtime should finish a homed joint at home");
            require(std::abs(
                        homing->observation.joints.velocity[joint.id]) <= 1e-10
                    && std::abs(
                        homing->observation.joints.acceleration[joint.id]) <= 1e-10,
                    "production executor runtime should finish a homed joint at rest");
        }
        require(homing->homedJoints == configuredJoints,
                "production executor runtime should report every configured joint homed");
    }
#endif

    void testMachineSessionOwnsBackendNeutralServiceOperations() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        ngc::InProcessSimulationRuntime runtime(*configuration);
        runtime.setTickMultiplier(1000);
        ngc::MachineSession session(
            configuration->unit, ngc::InterpretationMode::Simulation,
            runtime, configuration->trajectory);
        session.configureJogging(configuration->axes, configuration->joints);
        session.configureHoming(
            configuration->axes, configuration->joints, configuration->homing);
        require(session.powerOn(), "jogging session should power on");

        const auto axis = std::ranges::find(
            configuration->axes, ngc::Machine::Axis::Y,
            &ngc::AxisConfiguration::axis);
        require(axis != configuration->axes.end(),
                "session jogging test should find configured Y");
        ngc::JointMask joints = 0;
        double stopJerk = std::numeric_limits<double>::infinity();
        for (const auto id : axis->joints) {
            joints |= ngc::JointMask {1} << id;
            const auto joint = std::ranges::find(
                configuration->joints, id, &ngc::JointConfiguration::id);
            require(joint != configuration->joints.end(),
                    "session jogging test should find each Y joint");
            stopJerk = std::min(stopJerk, joint->maxJerk);
        }
        const ngc::StartContinuousJogRequest request {
            .id = 600,
            .jog = 601,
            .target = {ngc::JogTargetType::JointGroup, ngc::AxisId::Y, joints},
            .signedVelocity = 0.5,
            .limits = {
                axis->maxVelocity,
                configuration->jogging.acceleration,
                configuration->jogging.jerk,
            },
            .stopLimits = {
                axis->maxVelocity,
                axis->maxAcceleration,
                stopJerk,
            },
            .leaseTicks = 10000,
        };
        require(session.queueJog(ngc::ControlRequest {request}),
                "powered session should admit a jogging operation");
        auto dispatched = session.dispatchNextOperation();
        require(dispatched.has_value() && *dispatched,
                dispatched ? "MachineSession should dispatch its queued jog"
                           : dispatched.error());
        auto *jog = std::get_if<ngc::StartJog>(&**dispatched);
        require(jog,
                "session dispatch should retain the admitted jog request");
        require(session.coordinator().commands().tryPush(ngc::Stop {}),
                "session Stop should queue behind a started jog");
        const ngc::position_t startingPosition {
            6.0, 6.0, -6.0, 0.0, 0.0, 0.0,
        };

        const auto jogging = session.runJogging(startingPosition, jog->request);
        require(jogging.has_value(), jogging ? "" : jogging.error());
        require(jogging->outcome == ngc::JoggingOutcome::Stopped
                    && jogging->stopReason == ngc::JogStopReason::RequestedStop,
                "MachineSession should translate Stop into a token-matched constrained jog stop");
        require(session.coordinator().activity() == ngc::MachineActivity::Idle,
                "jog completion should release session motion ownership");
        for (const auto id : axis->joints) {
            require(std::abs(jogging->observation.joints.velocity[id]) <= 1e-10
                        && std::abs(jogging->observation.joints.acceleration[id]) <= 1e-10,
                    "session-owned jogging should return every participating joint at rest");
        }
        require(session.queueHoming(),
                "idle powered session should admit a later homing operation");
        auto homingDispatch = session.dispatchNextOperation();
        require(homingDispatch.has_value() && *homingDispatch
                    && std::holds_alternative<ngc::StartHoming>(**homingDispatch),
                homingDispatch ? "MachineSession should dispatch its queued homing operation"
                               : homingDispatch.error());
        const auto homing = session.runHoming(jogging->observation.machinePosition);
        require(homing.has_value(), homing ? "" : homing.error());
        require(homing->outcome == ngc::HomingOutcome::Completed,
                "MachineSession should service homing through its backend runtime");
        require(session.homingObservation().has_value(),
                "MachineSession should retain its latest homing observation");
        require(session.coordinator().activity() == ngc::MachineActivity::Idle,
                "session-owned homing completion should release motion ownership");
        require(session.powerOff(), "idle jogging session should power off");
    }

    void testMissingHomingSwitchFaultsSessionAndRejectsRetry() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(),
                configuration ? "" : configuration.error());
        NoTriggerSimulationRuntime runtime(*configuration);
        ngc::MachineSession session(
            configuration->unit, ngc::InterpretationMode::Simulation,
            runtime, configuration->trajectory);
        session.configureHoming(
            configuration->axes, configuration->joints,
            configuration->homing);
        require(session.powerOn(),
                "missing-switch homing session should power on");
        require(session.queueHoming(),
                "missing-switch homing should be admitted once");
        const auto dispatched = session.dispatchNextOperation();
        require(dispatched.has_value() && *dispatched
                    && std::holds_alternative<ngc::StartHoming>(**dispatched),
                dispatched
                    ? "missing-switch homing operation was not dispatched"
                    : dispatched.error());

        const auto homing = session.runHoming({});
        require(!homing
                    && homing.error().find("homing backend fault")
                        != std::string::npos,
                "missing homing switch did not report a backend fault");
        require(session.coordinator().powerState()
                    == ngc::MachinePowerState::Faulted
                    && session.coordinator().activity()
                        == ngc::MachineActivity::Faulted,
                "missing homing switch did not latch the session fault");
        const auto observation = session.homingObservation();
        require(observation
                    && observation->backendState == ngc::BackendState::Faulted
                    && observation->backendFaultCode
                        == ngc::REQUIRED_JOINT_TRIGGER_NOT_REACHED_FAULT,
                "missing homing switch did not retain its backend fault observation");
        require(!session.queueHoming(),
                "faulted homing session admitted a retry");
    }

    void testToolTableLoadsFinalLineWithoutNewline() {
        const auto path = std::filesystem::temp_directory_path() / "ngc-tool-table-no-newline.txt";
        {
            std::ofstream file(path, std::ios::binary | std::ios::trunc);
            file << "7 1 2 3 4 5 6 0.25 final comment";
        }

        ngc::ToolTable table;
        const auto loaded = table.load(path);
        std::filesystem::remove(path);
        require(loaded.has_value(), loaded ? "" : loaded.error());
        const auto tool = table.get(7);
        require(tool.has_value(), "final tool-table row should be loaded");
        requireNear(tool->diameter, 0.25, "final tool-table numeric value should not be truncated");
        require(tool->comment == "final comment", "final tool-table comment should not be truncated");
    }

    void testToolTableRejectsDuplicateToolNumbers() {
        const auto path = std::filesystem::temp_directory_path() / "ngc-tool-table-duplicate.txt";
        {
            std::ofstream file(path, std::ios::binary | std::ios::trunc);
            file << "7 1 2 3 4 5 6 0.25 first\n"
                    "7 6 5 4 3 2 1 0.5 duplicate\n";
        }

        ngc::ToolTable table;
        table.set(42, { 42, 1, 2, 3, 4, 5, 6, 0.75, "existing" });
        const auto loaded = table.load(path);
        std::filesystem::remove(path);
        require(!loaded.has_value(), "duplicate tool numbers should fail to load");
        require(loaded.error().find("row:2 duplicate tool number 7") != std::string::npos,
                "duplicate tool error should identify its row and tool number");
        require(table.get(42).has_value(), "a failed tool-table load should preserve the existing table");
        require(!table.get(7).has_value(), "a failed tool-table load should not retain partially parsed rows");
    }

    void testToolTableMigrationCreatesIsolatedStores() {
        const auto root = std::filesystem::temp_directory_path();
        const ngc::ToolTableStorePaths paths {
            .legacy = root / "ngc-legacy-tool-table-test.txt",
            .machine = root / "ngc-machine-tool-table-test.txt",
            .simulation = root / "ngc-simulation-tool-table-test.txt",
        };
        std::filesystem::remove(paths.legacy);
        std::filesystem::remove(paths.machine);
        std::filesystem::remove(paths.simulation);

        auto legacy = fixtureToolTable();
        require(legacy.save(paths.legacy).has_value(),
                "legacy tool-table migration fixture should save");
        require(ngc::migrateLegacyToolTables(paths).has_value(),
                "legacy tool table should seed both isolated stores");

        ngc::ToolTable machine;
        ngc::ToolTable simulation;
        require(machine.load(paths.machine).has_value()
                && simulation.load(paths.simulation).has_value(),
                "both isolated tool tables should load after migration");
        require(machine == legacy && simulation == legacy,
                "legacy migration should preserve complete tool records");

        std::filesystem::remove(paths.simulation);
        require(!ngc::migrateLegacyToolTables(paths),
                "a partial isolated-tool-table migration should be rejected");

        std::filesystem::remove(paths.legacy);
        std::filesystem::remove(paths.machine);
    }

    void testSimulationG10L11PersistsOnlySimulationToolTable() {
        const auto root = std::filesystem::temp_directory_path();
        const ngc::ToolTableStorePaths paths {
            .legacy = root / "ngc-l11-legacy-tool-table-test.txt",
            .machine = root / "ngc-l11-machine-tool-table-test.txt",
            .simulation = root / "ngc-l11-simulation-tool-table-test.txt",
        };
        std::filesystem::remove(paths.legacy);
        std::filesystem::remove(paths.machine);
        std::filesystem::remove(paths.simulation);

        auto initial = fixtureToolTable();
        require(initial.save(paths.legacy).has_value()
                && ngc::migrateLegacyToolTables(paths).has_value(),
                "G10 L11 isolation fixture should create isolated tool tables");

        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        require(worker.setToolTable(authority, initial),
                "idle Simulation should accept its isolated tool table");
        require(worker.setToolTableStorePath(authority, paths.simulation).has_value(),
                "idle Simulation should accept its tool-table store path");
        constexpr std::string_view source =
            "G10 L2 P9 X0.01 Y0.02 Z0.03\n"
            "G53 G0 X0.1 Y0.2 Z0.3\n"
            "G10 L11 P1 X0 Y0 Z0\n";
        require(worker.start(
                    authority, {{std::string(source), "simulation-l11.ngc"}}, initial),
                "Simulation G10 L11 fixture should start");

        auto snapshot = worker.snapshot();
        for (int attempt = 0; attempt < 5000
            && snapshot.status != ngc::SimulationStatus::Completed
            && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Completed,
                snapshot.error.empty() ? "Simulation G10 L11 fixture should complete"
                                       : snapshot.error);
        worker.join();

        ngc::ToolTable machine;
        ngc::ToolTable simulation;
        require(machine.load(paths.machine).has_value()
                && simulation.load(paths.simulation).has_value(),
                "isolated G10 L11 result tables should load");
        requireNear(machine.get(1)->z, initial.get(1)->z,
                    "Simulation G10 L11 must not mutate the Machine tool table");
        requireNear(simulation.get(1)->x, 0.09,
                    "Simulation G10 L11 X calibration should persist");
        requireNear(simulation.get(1)->y, 0.18,
                    "Simulation G10 L11 Y calibration should persist");
        requireNear(simulation.get(1)->z, 0.27,
                    "Simulation G10 L11 Z calibration should persist");
        require(worker.toolTable() == simulation,
                "Simulation should retain its calibrated table across operation epochs");

        std::filesystem::remove(paths.legacy);
        std::filesystem::remove(paths.machine);
        std::filesystem::remove(paths.simulation);
    }

    void testNumericParsingRejectsTrailingGarbage() {
        require(ngc::fromChars("12.5").has_value(), "a complete number should parse");
        require(!ngc::fromChars("12.5xyz").has_value(), "trailing garbage should make a number invalid");
        require(!ngc::fromChars("").has_value(), "an empty number should be invalid");
    }

    void testLexerRejectsIncompleteOperators() {
        for(const std::string_view source : { "!1\n", ".\n" }) {
            ngc::Program program(std::string(source), "invalid-token.ngc");
            require(!program.compile().has_value(), "an incomplete operator should produce a parser error");
        }
    }

    void testFileHelpersHandleEmptyAndFailedIo() {
        const auto directory = std::filesystem::temp_directory_path();
        const auto emptyPath = directory / "ngc-empty-file-test.txt";
        const auto contentPath = directory / "ngc-content-file-test.txt";
        const auto missingPath = directory / "ngc-missing-file-test.txt";
        std::filesystem::remove(missingPath);

        require(ngc::writeFile(emptyPath, {}).has_value(), "writing an empty file should succeed");
        const auto empty = ngc::readFile(emptyPath);
        require(empty && empty->empty(), "reading an empty file should return an empty string");

        require(ngc::writeFile(contentPath, "abc\n123").has_value(), "writing file content should succeed");
        require(ngc::writeFile(contentPath, "replacement").has_value(), "atomically replacing file content should succeed");
        const auto content = ngc::readFile(contentPath);
        require(content && *content == "replacement", "file replacement should publish the complete new content");
        require(!ngc::readFile(missingPath).has_value(), "reading a missing file should fail");

        std::filesystem::remove(emptyPath);
        std::filesystem::remove(contentPath);
    }

    void testFeedMotionRequiresFeedrate() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::MachineRun);
        session.setPrograms({ { "G1 X1\n", "missing-feed.ngc" } });
        session.compile([](const auto &callback) { callback(); });
        require(session.compiled(), "missing-feed regression program should compile");
        const auto event = session.next();
        const auto error = std::get_if<ngc::InterpreterError>(&event);
        require(error != nullptr, "G1 without a modal feedrate should produce an interpreter error");
        require(error->message.find("positive feedrate") != std::string::npos,
                "missing G1 feedrate error should explain the requirement");
    }

    void requireInterpreterError(const std::string_view source, const std::string_view expectedText) {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::MachineRun);
        session.setPrograms({ { std::string(source), "invalid-code.ngc" } });
        session.compile([](const auto &callback) { callback(); });
        require(session.compiled(), "invalid-code regression program should parse before interpretation");
        const auto event = session.next();
        const auto error = std::get_if<ngc::InterpreterError>(&event);
        require(error != nullptr, "invalid or unsupported G-code should produce an interpreter error");
        require(error->message.find(expectedText) != std::string::npos,
                "interpreter error should explain the unsupported operation");
    }

    void testUnsupportedCodesProduceInterpreterErrors() {
        requireInterpreterError("N1 N2 G0 X1\n", "duplicate N");
        requireInterpreterError("G1 G0 F10 X1\n", "same modal group");
        requireInterpreterError("G90 G91 X1\n", "same modal group");
        requireInterpreterError("M3 M5\n", "same modal group");
        requireInterpreterError("G0 X1 X2\n", "duplicate X");
        requireInterpreterError("G1 F[0/0] X1\n", "finite");
        requireInterpreterError("G1 F1 X[1/0]\n", "finite");
        requireInterpreterError("G10 L2 P1 X[0/0]\n", "finite");
        requireInterpreterError("G64 P[1/0]\n", "finite");
        requireInterpreterError("S[1/0] M3\n", "finite");
        requireInterpreterError("S-1\n", "non-negative");
        requireInterpreterError("G99\n", "unsupported G-code G99");
        requireInterpreterError("M99\n", "unsupported M-code M99");
        requireInterpreterError("G59.31\n", "unsupported G-code G59.31");
        requireInterpreterError("M3.5\n", "unsupported M-code M3.5");
        requireInterpreterError("G[1 / 0]\n", "unsupported G-code");
        requireInterpreterError("M[0 / 0]\n", "unsupported M-code");
        requireInterpreterError("G93\n", "unsupported feed mode G93");
        requireInterpreterError("G10 L20 P1 X1\n", "unsupported G10 L20");
        requireInterpreterError("G0 O1\n", "unsupported word O1");
    }

    void testProgramEndAndDeletedBlocks() {
        for (const auto mode : {ngc::InterpretationMode::Simulation, ngc::InterpretationMode::MachineRun}) {
            for (const auto end : {"M2", "M30"}) {
                ngc::InterpreterSession session(UNIT, mode);
                session.machine().toolTable() = fixtureToolTable();
                session.setPrograms({{
                    "sub _tool_change[#tool] { G0 X6\n return 1 }\n"
                    "/T1 M6\n/M0\n/G0 X[1/0]\nS1000 M3\nG0 X1 " + std::string(end) + "\nG0 X2\n",
                    "end.ngc"}, {"G0 X3\n", "later.ngc"}});
                session.compile([](const auto &callback) { callback(); });
                const auto start = session.next();
                const auto motion = session.next();
                const auto stop = session.next();
                require(std::holds_alternative<ngc::SpindleStart>(std::get<ngc::MachineCommand>(start)),
                        "deleted tool change must not execute");
                requireNear(std::get<ngc::MoveLine>(std::get<ngc::MachineCommand>(motion)).to().x, 1.0,
                            "program end must retain motion on its own block");
                require(std::holds_alternative<ngc::SpindleStop>(std::get<ngc::MachineCommand>(stop)),
                        "program end must stop the spindle after motion");
                require(std::holds_alternative<ngc::InterpreterCompleted>(session.next()),
                        "program end must skip all later blocks and sources");
            }
        }
    }

    void testModalSpindleSpeedChanges() {
        const auto commands = run("S1000 M4\nS500\nS0\nS700\nM5\nS900\n");
        require(commands.size() == 5, "only active spindle speed changes should generate commands");
        const auto &update = std::get<ngc::SpindleStart>(commands[1]);
        const auto &restart = std::get<ngc::SpindleStart>(commands[3]);
        require(update.speed() == 500 && update.direction() == ngc::Direction::CCW
                    && restart.speed() == 700 && restart.direction() == ngc::Direction::CCW,
                "S updates should preserve spindle direction across zero");
        require(std::holds_alternative<ngc::SpindleStop>(commands[2])
                    && std::holds_alternative<ngc::SpindleStop>(commands[4]),
                "S0 and M5 must both stop spindle output");
    }

    void testIntegerValuedWordsRejectInvalidValues() {
        requireInterpreterError("T1.5\n", "T must be a finite integer");
        requireInterpreterError("T[1 / 0]\n", "T must be a finite integer");
        requireInterpreterError("T2147483648\n", "T must be a finite integer");
        requireInterpreterError("G43 H1.5\n", "G43 H must be a finite integer");
        requireInterpreterError("G43 H[0 / 0]\n", "G43 H must be a finite integer");
        requireInterpreterError("G43 H2147483648\n", "G43 H must be a finite integer");
        requireInterpreterError("G10 L2 P1.5 X0\n", "G10 has invalid coordinate system");
        requireInterpreterError("G10 L2 P[1 / 0] X0\n", "G10 has invalid coordinate system");
        requireInterpreterError("G10 L2 P2147483648 X0\n", "G10 has invalid coordinate system");
        requireInterpreterError("G10 L11 P1.5 X0\n", "G10 L11 has invalid tool");
        requireInterpreterError("G10 L11 P[0 / 0] X0\n", "G10 L11 has invalid tool");
        requireInterpreterError("G10 L11 P2147483648 X0\n", "G10 L11 has invalid tool");
    }

    void testFailedBlockRollsBackMachineState() {
        ngc::Machine machine(UNIT);
        machine.memory().write(ngc::Var::G54_X, 10.0);

        bool rejected = false;
        try {
            static_cast<void>(execute(machine, "G21 G10 L2 P1 X20 Q1\n"));
        } catch(const std::exception &) {
            rejected = true;
        }
        require(rejected, "a block with an unsupported word should fail");

        requireNear(machine.memory().read(ngc::Var::G54_X), 10.0,
                    "a failed block must not retain partial persistent-offset writes");
        require(machine.state().modeUnits == ngc::GCUnits::G20,
                "a failed block must restore its previous modal state");

        static_cast<void>(execute(machine, "G59.3\n"));
        requireNear(machine.memory().read(ngc::Var::COORDSYS), 9.0,
                    "G59.3 should update the canonical active-coordinate-system parameter");
        rejected = false;
        try {
            static_cast<void>(execute(machine, "G54 G93\n"));
        } catch(const std::exception &) {
            rejected = true;
        }
        require(rejected, "a coordinate-system block with an unsupported feed mode should fail");
        requireNear(machine.memory().read(ngc::Var::COORDSYS), 9.0,
                    "a failed block must roll back its #5220 coordinate-system write");
        require(machine.state().modeCoordSys == ngc::GCCoord::G59_3,
                "a failed block must restore its previous coordinate-system mode");
    }

    void testMachineCheckpointRestoresCanonicalState() {
        ngc::Machine source(UNIT);
        ngc::ToolTable tools;
        tools.set(1, {1, 1.5, 0, 2.5, 0, 0, 0, 0.25, "Checkpoint tool"});
        source.toolTable() = tools;
        source.prepareToolChange(1);
        static_cast<void>(execute(
            source,
            "G10 L2 P2 X4\nG55\nG43 H1\nG91\nF12\nS1000 M3\nG0 X2\n"));

        const auto checkpoint = source.checkpoint();
        require(checkpoint.physicalToolNumber == 1
                    && checkpoint.state.modeCoordSys == ngc::GCCoord::G55
                    && checkpoint.state.modeDistance == ngc::GCDist::G91
                    && checkpoint.state.modeSpindle == ngc::MCSpindle::M3,
                "machine checkpoint should capture physical tool and modal continuity");

        ngc::Machine restored(UNIT);
        const auto valid = restored.validateCheckpoint(checkpoint);
        require(valid.has_value(), valid ? "" : valid.error());
        const auto restoredCheckpoint = restored.restoreCheckpoint(checkpoint);
        require(restoredCheckpoint.has_value(),
                restoredCheckpoint ? "" : restoredCheckpoint.error());
        require(restored.toolTable() == tools && restored.toolGeometry().number == 1,
                "machine checkpoint should restore the complete live tool table and physical tool");
        requireNear(restored.toolOffset().x, 1.5,
                    "machine checkpoint should restore the exact applied tool offset");
        requireNear(restored.memory().read(ngc::Var::G55_X), 4.0,
                    "machine checkpoint should restore persistent WCS memory");
        require(restored.state().modeCoordSys == ngc::GCCoord::G55
                    && restored.state().modeDistance == ngc::GCDist::G91
                    && restored.state().F == 12.0
                    && restored.state().S == 1000.0,
                "machine checkpoint should restore modal feed and spindle state");

        const auto continuation = execute(restored, "G0 X1\n");
        const auto *move = continuation.empty()
            ? nullptr : std::get_if<ngc::MoveLine>(&continuation.back());
        require(move != nullptr, "restored modal checkpoint should execute a continuation move");
        requireNear(move->from().x, checkpoint.position.x,
                    "checkpoint continuation should begin at the captured machine position");
        requireNear(move->to().x, checkpoint.position.x + 1.0,
                    "checkpoint continuation should retain incremental distance mode");

        auto incomplete = checkpoint;
        incomplete.persistentParameters.pop_back();
        require(!restored.validateCheckpoint(incomplete),
                "checkpoint validation should reject an incomplete persistent parameter bank");

        auto invalidSelectedTool = checkpoint;
        invalidSelectedTool.state.T = 1.5;
        require(!restored.validateCheckpoint(invalidSelectedTool),
                "checkpoint validation should reject a fractional selected tool");
    }

    void testInterpreterCancellationInterruptsEvaluation() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::Preview);
        session.setPrograms({ { "while 1 {}\n", "cancellation.ngc" } });
        session.compile([](const auto &callback) { callback(); });
        require(session.compiled(), "cancellation regression program should compile");
        session.begin();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        session.requestStop();
        session.stop();
    }

    void testPresentationTrackerActivatesMarkersInExecutionOrder() {
        ngc::PresentationTracker tracker;
        ngc::TrajectoryCommandPresentation initial;
        initial.tool.number = 1;
        initial.workCoordinateSystem = ngc::WorkCoordinateSystem {"G54", {}};
        tracker.reset(initial);

        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = 7;
        chunk.id = 9;
        ngc::AxisPolynomialSpan span;
        span.id = 11;
        span.duration = 2.0;
        span.inverseDuration = 0.5;
        span.inverseDurationSquared = 0.25;
        span.inverseDurationCubed = 0.125;
        span.coefficients[0] =
            ngc::position_t {4.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        require(chunk.normalMotion.push(span),
                "presentation tracker fixture should retain its diagnostic span");

        auto spindlePresentation = initial;
        spindlePresentation.tool.number = 2;
        spindlePresentation.workCoordinateSystem = ngc::WorkCoordinateSystem {"G55", {}};
        spindlePresentation.modalGCodes = {"G1", "G55"};
        tracker.observeCommand(
            ngc::MachineCommand {ngc::SpindleStart {ngc::Direction::CCW, 1200.0}},
            ngc::ExecutionItem {chunk}, spindlePresentation, 101);

        auto stoppedPresentation = spindlePresentation;
        stoppedPresentation.tool.number = 3;
        stoppedPresentation.workCoordinateSystem = ngc::WorkCoordinateSystem {"G56", {}};
        tracker.observeCommand(
            ngc::MachineCommand {ngc::SpindleStop {}}, ngc::ExecutionItem {chunk},
            stoppedPresentation, 102);
        const auto diagnostic = tracker.executionSpanDiagnostic(chunk.epoch, span.id);
        require(diagnostic && diagnostic->chunk == chunk.id
                    && diagnostic->ordinal == 0 && !diagnostic->stopTail,
                "presentation tracking should retain packet/span diagnostic ownership");
        requireNear(diagnostic->distance, 4.0,
                    "presentation span diagnostics should retain executed distance");

        tracker.observeChunkAccepted({chunk.epoch, chunk.id});
        require(tracker.snapshot().activePresentation.tool.number == 1,
                "a packet with markers must not activate its final presentation at acceptance");

        tracker.observeMarkerReached({
            .epoch = chunk.epoch,
            .chunk = chunk.id,
            .marker = 101,
            .span = 1,
            .parameter = 0.25,
        });
        require(tracker.snapshot().activePresentation.tool.number == 2,
                "the first marker should activate only its owning presentation");
        require(tracker.snapshot().spindleRunning,
                "the first marker should activate its spindle command");
        requireNear(tracker.snapshot().spindleSpeed, 1200.0,
                    "the first marker should retain spindle speed");
        require(tracker.snapshot().spindleDirection == ngc::Direction::CCW,
                "the first marker should retain spindle direction");

        tracker.observeMarkerReached({
            .epoch = chunk.epoch,
            .chunk = chunk.id,
            .marker = 102,
            .span = 1,
            .parameter = 0.75,
        });
        require(tracker.snapshot().activePresentation.tool.number == 3,
                "the second marker should activate its owning presentation");
        require(!tracker.snapshot().spindleRunning
                    && tracker.snapshot().spindleSpeed == 0.0,
                "the second marker should activate its spindle stop");
        require(tracker.snapshot().usedWorkCoordinateSystems.size() == 3,
                "marker activation should retain chronological WCS presentation history");
    }

    void testPresentationTrackerDefersBlockCompletionAndResetsState() {
        ngc::PresentationTracker tracker;
        tracker.reset();

        const ngc::BlockExecution outer {
            .id = 41,
            .text = "M6",
            .source = "presentation.ngc",
            .line = 4,
        };
        const ngc::BlockExecution nested {
            .id = 42,
            .text = "G10 L11 P2 Z0",
            .source = "tool_change.ngc",
            .line = 12,
        };
        tracker.observeOrderedLifecycle({outer, ngc::BlockLifecyclePhase::Entered}, 0);
        tracker.observeOrderedLifecycle({nested, ngc::BlockLifecyclePhase::Entered}, 0);
        tracker.observeOrderedLifecycle({nested, ngc::BlockLifecyclePhase::Completed}, 2);
        tracker.observeOrderedLifecycle({outer, ngc::BlockLifecyclePhase::Completed}, 2);

        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = 3;
        chunk.id = 5;
        ngc::TrajectoryCommandPresentation presentation;
        presentation.tool = ngc::ToolGeometry {
            2, ngc::position_t {0.0, 0.0, 1.75, 0.0, 0.0, 0.0}, 0.25,
        };
        presentation.activeToolOffset =
            ngc::position_t {0.0, 0.0, 1.5, 0.0, 0.0, 0.0};
        presentation.workCoordinateSystem = ngc::WorkCoordinateSystem {
            "G55", ngc::position_t {2.0, 0.0, 0.0, 0.0, 0.0, 0.0},
        };
        presentation.modalGCodes = {"G1", "G43", "G55"};
        presentation.activeBlocks = {outer, nested};
        tracker.observeCommand(
            ngc::MachineCommand {ngc::SpindleStop {}}, ngc::ExecutionItem {chunk},
            presentation, 0);

        require(tracker.snapshot().completedBlocks.empty(),
                "completed blocks must wait for their last logical command");
        tracker.observeChunkAccepted({chunk.epoch, chunk.id});
        require(tracker.snapshot().activePresentation.activeBlocks.size() == 2,
                "packet acceptance should activate nested block ownership");
        tracker.observeSelected({.completed = 1});
        require(tracker.snapshot().completedBlocks.empty(), "activation and earlier completion must leave nested blocks pending");
        tracker.observeSelected({.completed = 2});
        require(tracker.snapshot().completedBlocks.size() == 2,
                "logical completion should publish both deferred block completions");
        require(tracker.snapshot().completedBlocks[0].id == nested.id
                    && tracker.snapshot().completedBlocks[1].id == outer.id,
                "nested block completion order must remain chronological");
        require(tracker.snapshot().completedLineFlags.at("presentation.ngc")[4] == 1
                    && tracker.snapshot().completedLineFlags.at("tool_change.ngc")[12] == 1,
                "logical completion should publish compact completed-line flags");
        requireNear(tracker.toolOffsetForChunk(chunk.epoch, chunk.id)->z, 1.75,
                    "chunk diagnostics should retain their owning tool geometry");

        tracker.finishOrderedProgram();
        tracker.observeOrderedLifecycle({outer, ngc::BlockLifecyclePhase::Completed}, 1);
        require(!tracker.orderedCommandsComplete(), "preserved presentation must not carry completion credit into MDI");
        tracker.finishOrderedProgram();
        tracker.observeSelected({.completed = 1});
        require(tracker.orderedCommandsComplete() && tracker.snapshot().completedBlocks.size() == 2,
                "abandonment must discard pending closures and retain earned history");

        ngc::TrajectoryCommandPresentation resetPresentation;
        resetPresentation.tool.number = 7;
        tracker.reset(resetPresentation);
        require(tracker.snapshot().activePresentation.tool.number == 7,
                "presentation reset should install the new session presentation");
        require(tracker.snapshot().completedBlocks.empty()
                    && tracker.snapshot().completedLineFlags.empty()
                    && tracker.snapshot().usedWorkCoordinateSystems.empty(),
                "presentation reset should remove prior-run lifecycle history");
        require(!tracker.snapshot().spindleRunning
                    && !tracker.toolOffsetForChunk(chunk.epoch, chunk.id),
                "presentation reset should remove prior-run command associations");
    }

    void testMachineSessionManagerStartsSimulationPlayback() {
        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        ngc::ToolTable tools;
        tools.set(1, { 1, 0, 0, 2, 0, 0, 0, 0.5, "simulation tool" });
        require(worker.start(authority, { {
                    "sub _tool_change[#tool] { return 1 }\n"
                    "T1 M6\n"
                    "G1 F60 X1\n",
                    "simulation-worker.ngc"
                }}, tools),
                "simulation worker should accept a program");

        auto snapshot = worker.snapshot();
        require(snapshot.status == ngc::SimulationStatus::Running,
                "simulation worker should publish its running state synchronously from start");
        bool observedMovingTool = false;
        for(int attempt = 0; attempt < 5000; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
            const auto toolPose = ngc::simulationToolPose(snapshot);
            if(toolPose.geometry.number == 1 && snapshot.hasActiveMotion
               && snapshot.machinePosition.x > 1e-6 && snapshot.machinePosition.x < 1.0 - 1e-6) {
                requireNear(toolPose.spindlePosition.x, snapshot.machinePosition.x,
                            "loaded tool spindle pose should follow each backend position snapshot");
                requireNear(toolPose.tipPosition.x, snapshot.machinePosition.x,
                            "loaded tool tip position should follow each backend position snapshot");
                observedMovingTool = true;
                break;
            }
        }
        const auto toolPose = ngc::simulationToolPose(snapshot);
        const auto toolMessage = std::format("simulation worker did not publish tool 1: status {} tool {} error '{}'",
                                             static_cast<int>(snapshot.status), toolPose.geometry.number,
                                             snapshot.error);
        require(toolPose.geometry.number == 1, toolMessage);
        require(observedMovingTool,
                "simulation worker should publish a loaded tool pose during motion");
        requireNear(toolPose.tipPosition.z, toolPose.spindlePosition.z - 2.0,
                    "simulation worker should publish the physical cutter position");
        worker.join();
    }

    void testSimulationPresentationFollowsNestedToolChangeExecution() {
        constexpr std::string_view TOOL_CHANGE = R"NGC(
sub _tool_change[#tool_number] {
    G90 G64 P0.0001
    G55 G1 F60 X0.2
    G56 G1 X0.4
    return 1
}
)NGC";
        constexpr std::string_view MAIN = R"NGC(
G54 F60
T1 M6
G57 G1 X0.6
)NGC";

        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        ngc::ToolTable tools;
        tools.set(1, {
            .number = 1,
            .x = 0,
            .y = 0,
            .z = 0.5,
            .a = 0,
            .b = 0,
            .c = 0,
            .diameter = 0.25,
            .comment = "marker presentation tool",
        });
        require(worker.start(authority, {
                    {std::string(TOOL_CHANGE), "presentation-tool-change.ngc"},
                    {std::string(MAIN), "presentation-main.ngc"},
                }, tools),
                "nested tool-change presentation simulation should start");

        auto snapshot = worker.snapshot();
        auto sawG55Motion = false;
        auto sawG56Motion = false;
        auto sawFinalG57Motion = false;
        auto sawNestedOwnership = false;
        auto priorMaximumX = 0.0;
        for (auto attempt = 0; attempt < 5000
             && snapshot.status != ngc::SimulationStatus::Completed
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
            priorMaximumX = std::max(priorMaximumX, snapshot.machinePosition.x);
            if (!snapshot.hasActiveMotion
                || !snapshot.activePresentation.workCoordinateSystem) {
                continue;
            }

            const auto &presentation = snapshot.activePresentation;
            const auto &workCoordinateSystem =
                presentation.workCoordinateSystem->name;
            require(presentation.tool.number == 1,
                    "tool-change motion presentation should expose the prepared tool");
            if (snapshot.machinePosition.x > 0.02
                && snapshot.machinePosition.x < 0.18) {
                require(workCoordinateSystem == "G55",
                        "interpreter lookahead must not expose G56 or G57 "
                        "during the G55 tool-change move");
                sawG55Motion = true;
                sawNestedOwnership = sawNestedOwnership
                    || (std::ranges::any_of(
                            presentation.activeBlocks, [](const auto &block) {
                                return block.source
                                        == "presentation-main.ngc"
                                    && block.text == "T1 M6";
                            })
                        && std::ranges::any_of(
                            presentation.activeBlocks, [](const auto &block) {
                                return block.source
                                        == "presentation-tool-change.ngc"
                                    && block.text == "G55 G1 F60 X0.2";
                            }));
            } else if (snapshot.machinePosition.x > 0.22
                       && snapshot.machinePosition.x < 0.38) {
                require(workCoordinateSystem == "G56",
                        "G56 presentation should activate only with its "
                        "owning tool-change move");
                sawG56Motion = true;
            } else if (snapshot.machinePosition.x > 0.42
                       && snapshot.machinePosition.x < 0.58) {
                require(workCoordinateSystem == "G57",
                        "the main program's final WCS should activate only "
                        "with its owning move");
                sawFinalG57Motion = true;
            }
        }

        require(snapshot.status == ngc::SimulationStatus::Completed,
                std::format(
                    "nested tool-change presentation simulation did not "
                    "complete: status={} maximum_x={} error='{}'",
                    static_cast<int>(snapshot.status), priorMaximumX,
                    snapshot.error));
        require(snapshot.trajectoryPlanning.planChunks >= 3,
                "nested and final WCS motion should cross multiple prepared "
                "execution chunks");
        require(sawG55Motion && sawG56Motion && sawFinalG57Motion,
                "timed presentation should expose every nested and final WCS "
                "while its owning prepared motion executes");
        require(sawNestedOwnership,
                "nested tool-change presentation should retain both the M6 "
                "caller and active subroutine block");
        require(snapshot.activePresentation.tool.number == 1
                    && snapshot.activePresentation.workCoordinateSystem
                    && snapshot.activePresentation.workCoordinateSystem->name
                        == "G57",
                "completed presentation should retain the executed tool and "
                "final work-coordinate system");
        worker.join();
    }

    void testSimulationToolPoseFollowsMotionAfterCalibratingToolChange() {
        auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(),
                configuration ? "" : configuration.error());
        constexpr std::string_view CALIBRATING_TOOL_CHANGE = R"NGC(
sub _tool_change[#tool_number] {
    G90 G20 G49
    G53 G0 Z#5163
    M0
    G10 L2 P9 X-12 Y3 Z-6
    G59.3
    G0 X0 Y0
    G0 Z4
    G38.3 F50 Z0
    if #5070 == 0 { return 0 }
    G91 G0 Z0.25
    G90 G38.3 F10 Z0
    if #5070 == 0 { return 0 }
    G10 L11 P#tool_number Z0
    G53 G0 Z#5163
    return 1
}
)NGC";

        constexpr std::string_view MAIN = R"NGC(
G10 L2 P1 X-2 Y3 Z-5
G90 G20 G53 G0 Z0
T2 M6
G54 G0 X1 Y1
G43 H2 Z1.7
G1 F60 X2
)NGC";

        ngc::MachineSessionManager worker(*configuration);
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        ngc::ToolTable tools;
        tools.set(2, {
            .number = 2,
            .x = 0,
            .y = 0,
            .z = 2,
            .a = 0,
            .b = 0,
            .c = 0,
            .diameter = 0.25,
            .comment = "calibrated presentation tool",
        });
        worker.setTickMultiplier(10);
        require(worker.start(authority, {
                    {std::string(CALIBRATING_TOOL_CHANGE), "fixture/tool_change.ngc"},
                    {std::string(MAIN), "post-tool-change-motion.ngc"},
                }, tools),
                "calibrating tool-change presentation simulation should start");

        auto snapshot = worker.snapshot();
        for (int attempt = 0; attempt < 10000
             && snapshot.status != ngc::SimulationStatus::Paused
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Paused,
                snapshot.error.empty() ? "tool change should pause for the operator"
                                       : snapshot.error);
        require(worker.resume(authority), "tool-change Resume should release M0");

        std::jthread competingSnapshotReader([&](const std::stop_token stop) {
            while (!stop.stop_requested()) {
                (void)worker.snapshot();
            }
        });
        auto sawPostChangeMotion = false;
        for (int attempt = 0; attempt < 30000
             && snapshot.status != ngc::SimulationStatus::Completed
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
            const auto toolPose = ngc::simulationToolPose(snapshot);
            if (snapshot.hasActiveMotion && toolPose.geometry.number == 2
                && snapshot.machinePosition.x > -0.95
                && snapshot.machinePosition.x < -0.05) {
                requireNear(toolPose.spindlePosition.x, snapshot.machinePosition.x,
                            "tool cone spindle should follow post-change backend motion");
                requireNear(toolPose.tipPosition.x, snapshot.machinePosition.x,
                            "tool cone tip should follow post-change backend motion");
                require(toolPose.tipPosition.z < toolPose.spindlePosition.z,
                        "calibrated tool cone should retain nondegenerate geometry");
                sawPostChangeMotion = true;
            }
            if (sawPostChangeMotion) {
                break;
            }
        }
        competingSnapshotReader.request_stop();
        competingSnapshotReader.join();
        require(sawPostChangeMotion,
                std::format("tool cone did not follow post-change motion: status={} "
                            "tool={} xyz=[{:.9g},{:.9g},{:.9g}] error='{}'",
                    static_cast<int>(snapshot.status),
                    ngc::simulationToolPose(snapshot).geometry.number,
                    snapshot.machinePosition.x, snapshot.machinePosition.y,
                    snapshot.machinePosition.z, snapshot.error));
        worker.join();
    }

    void testAdaptivePocketsStartsSimulation() {
        auto main=boundedPreviewFixture(24,true);
        main="T2 M6\n"+main;
        auto tools=fixtureToolTable();

        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        worker.setTickMultiplier(1000);
        require(worker.start(
                    authority, fixturePrograms(std::move(main),"fixture/exact-stop.ngc"),tools),
                "adaptive-pockets simulation should start");

        auto snapshot = worker.snapshot();
        for(int attempt=0;attempt<30000
            &&snapshot.status!=ngc::SimulationStatus::Completed
            &&snapshot.status!=ngc::SimulationStatus::Error;++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        const auto message = std::format("adaptive-pockets G61 simulation did not complete: status {} error '{}'",
                                         static_cast<int>(snapshot.status), snapshot.error);
        require(snapshot.status==ngc::SimulationStatus::Completed,message);
        require(ngc::simulationToolPose(snapshot).geometry.number==2,
                "completed adaptive-pockets G61 simulation should activate tool 2");
        require(snapshot.programElapsedSeconds>0.0,
                "completed adaptive-pockets G61 simulation should advance program time");
        worker.join();
    }

    void testTimedSimulationRefillsMultiPacketContinuousBatch() {
        // Keep each line longer than 6P: this fixture exercises packet refill,
        // not the deliberately unsplittable all-short cluster path.
        std::string source="G64 P0.0001\n";
        constexpr int COMMANDS=800;
        for(int command=1;command<=COMMANDS;++command)
            source+=std::format("G1 F60 X{:.6f}\n",static_cast<double>(command)*0.01);
        source+="G0 X9\n";

        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        worker.setTickMultiplier(100);
        ngc::ToolTable tools;
        require(worker.start(authority, {{source,"multi-packet-refill.ngc"}},tools),
                "multi-packet refill simulation should start");
        auto snapshot=worker.snapshot();
        for(int attempt=0;attempt<10000&&snapshot.status!=ngc::SimulationStatus::Completed
            &&snapshot.status!=ngc::SimulationStatus::Error;++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot=worker.snapshot();
        }
        require(snapshot.status==ngc::SimulationStatus::Completed,std::format(
            "timed simulation should refill and terminal-compile a continuous batch before its rapid: "
            "status={} backend={} fault={} error='{}'",
            static_cast<int>(snapshot.status),
            static_cast<int>(snapshot.trajectoryBackendState),
            snapshot.trajectoryBackendFaultCode, snapshot.error));
        requireNear(snapshot.machinePosition.x,9.0,
                    "motion after the ended rolling G64 chain should execute");
        require(snapshot.trajectoryPlanning.planChunks>8
                    &&snapshot.trajectoryPlanning.maximumWindowCommands<COMMANDS
                    &&snapshot.trajectoryPlanning.continuousHorizons>=2
                    &&snapshot.trajectoryPlanning.rollingBoundaryCandidates>0,
                std::format("prepared G64 streaming should publish bounded proved horizons: "
                            "chunks={} maximum commands={} horizons={} rolling candidates={}",
                            snapshot.trajectoryPlanning.planChunks,
                            snapshot.trajectoryPlanning.maximumWindowCommands,
                            snapshot.trajectoryPlanning.continuousHorizons,
                            snapshot.trajectoryPlanning.rollingBoundaryCandidates));
        const auto averageHorizonSeconds=
            snapshot.trajectoryPlanning.totalContinuousHorizonSeconds
                /static_cast<double>(snapshot.trajectoryPlanning.continuousHorizons);
        require(snapshot.trajectoryPlanning.minimumContinuousHorizonSeconds>0.0
                    &&snapshot.trajectoryPlanning.minimumContinuousHorizonSeconds
                        <=averageHorizonSeconds
                    &&averageHorizonSeconds
                        <=snapshot.trajectoryPlanning.maximumContinuousHorizonSeconds,
                "continuous planning diagnostics should retain ordered best, average, and worst window times");
        require(std::ranges::none_of(snapshot.statusMessages,[](const auto &entry) {
            return entry.kind==ngc::InterpreterStatusKind::Error;
        }),"successful multi-packet refill should not publish a GUI error");
        worker.join();
    }

    void testDenseRollingRefill() {
        // The entire nominal path fits inside one accelerated scheduler batch.
        std::string source = "G20 G64 P0.00001\nF180\n";
        for (int command = 1; command <= 2100; ++command) {
            source += std::format("G1 X{:.5f}\n", command * 0.0001);
        }
        source += "M30\n";

        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "dense rolling simulation should power on");
        worker.setTickMultiplier(50);
        require(worker.setContinuousPlanningEffort({.boundaryAccelerationMode = ngc::ContinuousBoundaryAccelerationMode::Spatial}),
                "dense rolling simulation should use Spatial");
        require(worker.start(authority, {{source, "dense-refill.ngc"}}, ngc::ToolTable{}), "dense rolling simulation should start");

        auto snapshot = worker.snapshot();
        for (int attempt = 0; attempt < 10000 && snapshot.status != ngc::SimulationStatus::Completed
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Completed,
                std::format("dense rolling motion must refill through the last window: {}", snapshot.error));
        require(snapshot.trajectoryPlanning.continuousHorizons > 2 && snapshot.trajectoryPlanning.maximumWindowCommands < 2100,
                "dense geometry must publish incrementally even below the nominal geometry duration");
        requireNear(snapshot.machinePosition.x, 0.21, "dense motion must reach its final position");
        worker.join();
    }

    void testTimedSimulationPublishesSnapshotsDuringPlanning() {
        std::string source="G0 X100\nG64 P0.001\n";
        constexpr int COMMANDS=800;
        for(int command=1;command<=COMMANDS;++command)
            source+=std::format("G1 F60 X{:.6f}\n",100.0+static_cast<double>(command)*0.001);
        // Keep the planner occupied even when the first solve finishes
        // before the rapid has accelerated past the observation point.
        std::atomic<bool> planning{}, observed{};
        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        require(worker.setContinuousDiagnosticCallback([&](const auto &, auto) {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            planning = true;
            while (!observed && std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            planning = false;
        }), "install planning snapshot barrier");
        ngc::ToolTable tools;
        require(worker.start(authority, {{source, "planning-snapshot-progress.ngc"}}, tools),
                "planning snapshot progress simulation should start");
        auto snapshot = worker.snapshot();
        auto maximumSnapshotSeconds = 0.0;
        auto sawMotionDuringPlanning = false;
        double previous = 0;
        for (int attempt = 0; attempt < 5000 && snapshot.status != ngc::SimulationStatus::Error
                && snapshot.trajectoryPlanning.continuousHorizons == 0; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            const auto snapshotStarted = std::chrono::steady_clock::now();
            snapshot = worker.snapshot();
            maximumSnapshotSeconds = std::max(maximumSnapshotSeconds,
                std::chrono::duration<double>(std::chrono::steady_clock::now() - snapshotStarted).count());
            if (planning && snapshot.hasActiveMotion && snapshot.machinePosition.x > 0.01) {
                if (previous > 0 && snapshot.machinePosition.x > previous) {
                    sawMotionDuringPlanning = true;
                    observed = true;
                }
                previous = snapshot.machinePosition.x;
            }
        }
        observed = true;
        worker.stop(authority);
        worker.join();
        require(snapshot.status!=ngc::SimulationStatus::Error,snapshot.error);
        require(snapshot.trajectoryPlanning.continuousHorizons>0,
                "dense continuous planning should finish within the snapshot regression timeout");
        require(sawMotionDuringPlanning,
                "timed simulation should publish moving tool snapshots while continuous planning runs");
        require(maximumSnapshotSeconds<0.25,std::format(
            "GUI-facing simulation snapshots blocked for {:.6f} seconds during planning",
            maximumSnapshotSeconds));
    }

    void testImmediatePreviewBuildsGeometryWithoutTrajectoryExecution() {
        std::string source="G64 P0.001\n";
        constexpr int COMMANDS=800;
        for(int command=1;command<=COMMANDS;++command)
            source+=std::format("G1 F60 X{:.6f}\n",static_cast<double>(command)*0.001);

        // This is deliberately larger than the former G-code and RT packet
        // boundaries. Geometry preview must not depend on either one.
        Worker worker(UNIT);
        require(worker.compile({{source,"preview-multi-packet-refill.ngc"}}),
                "multi-packet immediate preview should start compilation");
        for(int attempt=0;attempt<3000&&!worker.compiled();++attempt)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        require(worker.compiled(),"multi-packet immediate preview should compile");
        const auto initialRevision=worker.lock([&] { return worker.preparedPreview().revision; });
        require(worker.execute(),"multi-packet immediate preview should start execution");
        bool finished=false;
        for(int attempt=0;attempt<10000;++attempt) {
            const auto revision=worker.lock([&] { return worker.preparedPreview().revision; });
            if(revision>initialRevision&&!worker.busy()) {
                finished=true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(finished,"multi-packet immediate preview should finish");
        const auto messages=worker.statusMessages();
        const auto error=std::ranges::find_if(messages,[](const auto &message) {
            return message.kind==ngc::InterpreterStatusKind::Error;
        });
        require(error==messages.end(),error==messages.end()?"":
                "multi-packet immediate preview failed: "+error->text);
        require(worker.lock([&] {
            const auto &scene=worker.preparedPreview();
            auto commands = std::size_t{};
            auto clusters = std::size_t{};
            auto stations = std::size_t{};
            for (const auto &slice : scene.continuousSlices) {
                for (const auto &record : slice.commands) {
                    if (record.metadata.pathMode != ngc::ExecutablePathMode::Continuous
                        || record.metadata.pathTolerance != 0.001) {
                        return false;
                    }
                    // A shared anchor is referenced in both slices but activated once.
                    if (record.presentationActivation) {
                        ++commands;
                        require(record.id == commands, "short sequence lost command order");
                    }
                }
                for (const auto &piece : slice.pieces) {
                    if (piece.kind == ngc::PreparedPieceKind::ClusterSpline) {
                        ++clusters;
                        require(piece.sourceCommands.size() <= 192, "short reconstruction exceeded its source window");
                        require(piece.splineKnotIntervals.size() < piece.sourceCommands.size(),
                            "straight reconstruction should reduce knot density");
                    }
                    for (const auto &station : piece.activationStations) {
                        if (piece.kind == ngc::PreparedPieceKind::RetainedLineSection && station.command == stations) {
                            // The last retained half still belongs to the last cluster command.
                            continue;
                        }
                        ++stations;
                        require(station.command == stations, "short sequence lost or replayed a station");
                    }
                }
            }
            require(scene.continuousSlices.size() >= 4 && clusters >= 4,
                "uninterrupted short motion should publish multiple cluster splines");

            return commands == COMMANDS && stations == COMMANDS && scene.standaloneCommands.empty();
        }),"geometry-only preview should retain G64/P metadata for display blending");
        const auto preparedRevision=worker.lock([&] {
            require(!worker.preparedPreview().continuousSlices.empty(),
                    "geometry-only preview should publish prepared slices");
            return worker.preparedPreview().revision;
        });
        require(worker.clearPreview(),"Clear Preview should succeed while Preview is idle");
        require(worker.lock([&] {
            return worker.preparedPreview().continuousSlices.empty()
                &&worker.preparedPreview().standaloneCommands.empty()
                &&worker.preparedPreview().revision>preparedRevision;
        }),"Clear Preview should clear both canonical and prepared display geometry");
        worker.join();
    }

    void testGeometryProducerBlendsAcrossMotionModeChanges() {
        Worker worker(UNIT);
        require(worker.compile({{
            "G64 P0.1\nG1 F60 X10\nG2 X20 I5\nG1 X30\n",
            "preview-mixed-motion-g64.ngc"}}),
            "mixed-motion G64 preview should start compilation");
        for(int attempt = 0; attempt < 3000 && !worker.compiled(); ++attempt)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        require(worker.compiled(), "mixed-motion G64 preview should compile");
        const auto initialRevision = worker.lock([&] { return worker.preparedPreview().revision; });
        require(worker.execute(), "mixed-motion G64 preview should start execution");
        auto finished = false;
        for(int attempt = 0; attempt < 3000; ++attempt) {
            const auto revision = worker.lock([&] { return worker.preparedPreview().revision; });
            if(revision > initialRevision && !worker.busy()) {
                finished = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(finished, "mixed-motion G64 preview should finish");
        const auto messages = worker.statusMessages();
        const auto error = std::ranges::find_if(messages, [](const auto &message) {
            return message.kind == ngc::InterpreterStatusKind::Error;
        });
        require(error == messages.end(), error == messages.end() ? ""
            : "mixed-motion G64 preview failed: " + error->text);
        worker.lock([&] {
            const auto &slices = worker.preparedPreview().continuousSlices;
            require(!slices.empty(), "mixed-motion G64 preview should publish continuous geometry");
            auto junctionBlends = std::size_t{0};
            for(const auto &slice : slices) {
                for(const auto &piece : slice.pieces) {
                    if(piece.kind != ngc::PreparedPieceKind::JunctionBlend) continue;
                    ++junctionBlends;
                    require(piece.sourceCommands.size() == 2,
                            "each preview junction blend should identify both source entities");
                    require(std::ranges::all_of(piece.sourceCommands, [&](const auto id) {
                        return std::ranges::any_of(slice.commands,
                            [id](const auto &record) { return record.id == id; });
                    }), "a preview slice should retain command presentation for every blend source entity");
                }
            }
            require(junctionBlends == 2,
                    "G1-to-G2 and G2-to-G1 must both produce junction blends");
        });
        worker.join();
    }

    void testGeometryProducerPreparesExactStopPreviewSlices() {
        Worker worker(UNIT);
        require(worker.compile({{
            "G0 X1\nG61\nG1 F60 X2\nG2 X3 I0.5\nG61.1\nG1 X4\n",
            "preview-standalone-motion.ngc"}}),
            "standalone-motion preview should start compilation");
        for(int attempt=0;attempt<3000&&!worker.compiled();++attempt)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        require(worker.compiled(),"standalone-motion preview should compile");
        const auto initialRevision=worker.lock([&] {
            return worker.preparedPreview().revision;
        });
        require(worker.execute(),"standalone-motion preview should start execution");
        for(int attempt=0;attempt<3000;++attempt) {
            if(worker.lock([&] {
                    return worker.preparedPreview().revision>initialRevision;
                })&&!worker.busy()) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(!worker.busy(),"standalone-motion preview should finish");
        worker.lock([&] {
            const auto &scene=worker.preparedPreview();
            require(scene.standaloneCommands.empty(),
                    "rapid and exact-stop source entities must not use standalone command messages");
            require(!scene.continuousSlices.empty(),
                    "the exact-stop source sequence should publish prepared geometry slices");
            const auto &slice=scene.continuousSlices.front();
            require(scene.geometryEnds.size()==1
                    &&scene.geometryEnds.front().chain==slice.chain
                    &&scene.geometryEnds.front().sequence
                        >scene.continuousSlices.back().sequence,
                    std::format("the exact-stop slice sequence should finish with its ordered end "
                        "message: slices={} ends={} first_chain={} end_chain={} last_slice_sequence={} "
                        "end_sequence={}",scene.continuousSlices.size(),scene.geometryEnds.size(),
                        slice.chain,scene.geometryEnds.empty()?0:scene.geometryEnds.front().chain,
                        scene.continuousSlices.back().sequence,
                        scene.geometryEnds.empty()?0:scene.geometryEnds.front().sequence));
            std::vector<const ngc::PreparedPathPiece *> pieces;
            auto commandCount=std::size_t{};
            for(const auto &preparedSlice:scene.continuousSlices) {
                commandCount+=preparedSlice.commands.size();
                require(std::ranges::all_of(preparedSlice.commands,[](const auto &record) {
                    return record.metadata.pathMode==ngc::ExecutablePathMode::ExactStop;
                }),"G61/G61.1 slice commands should retain exact-stop timing metadata");
                for(const auto &piece:preparedSlice.pieces) pieces.push_back(&piece);
            }
            require(commandCount==4&&pieces.size()==4,
                    "the exact-stop slice should retain one prepared piece per source entity");
            require(std::ranges::none_of(pieces,[](const auto *piece) {
                return piece->kind==ngc::PreparedPieceKind::JunctionBlend
                    ||piece->kind==ngc::PreparedPieceKind::ClusterSpline;
            }),"exact-stop preparation must preserve complete source entities without blends");
            require(std::holds_alternative<ngc::PreparedLineCurve>(
                        pieces[0]->curve->value),
                    "rapid preview should use a producer-prepared line");
            require(std::holds_alternative<ngc::PreparedLineCurve>(
                        pieces[1]->curve->value),
                    "G61 line preview should use a producer-prepared line");
            require(std::holds_alternative<ngc::PreparedArcCurve>(
                        pieces[2]->curve->value),
                    "G61 arc preview should use the shared producer-prepared arc");
            require(std::holds_alternative<ngc::PreparedLineCurve>(
                        pieces[3]->curve->value),
                    "G61.1 line preview should use a producer-prepared line");
        });
        worker.join();
    }

    void testModalG64RapidsRemainExactPreparedMotion() {
        constexpr auto source="G64 P0.005\nG0 X1\nZ1.7\nG1 F60 X2\n";
        ngc::ToolTable tools;

        Worker preview(UNIT);
        require(preview.compile({{source,"g64-rapid.ngc"}}),
                "G64 rapid preview should compile");
        for(int attempt=0;attempt<3000&&!preview.compiled();++attempt)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        require(preview.compiled(),"G64 rapid preview compilation should finish");
        const auto initialRevision=preview.lock([&] {
            return preview.preparedPreview().revision;
        });
        require(preview.execute(),"G64 rapid preview should execute");
        auto previewFinished=false;
        for(int attempt=0;attempt<3000;++attempt) {
            if(preview.lock([&] {
                    return preview.preparedPreview().revision>initialRevision;
                })&&!preview.busy()) {
                previewFinished=true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(previewFinished,"G64 rapid preview should finish");
        preview.lock([&] {
            auto exactCommands=std::size_t{};
            auto continuousCommands=std::size_t{};
            for(const auto &slice:preview.preparedPreview().continuousSlices)
                for(const auto &record:slice.commands) {
                    if(record.metadata.pathMode==ngc::ExecutablePathMode::ExactStop)
                        ++exactCommands;
                    else ++continuousCommands;
                }
            require(exactCommands==2&&continuousCommands==1,std::format(
                "modal G64 should stream its two rapid moves as exact prepared geometry "
                "and its feed move as continuous geometry: exact={} continuous={}",
                exactCommands,continuousCommands));
        });
        preview.join();

        ngc::MachineSessionManager simulation;
        const auto authority = simulation.state().authority;
        require(simulation.powerOn(authority), "Simulation should power on explicitly");
        simulation.setTickMultiplier(1000);
        require(simulation.start(authority, {{source,"g64-rapid.ngc"}},tools),
                "G64 rapid simulation should start");
        auto snapshot=simulation.snapshot();
        for(int attempt=0;attempt<5000
            &&snapshot.status!=ngc::SimulationStatus::Completed
            &&snapshot.status!=ngc::SimulationStatus::Error;++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot=simulation.snapshot();
        }
        require(snapshot.status==ngc::SimulationStatus::Completed,std::format(
            "modal G64 rapid simulation should complete without entering continuous timing: {}",
            snapshot.error));
        requireNear(snapshot.machinePosition.x,2.0,
                    "modal G64 rapid regression should reach the feed endpoint");
        simulation.join();
    }

    void testZeroLengthFeedBetweenPreparedMotionChains() {
        constexpr auto source =
            "G64 P0.001\n"
            "G1 F120 X1\n"
            "G0 X2\n"
            "G1 F120 X2\n"
            "G1 X3\n"
            "M30\n";
        ngc::ToolTable tools;
        ngc::MachineSessionManager simulation;
        const auto authority = simulation.state().authority;
        require(simulation.powerOn(authority), "Simulation should power on explicitly");
        simulation.setTickMultiplier(1000);
        require(simulation.start(
                    authority, {{source, "zero-length-chain-transition.ngc"}}, tools),
                "zero-length chain transition simulation should start");
        auto snapshot = simulation.snapshot();
        for(int attempt = 0; attempt < 10000
            && snapshot.status != ngc::SimulationStatus::Completed
            && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = simulation.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Completed, std::format(
            "zero-length feed between prepared chains should simulate completely: {}",
            snapshot.error));
        requireNear(snapshot.machinePosition.x, 3.0,
                    "motion after a zero-length feed should reach its endpoint");
        simulation.join();
    }

    void testGeometryPreviewResolvesProbeAtCanonicalTarget() {
        ngc::ToolTable tools;
        const ngc::ToolTable::tool_entry_t tool{
            1,0.0,0.0,2.0,0.0,0.0,0.0,0.25,"preview probe tool"};
        tools.set(tool.number,tool);
        Worker worker(UNIT);
        require(worker.setToolTable(tools),"probe preview should accept its tool table");
        require(worker.compile({{
            "G43 H1\nG38.3 F5 Z-1\nG1 Z0\n","geometry-probe.ngc"}}),
            "geometry probe preview should start compilation");
        for(int attempt=0;attempt<3000&&!worker.compiled();++attempt)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        require(worker.compiled(),"geometry probe preview should compile");
        const auto initialRevision=worker.lock([&] { return worker.preparedPreview().revision; });
        require(worker.execute(),"geometry probe preview should start");
        bool finished=false;
        for(int attempt=0;attempt<3000;++attempt) {
            const auto revision=worker.lock([&] { return worker.preparedPreview().revision; });
            if(revision>initialRevision&&!worker.busy()) {
                finished=true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(finished,"geometry probe preview should finish without a backend result");
        const auto messages=worker.statusMessages();
        require(std::ranges::none_of(messages,[](const auto &message) {
            return message.kind==ngc::InterpreterStatusKind::Error;
        }),"canonical-target probe preview should not report an execution error");
        worker.lock([&] {
            const auto &commands=worker.preparedPreview().standaloneCommands;
            require(commands.size()==1,"probe preview should retain the probe as standalone work");
            const auto *probe=std::get_if<ngc::ProbeMove>(&commands[0].command.command);
            require(probe!=nullptr,"probe preview should retain canonical probe geometry");
            require(commands[0].displayGeometry!=nullptr,
                    "geometry producer should prepare probe display geometry");
            ngc::CurveEvaluationWorkspace workspace;
            const auto endpoint=ngc::positionAtDistance(*commands[0].displayGeometry,
                commands[0].displayGeometry->length,workspace)
                -commands[0].command.presentation.activeToolOffset;
            requireNear(endpoint.z,-1.0,
                        "prepared probe preview endpoint should be the commanded tool-tip target");
            require(worker.preparedPreview().continuousSlices.size()==1
                    &&worker.preparedPreview().continuousSlices.front().pieces.size()==1,
                    "motion following a probe should use an exact-stop prepared geometry slice");
        });
        worker.join();
    }

    void testAdaptivePocketsGeometryPreviewAvoidsTrajectoryExecution() {
        auto main="G0 X2\n"+boundedPreviewFixture(120,false)+"G61\nG1 X3\n";
        auto tools=fixtureToolTable();

        Worker worker(UNIT);
        require(worker.setToolTable(tools),
                "adaptive-pockets geometry preview should accept the tool table");
        require(worker.compile(fixturePrograms(std::move(main),"fixture/mixed-preview.ngc")),
                "adaptive-pockets geometry preview should start compilation");
        for(int attempt=0;attempt<5000&&!worker.compiled();++attempt)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        require(worker.compiled(),"adaptive-pockets geometry preview should compile");
        const auto initialRevision=worker.lock([&] { return worker.preparedPreview().revision; });
        const auto started=std::chrono::steady_clock::now();
        require(worker.execute(),"adaptive-pockets geometry preview should start");
        bool finished=false;
        for(int attempt=0;attempt<10000;++attempt) {
            const auto revision=worker.lock([&] { return worker.preparedPreview().revision; });
            if(revision>initialRevision&&!worker.busy()) {
                finished=true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        const auto elapsed=std::chrono::duration<double>(
            std::chrono::steady_clock::now()-started).count();
        require(finished,std::format(
            "adaptive-pockets geometry preview did not finish in {:.3f} seconds",elapsed));
        const auto messages=worker.statusMessages();
        const auto error=std::ranges::find_if(messages,[](const auto &message) {
            return message.kind==ngc::InterpreterStatusKind::Error;
        });
        require(error==messages.end(),error==messages.end()?"":
                "adaptive-pockets geometry preview failed: "+error->text);
        require(worker.lock([&] {
            const auto &slices=worker.preparedPreview().continuousSlices;
            return std::ranges::any_of(slices,[](const auto &slice) {
                return !slice.commands.empty();
            });
        }),"adaptive-pockets preview should retain prepared G64 motion");
        require(worker.lock([&] {
            auto exact=false;
            auto continuous=false;
            for(const auto &slice:worker.preparedPreview().continuousSlices)
                for(const auto &record:slice.commands) {
                    exact|=record.metadata.pathMode==ngc::ExecutablePathMode::ExactStop;
                    continuous|=record.metadata.pathMode==ngc::ExecutablePathMode::Continuous;
                }
            return exact&&continuous;
        }),"adaptive-pockets G64 preview should classify startup rapids as exact and cutting feeds as continuous");
        require(worker.lock([&] {
            return worker.preparedPreview().continuousSlices.size()>1;
        }),"adaptive-pockets geometry should reach Preview through multiple SPSC slices");
        worker.join();
    }

    void testSimulationDriverFailureAppearsInGuiStatusStream() {
        ngc::MachineSessionManager worker(UNIT,{
            .pathAcceleration=0.0,.rapidSpeed=100.0,.arcChordTolerance=0.0001,.pathJerk=10.0,
            .axisPosition = {},
        });
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        ngc::ToolTable tools;
        require(worker.start(
                    authority,
                    {{"G64 P0.01\nG1 F60 X1\nG1 Y1\n","simulation-error.ngc"}},tools),
                "simulation GUI error regression should start");
        auto snapshot=worker.snapshot();
        for(int attempt=0;attempt<3000&&snapshot.status!=ngc::SimulationStatus::Error;++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot=worker.snapshot();
        }
        require(snapshot.status==ngc::SimulationStatus::Error,
                "fatal simulation planning failure should reach GUI presentation state");
        require(!snapshot.error.empty()&&std::ranges::any_of(snapshot.statusMessages,[&](const auto &entry) {
            return entry.kind==ngc::InterpreterStatusKind::Error&&entry.text==snapshot.error;
        }),"fatal simulation driver error should appear in the GUI chronological status stream");
        require(!std::ranges::contains(
                    snapshot.activePresentation.modalGCodes, "G64"),
                "a planning failure must preserve the last executed modal "
                "presentation instead of exposing interpreter lookahead");
        worker.join();
    }

    void test1001PreviewCompletesBoundedly() {
        auto main="T13\n"+boundedPreviewFixture(160,false);
        auto tools=fixtureToolTable();

        // A coarse mock tick keeps this regression focused on NRT G64 planning
        // rather than the duration of immediate simulated playback.
        Worker worker(UNIT);
        require(worker.setToolTable(tools), "1001 preview should accept the tool table");
        require(worker.compile(fixturePrograms(std::move(main),"fixture/bounded-preview.ngc")),
                "1001 preview should start compilation");
        for(int attempt = 0; attempt < 3000 && !worker.compiled(); ++attempt)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        require(worker.compiled(), "1001 preview should compile");

        const auto initialRevision = worker.lock([&] { return worker.preparedPreview().revision; });
        const auto started = std::chrono::steady_clock::now();
        require(worker.execute(), "1001 preview should start execution");
        auto revision = initialRevision;
        for(int attempt = 0; attempt < 5000; ++attempt) {
            revision = worker.lock([&] { return worker.preparedPreview().revision; });
            if(revision > initialRevision && !worker.busy()) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        const auto elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - started).count();
        require(revision > initialRevision && !worker.busy(),
                std::format("1001 preview did not finish in {:.3f} seconds", elapsed));
        const auto messages=worker.statusMessages();
        const auto error=std::ranges::find_if(messages,[](const auto &message) {
            return message.kind==ngc::InterpreterStatusKind::Error;
        });
        require(error==messages.end(),error==messages.end()?"":"1001 preview failed: "+error->text);
        require(worker.lock([&] {
            const auto &scene=worker.preparedPreview();
            return !scene.continuousSlices.empty()||!scene.standaloneCommands.empty();
        }),
                "1001 preview should retain displayable canonical geometry");
        worker.join();
    }

    void test1002PreparedSliceBoundaries() {
        std::string main;
        for(int chain=0;chain<24;++chain) {
            main+="G0 X0 Y0\nG64 P0.005\nG1 F60\n";
            for(int command=0;command<20;++command)
                main+=std::format("G1 X{} Y{}\n",command%2,(command/2+chain)%2);
        }
        main+="M30\nprint[\"Hello World!\"]\n";
        auto tools=fixtureToolTable();

        Worker worker(UNIT);
        require(worker.setToolTable(tools), "1002_3d preview should accept the tool table");
        require(worker.compile(fixturePrograms(std::move(main),"fixture/slice-boundaries.ngc")),
                "1002_3d preview should start compilation");
        for(int attempt = 0; attempt < 3000 && !worker.compiled(); ++attempt)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        require(worker.compiled(), "1002_3d preview should compile");
        const auto initialRevision = worker.lock([&] { return worker.preparedPreview().revision; });
        require(worker.execute(), "1002_3d preview should execute");
        for(int attempt = 0; attempt < 60000; ++attempt) {
            if(worker.lock([&] { return worker.preparedPreview().revision > initialRevision; })
               && !worker.busy()) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(!worker.busy(), "1002_3d preview should finish");
        const auto messages = worker.statusMessages();
        require(std::ranges::none_of(messages, [](const auto &message) {
            return message.kind == ngc::InterpreterStatusKind::Error;
        }), "1002_3d preview should not report an error");
        require(std::ranges::any_of(messages, [](const auto &message) {
            return message.kind == ngc::InterpreterStatusKind::Print
                && message.text == "Hello World!";
        }), "1002_3d preview should interpret through the print after M30");
        worker.lock([&] {
            const auto &slices = worker.preparedPreview().continuousSlices;
            require(slices.size() > 100,
                    "1002_3d preview should retain all prepared geometry slices");
            require(worker.preparedPreview().geometryEnds.size() >= 20,
                    "1002_3d preview should retain every motion chain");
            std::set<ngc::PreparedPieceId> pieceIds;
            const ngc::PreparedPathPiece *previous = nullptr;
            ngc::ContinuousChainId previousChain = 0;
            for(const auto &slice : slices) {
                for(const auto &piece : slice.pieces) {
                    require(pieceIds.insert(piece.id).second,
                            std::format("1002 duplicate prepared piece {}", piece.id));
                }
                if(previous && previousChain == slice.chain && !slice.pieces.empty()) {
                    ngc::CurveEvaluationWorkspace workspace;
                    const auto prior = ngc::positionAtDistance(
                        *previous->curve, previous->curveTo, workspace);
                    const auto next = ngc::positionAtDistance(
                        *slice.pieces.front().curve, slice.pieces.front().curveFrom, workspace);
                    require((prior - next).length() <= 1e-12, std::format(
                        "1002 slice boundary mismatch before sequence {}: distance={:.17g}",
                        slice.sequence, (prior - next).length()));
                }
                if(!slice.pieces.empty()) previous = &slice.pieces.back();
                previousChain = slice.chain;
            }
        });
        worker.join();
    }

    void testMdiToolChangeUsesAutoloadPrograms() {
        auto tools=fixtureToolTable();

        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        worker.setTickMultiplier(1000);
        require(worker.start(authority, fixturePrograms("T2 M6\n","<MDI>"),tools),
                "MDI tool change should start");

        auto snapshot = worker.snapshot();
        for(int attempt = 0; attempt < 3000
            && ngc::simulationToolPose(snapshot).geometry.number != 2
            && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        const auto message = std::format("MDI T2 M6 did not select tool 2: status {} error '{}'",
                                         static_cast<int>(snapshot.status), snapshot.error);
        require(ngc::simulationToolPose(snapshot).geometry.number == 2, message);
        worker.join();
    }

    void testMachineSessionManagerPersistsSimulationAcrossPowerCycle() {
        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        ngc::ToolTable tools;
        worker.setTickMultiplier(1000);

        const auto waitForCompletion = [&](const std::string_view message) {
            auto snapshot = worker.snapshot();
            for(int attempt = 0; attempt < 2000 && snapshot.status != ngc::SimulationStatus::Completed
                && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                snapshot = worker.snapshot();
            }
            require(snapshot.status == ngc::SimulationStatus::Completed, message);
            return snapshot;
        };

        tools.set(1, { .number = 1, .x = 0, .y = 0, .z = 0.5, .a = 0, .b = 0,
                       .c = 0, .diameter = 0.25, .comment = {} });

        require(worker.start(authority, { { "G0 X1\n", "<MDI>" } }, tools, true),
                "first persistent simulation command should start");
        const auto afterFirst = waitForCompletion("first persistent command should complete");
        requireNear(afterFirst.machinePosition.x, 1.0, "first persistent command should end at X1");
        requireNear(afterFirst.servoPeriodSeconds, 0.001,
                    "simulation should advance with the configured fixed servo period");
        require(afterFirst.tickMultiplier == 1000,
                "simulation should expose the integer ticks-per-period multiplier");
        require(afterFirst.servoTicks > 0, "timed simulation should report executed fixed servo ticks");
        requireNear(afterFirst.schedulerPeriodSeconds, 0.01,
                    "simulation should expose its independent 100 Hz scheduler period");
        require(afterFirst.servoTicksPerSchedulerPeriod == 10,
                "each scheduler wake should batch ten 1 ms servo ticks at 1x speed");

        require(worker.start(authority, { { "G43 H1\n", "<MDI>" } }, tools, true),
                "G43 persistent simulation command should start");
        const auto afterG43 = waitForCompletion("G43 persistent command should complete");
        require(std::ranges::find(afterG43.activePresentation.modalGCodes, "G43")
                    != afterG43.activePresentation.modalGCodes.end(),
                "simulation should preserve G43 modal G-code after running non-motion command");
        requireNear(afterG43.activePresentation.activeToolOffset.z, 0.5,
                    "completed state-only presentation should atomically include "
                    "the active tool offset");
        require(ngc::simulationToolPose(afterG43).geometry.number == 0,
                "active tool compensation must remain distinct from physical "
                "tool geometry");

        require(worker.start(authority, { { "G91 G0 X1\n", "<MDI>" } }, tools, true),
                "second persistent simulation command should start");
        const auto afterSecond = waitForCompletion("second persistent command should complete");
        requireNear(afterSecond.machinePosition.x, 2.0,
                    "second command should continue from the prior simulated position");
        require(std::ranges::find(afterSecond.activePresentation.modalGCodes, "G43")
                    != afterSecond.activePresentation.modalGCodes.end(),
                "subsequent commands should preserve G43 modal state");

        require(worker.powerOff(authority), "idle Simulation should power off");
        require(worker.snapshot().powerState == ngc::MachinePowerState::Off,
                "powered-off Simulation should publish its explicit lifecycle state");
        require(worker.powerOn(authority), "Simulation should power on for a later epoch");
        const auto afterPowerCycle = worker.snapshot();
        require(afterPowerCycle.powerState == ngc::MachinePowerState::On,
                "powered-on Simulation should publish its explicit lifecycle state");
        requireNear(afterPowerCycle.machinePosition.x, 2.0,
                    "a power cycle should preserve the persistent session position");
        require(std::ranges::find(afterPowerCycle.activePresentation.modalGCodes, "G43")
                    != afterPowerCycle.activePresentation.modalGCodes.end(),
                "a power cycle should preserve persistent controller modal state");
        worker.join();
    }

    void testNormalProgramStartsAtRetainedBackendPosition() {
        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority),
                "retained-origin Simulation should power on");
        worker.setTickMultiplier(1);

        const auto waitForCompletion = [&](const std::string_view message) {
            auto snapshot = worker.snapshot();
            for (auto attempt = 0; attempt < 3'000
                 && snapshot.status != ngc::SimulationStatus::Completed
                 && snapshot.status != ngc::SimulationStatus::Error;
                 ++attempt) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                snapshot = worker.snapshot();
            }
            require(snapshot.status == ngc::SimulationStatus::Completed,
                    message);

            return snapshot;
        };

        require(worker.start(
                    authority,
                    {{"G53 G1 F600 X1\n", "retained-origin-first.ngc"}},
                    {}),
                "first retained-origin program should start");
        const auto first = waitForCompletion(
            "first retained-origin program should complete");
        requireNear(first.machinePosition.x, 1.0,
                    "first retained-origin program should end at X1");

        require(worker.start(
                    authority,
                    {{"G53 G1 F600 X2\n", "retained-origin-second.ngc"}},
                    {}),
                "second retained-origin program should start");
        auto snapshot = worker.snapshot();
        for (auto attempt = 0; attempt < 3'000
             && snapshot.status != ngc::SimulationStatus::Completed
             && snapshot.status != ngc::SimulationStatus::Error;
             ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }

        require(snapshot.status == ngc::SimulationStatus::Completed,
                "second retained-origin program should complete");
        requireNear(snapshot.machinePosition.x, 2.0,
                    "second retained-origin program should end at X2");
        worker.join();
    }

    void testSharedWindowPlayback(bool asynchronous = false) {
        ngc::MachineConfiguration configuration;
        ngc::MachineSessionManager worker(configuration, ngc::SimulationWindowMode::Shared, {.enabled = asynchronous});
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "shared Simulation power on");
        ngc::EpochId previous = 0;
        for (const int multiplier : {1, 1000}) {
            worker.setTickMultiplier(multiplier);
            std::string program = "G20 G91 G64 P0.0001\nG1 F60\n";
            const unsigned moves = multiplier == 1 ? 4 : 820;
            for (unsigned i = 0; i < moves; ++i) {
                program += "X0.01\n";
            }
            program += "M5\nG1 X0.01\nM2\n";
            require(worker.start(authority, {{program, "shared-playback.ngc"}}, ngc::ToolTable{}), "start shared playback");
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
            auto snapshot = worker.snapshot();
            while (snapshot.status != ngc::SimulationStatus::Error && std::chrono::steady_clock::now() < deadline
                    && (snapshot.status != ngc::SimulationStatus::Completed || snapshot.trajectoryPlanning.windows.epoch == previous)) {
                std::this_thread::yield();
                snapshot = worker.snapshot();
            }
            const auto &stats = snapshot.trajectoryPlanning.windows;
            require(snapshot.status == ngc::SimulationStatus::Completed && stats.epoch > previous
                    && stats.fence == ngc::EpochResult::Completed && !stats.liveTickets && stats.markers == moves + 1
                    && stats.terminalRests + stats.exhaustedClosures == 2 && stats.completedChunks == stats.enteredChunks,
                std::format("shared playback x{} epoch={} markers={} rests={} activations={} status={} activity={} error={}",
                    multiplier, stats.epoch, stats.markers, stats.terminalRests, stats.activations,
                    static_cast<int>(snapshot.status), snapshot.trajectoryDriverActivity, snapshot.error));
            previous = stats.epoch;
        }
        worker.join();
    }

    void testSimulationProgramElapsedTimeIsPlaybackSpeedIndependent() {
        const auto runAtMultiplier = [](const int multiplier) {
            ngc::MachineSessionManager worker;
            const auto authority = worker.state().authority;
            require(worker.powerOn(authority), "Simulation should power on explicitly");
            ngc::ToolTable tools;
            worker.setTickMultiplier(multiplier);
            require(worker.start(
                        authority, { { "G1 F60 X0.01\n", "elapsed-time.ngc" } }, tools),
                    "elapsed-time simulation should start");

            auto snapshot = worker.snapshot();
            for(int attempt = 0; attempt < 3000
                && snapshot.status != ngc::SimulationStatus::Completed
                && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                snapshot = worker.snapshot();
            }
            worker.join();
            require(snapshot.status == ngc::SimulationStatus::Completed,
                    std::format("elapsed-time simulation at x{} should complete: {}",
                                multiplier, snapshot.error));
            require(snapshot.programElapsedSeconds > 0.0,
                    "completed motion should report positive G-code elapsed time");
            return snapshot.programElapsedSeconds;
        };

        const auto normalSpeed = runAtMultiplier(1);
        const auto accelerated = runAtMultiplier(1000);
        requireNear(accelerated, normalSpeed,
                    "G-code elapsed time must not depend on the playback multiplier");
    }

    void testInterpreterStatusMessagesPreserveOrder() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::MachineRun);
        session.setPrograms({ { "print[\"before error\"]\nG1 X1\n", "status-order.ngc" } });
        session.compile([](const auto &callback) { callback(); });

        const auto event = session.next();
        require(std::holds_alternative<ngc::InterpreterError>(event),
                "status-order program should terminate with an interpreter error");
        const auto &messages = session.statusMessages();
        require(messages.size() == 2, "print and error should share one status stream");
        require(messages[0].kind == ngc::InterpreterStatusKind::Print,
                "print should retain its position before a later error");
        require(messages[1].kind == ngc::InterpreterStatusKind::Error,
                "terminal error should follow earlier print output");
        require(messages[1].text.find("status-order.ngc:2:1") != std::string::npos,
                "block errors should include source, line, and column");
    }

    void testAlertAndM0RequireExplicitProgramResume() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::Simulation);
        session.setPrograms({{
            "alert[\"Install tool \", 7]\n"
            "M0\n"
            "G53 G0 X1\n",
            "program-pause.ngc"
        }});
        session.compile([](const auto &callback) { callback(); });

        bool sawAlert = false;
        bool sawMotionBeforeResume = false;
        bool waitingForResume = false;
        for (int guard = 0; guard < 50 && !waitingForResume; ++guard) {
            const auto event =
                session.nextWithBlocks([](const auto &callback) { callback(); });
            if (std::holds_alternative<ngc::InterpreterWaitingForSynchronization>(event)) {
                session.provideSynchronization();
            } else if (const auto *status =
                           std::get_if<ngc::InterpreterStatusMessage>(&event)) {
                sawAlert = status->kind == ngc::InterpreterStatusKind::Alert
                    && status->text == "Install tool 7";
            } else if (std::holds_alternative<ngc::InterpreterWaitingForProgramResume>(event)) {
                waitingForResume = true;
            } else if (std::holds_alternative<ngc::MachineCommand>(event)) {
                sawMotionBeforeResume = true;
            }
        }

        require(sawAlert, "alert[] should publish a typed operator alert");
        require(waitingForResume, "M0 should wait for explicit program Resume");
        require(!sawMotionBeforeResume,
                "interpretation after M0 must not emit motion before Resume");

        session.provideProgramResume();
        bool sawPostPauseMotion = false;
        bool completed = false;
        for (int guard = 0; guard < 50 && !completed; ++guard) {
            const auto event =
                session.nextWithBlocks([](const auto &callback) { callback(); });
            if (std::holds_alternative<ngc::InterpreterWaitingForSynchronization>(event)) {
                session.provideSynchronization();
            } else {
                sawPostPauseMotion = sawPostPauseMotion
                    || std::holds_alternative<ngc::MachineCommand>(event);
                completed = std::holds_alternative<ngc::InterpreterCompleted>(event);
            }
        }
        require(sawPostPauseMotion && completed,
                "Resume should release M0 and allow later program motion");
    }

    void testSimulationM0PublishesAlertAndResumes() {
        ngc::MachineSessionManager worker;
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        ngc::ToolTable tools;
        require(worker.start(authority, {{
                    "alert[\"Change the tool\"]\n"
                    "M0\n"
                    "print[\"resumed\"]\n",
                    "simulation-program-pause.ngc"
                }}, tools),
                "M0 Simulation fixture should start");

        auto snapshot = worker.snapshot();
        for (int attempt = 0; attempt < 5000
             && snapshot.status != ngc::SimulationStatus::Paused
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Paused,
                snapshot.error.empty() ? "M0 should pause Simulation"
                                       : snapshot.error);
        require(snapshot.programOperation
                    == ngc::ProgramOperationPresentation::ProgramPaused,
                "M0 should have a distinct program-operation presentation");
        require(snapshot.operatorAlert == "Change the tool",
                "Simulation should expose the active operator alert while paused");
        require(std::ranges::none_of(snapshot.statusMessages, [](const auto &status) {
                    return status.kind == ngc::InterpreterStatusKind::Print
                        && status.text == "resumed";
                }),
                "post-M0 interpretation must remain blocked before Resume");

        require(worker.resume(authority), "Resume should release a Simulation M0 pause");
        snapshot = worker.snapshot();
        require(!snapshot.operatorAlert,
                "Resume should dismiss the active operator alert");
        for (int attempt = 0; attempt < 5000
             && snapshot.status != ngc::SimulationStatus::Completed
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        worker.join();
        require(snapshot.status == ngc::SimulationStatus::Completed,
                snapshot.error.empty() ? "resumed M0 program should complete"
                                       : snapshot.error);
        require(std::ranges::any_of(snapshot.statusMessages, [](const auto &status) {
                    return status.kind == ngc::InterpreterStatusKind::Print
                        && status.text == "resumed";
                }),
                "interpretation after M0 should continue after Resume");
    }

    void testM6UsesModalToolSelectionAndRejectsInvalidSelection() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::Simulation);
        session.machine().toolTable().set(
            1, {1, 0, 0, 0, 0, 0, 0, 0.25, "modal tool"});
        session.setPrograms({{
            "sub _tool_change[#tool] {\n"
            "    return 1\n"
            "}\n"
            "T1\n"
            "M6\n",
            "modal-m6-tool.ngc"
        }});
        session.compile([](const auto &callback) { callback(); });

        auto event = session.next();
        for (int guard = 0; guard < 50
             && !std::holds_alternative<ngc::InterpreterError>(event)
             && !std::holds_alternative<ngc::InterpreterCompleted>(event); ++guard) {
            event = session.next();
        }
        require(std::holds_alternative<ngc::InterpreterCompleted>(event),
                "standalone M6 should use the previously selected modal tool");
        require(session.machine().toolGeometry().number == 1,
                "standalone M6 should prepare the previously selected modal tool");

        requireInterpreterError("M6\n", "M6 requires a selected tool");
        requireInterpreterError(
            "T1.5 M6\n", "M6 selected tool must be a finite integer");
    }

    void testM6RejectsMissingToolBeforeCallingRoutine() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::Simulation);
        session.machine().toolTable().set(
            1, {1, 0, 0, 0, 0, 0, 0, 0.25, "existing tool"});
        session.setPrograms({{
            "sub _tool_change[#tool] {\n"
            "    alert[\"routine should not run\"]\n"
            "    return 1\n"
            "}\n"
            "T2 M6\n",
            "missing-m6-tool.ngc"
        }});
        session.compile([](const auto &callback) { callback(); });

        auto event = session.next();
        for (int guard = 0; guard < 50
             && !std::holds_alternative<ngc::InterpreterError>(event)
             && !std::holds_alternative<ngc::InterpreterCompleted>(event); ++guard) {
            event = session.next();
        }
        const auto *error = std::get_if<ngc::InterpreterError>(&event);
        require(error != nullptr,
                "M6 should fail before calling the routine when the tool is absent");
        require(error->message.find("M6 tool 2 was not found") != std::string::npos,
                "missing M6 tool error should identify the requested tool");
        require(std::ranges::none_of(
                    session.statusMessages(), [](const auto &status) {
                        return status.kind == ngc::InterpreterStatusKind::Alert;
                    }),
                "missing-tool M6 must fail before showing the change alert");
    }

    void testM6TreatsZeroRoutineReturnAsFatal() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::Simulation);
        session.machine().toolTable().set(
            1, {1, 0, 0, 2, 0, 0, 0, 0.25, "failing tool"});
        session.setPrograms({{
            "sub _tool_change[#tool] {\n"
            "    G21 G91 G18 G90.1 G64 P1 F7 G59.3 G49 S999 M3\n"
            "    return 0\n"
            "}\n"
            "G20 G90 G17 G91.1 G61 F123 G55\n"
            "G43 H1\n"
            "S500 M3\n"
            "T1 M6\n"
            "print[\"program continued\"]\n",
            "failed-tool-change.ngc"
        }});
        session.compile([](const auto &callback) { callback(); });

        auto event = session.next();
        for (int guard = 0; guard < 50
             && !std::holds_alternative<ngc::InterpreterError>(event)
             && !std::holds_alternative<ngc::InterpreterCompleted>(event); ++guard) {
            event = session.next();
        }
        const auto *error = std::get_if<ngc::InterpreterError>(&event);
        require(error != nullptr, "a zero tool-change return should abort the run");
        require(error->message.find(
                    "tool-change routine returned failure for tool 1")
                    != std::string::npos,
                "failed tool-change error should identify the requested tool");
        require(std::ranges::none_of(
                    session.statusMessages(), [](const auto &status) {
                        return status.kind == ngc::InterpreterStatusKind::Print
                            && status.text == "program continued";
                }),
                "blocks after a failed tool change must not execute");
        require(session.machine().state().modeUnits == ngc::GCUnits::G20
                    && session.machine().state().modeDistance == ngc::GCDist::G90
                    && session.machine().state().modePlane == ngc::GCPlane::G17
                    && session.machine().state().modeArcDistance == ngc::GCArcDist::G91_1
                    && session.machine().state().modePath == ngc::GCPath::G61,
                "failed tool change should restore the caller's modal state");
        require(session.machine().state().modeCoordSys == ngc::GCCoord::G55,
                "failed tool change should restore the caller's active WCS");
        require(session.machine().state().modeToolOffset == ngc::GCTLen::G43,
                "failed tool change should restore the caller's G43 mode");
        requireNear(session.machine().toolOffset().z, 2.0,
                    "failed tool change should restore the exact applied tool offset");
        require(session.machine().state().modeSpindle == ngc::MCSpindle::M5,
                "failed tool change should leave the spindle stopped");
    }

    void testM6RoutineInterpreterErrorRemainsFatal() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::Simulation);
        session.machine().toolTable().set(
            1, {1, 0, 0, 0, 0, 0, 0, 0.25, "selected tool"});
        session.setPrograms({{
            "sub _tool_change[#tool] {\n"
            "    G10 L11 P2 Z0\n"
            "    return 1\n"
            "}\n"
            "T1 M6\n"
            "print[\"program continued\"]\n",
            "tool-change-interpreter-error.ngc"
        }});
        session.compile([](const auto &callback) { callback(); });

        auto event = session.next();
        for (int guard = 0; guard < 50
             && !std::holds_alternative<ngc::InterpreterError>(event)
             && !std::holds_alternative<ngc::InterpreterCompleted>(event); ++guard) {
            event = session.next();
        }
        const auto *error = std::get_if<ngc::InterpreterError>(&event);
        require(error != nullptr,
                "an interpreter error inside the tool-change routine should abort the run");
        require(error->message.find("G10 L11 tool 2 was not found")
                    != std::string::npos,
                "nested tool-change error should preserve its original diagnostic");
        require(std::ranges::none_of(
                    session.statusMessages(), [](const auto &status) {
                        return status.kind == ngc::InterpreterStatusKind::Print
                            && status.text == "program continued";
                    }),
                "blocks after a tool-change interpreter error must not execute");
    }

    void testM6RestoresModalCheckpointAndPreservesCalibration() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::Simulation);
        session.machine().toolTable().set(
            1, {1, 0, 0, 2, 0, 0, 0, 0.25, "old tool"});
        session.machine().toolTable().set(
            2, {2, 0, 0, 5, 0, 0, 0, 0.5, "new tool"});
        session.setPrograms({{
            "sub _tool_change[#tool] {\n"
            "    G21 G91 G18 G90.1 G64 P1 F7 G59.3 G49 S999 M3\n"
            "    G10 L2 P9 Z0\n"
            "    G10 L11 P#tool Z0\n"
            "    return 1\n"
            "}\n"
            "G20 G90 G17 G91.1 G61 F123 G55\n"
            "G43 H1\n"
            "S500 M3\n"
            "T2 M6\n",
            "tool-change-modal-restore.ngc"
        }});
        session.compile([](const auto &callback) { callback(); });

        std::vector<ngc::MachineCommand> commands;
        bool completed = false;
        for (int guard = 0; guard < 100 && !completed; ++guard) {
            const auto event = session.next();
            if (const auto *command = std::get_if<ngc::MachineCommand>(&event)) {
                commands.push_back(*command);
            } else if (const auto *error = std::get_if<ngc::InterpreterError>(&event)) {
                require(false, "modal restoration fixture failed: " + error->message);
            } else {
                completed = std::holds_alternative<ngc::InterpreterCompleted>(event);
            }
        }
        require(completed, "modal restoration fixture should complete");

        std::vector<std::string> spindleCommands;
        for (const auto &command : commands) {
            if (const auto *start = std::get_if<ngc::SpindleStart>(&command)) {
                spindleCommands.push_back(std::format("start:{}", start->speed()));
            } else if (std::holds_alternative<ngc::SpindleStop>(command)) {
                spindleCommands.emplace_back("stop");
            }
        }
        require(spindleCommands == std::vector<std::string> {
                    "start:500", "stop", "start:999", "stop"
                },
                "M6 should stop before the routine and remain stopped after restoration");

        const auto &state = session.machine().state();
        require(state.modeUnits == ngc::GCUnits::G20
                    && state.modeDistance == ngc::GCDist::G90
                    && state.modePlane == ngc::GCPlane::G17
                    && state.modeArcDistance == ngc::GCArcDist::G91_1
                    && state.modeFeedrate == ngc::GCFeed::G94
                    && state.modePath == ngc::GCPath::G61,
                "M6 should restore the caller's modal G-code groups");
        require(state.modeCoordSys == ngc::GCCoord::G55,
                "M6 should restore the caller's active WCS");
        requireNear(session.machine().memory().read(ngc::Var::COORDSYS), 2.0,
                    "M6 modal restoration should restore canonical #5220");
        requireNear(*state.F, 123.0, "M6 should restore the caller's modal feedrate");
        requireNear(*state.S, 500.0, "M6 should retain the caller's spindle-speed setting");
        requireNear(*state.T, 2.0, "M6 should retain the selected tool");
        require(state.modeToolOffset == ngc::GCTLen::G43,
                "M6 should preserve the caller's active G43 mode");
        requireNear(session.machine().toolOffset().z, 2.0,
                    "M6 should preserve the exact pre-change applied tool offset");
        require(state.modeSpindle == ngc::MCSpindle::M5,
                "M6 should leave the spindle modal state stopped");
        require(session.machine().toolGeometry().number == 2,
                "M6 should retain the newly loaded physical tool");
        requireNear(session.machine().toolTable().get(2)->z, 0.0,
                    "M6 restoration must not roll back G10 L11 calibration");
    }

    void testArcUsesModalFeedrate() {
        const auto commands = run("G1 F120 X10 Y0\nG3 X0 Y10 I-10 J0\n");
        require(commands.size() == 2, "expected one line and one arc");

        const auto *arc = std::get_if<ngc::MoveArc>(&commands[1]);
        require(arc != nullptr, "expected an arc move");
        requireNear(arc->speed(), 120.0, "G2/G3 must use the modal feedrate");
        requireNear(arc->center().x, 0.0, "arc center X is incorrect");
        requireNear(arc->center().y, 0.0, "arc center Y is incorrect");
        requireNear(arc->axis().z, 1.0, "G3 must have a positive G17 axis");
        requireNear(arc->to().x, 0.0, "arc endpoint X is incorrect");
        requireNear(arc->to().y, 10.0, "arc endpoint Y is incorrect");
    }

    void testArcCenterDistanceModes() {
        const auto incremental = run(
            "G90 G91.1 G1 F10 X10 Y0\n"
            "G3 X0 Y10 I-10 J0\n");
        require(incremental.size() == 2, "incremental arc-center mode should emit a line and an arc");
        const auto *incrementalArc = std::get_if<ngc::MoveArc>(&incremental[1]);
        require(incrementalArc != nullptr, "G91.1 should emit an arc");
        requireNear(incrementalArc->center().x, 0.0, "G91.1 I should be relative to the arc start");
        requireNear(incrementalArc->center().y, 0.0, "G91.1 J should be relative to the arc start");
        requireNear(incrementalArc->to().x, 0.0, "G91.1 must not change G90 endpoint mode");

        ngc::Machine machine(UNIT);
        machine.memory().write(ngc::Var::G54_X, 10.0);
        machine.memory().write(ngc::Var::G54_Y, 20.0);
        const auto absolute = execute(machine,
            "G90 G90.1 G1 F10 X1 Y0\n"
            "G3 X0 Y1 I0 J0\n");
        require(absolute.size() == 2, "absolute arc-center mode should emit a line and an arc");
        const auto *absoluteArc = std::get_if<ngc::MoveArc>(&absolute[1]);
        require(absoluteArc != nullptr, "G90.1 should emit an arc");
        requireNear(absoluteArc->center().x, 10.0, "G90.1 I should use the active work-coordinate origin");
        requireNear(absoluteArc->center().y, 20.0, "G90.1 J should use the active work-coordinate origin");
        requireNear(absoluteArc->to().x, 10.0, "G90.1 must retain the active work offset");
        requireNear(absoluteArc->to().y, 21.0, "G90.1 endpoint should remain in G90 work coordinates");
    }

    void testIncrementalMove() {
        const auto commands = run("G0 X10\nG91 G1 F25 X5\n");
        require(commands.size() == 2, "expected two line moves");

        const auto *move = std::get_if<ngc::MoveLine>(&commands[1]);
        require(move != nullptr, "expected an incremental line move");
        requireNear(move->from().x, 10.0, "incremental move start is incorrect");
        requireNear(move->to().x, 15.0, "incremental move endpoint is incorrect");
        requireNear(move->speed(), 25.0, "incremental move feedrate is incorrect");
    }

    void testBeginProgramRunResetsRuntimeState() {
        ngc::Machine machine(UNIT);
        machine.memory().write(ngc::Var::G54_X, 7.0);
        const auto firstProgramAddress = machine.memory().addData(
            ngc::MemoryCell(ngc::MemoryCell::Flags::READ | ngc::MemoryCell::Flags::WRITE, 42.0));
        requireNear(*machine.memory().read(firstProgramAddress), 42.0,
                    "program-owned memory should be readable during its run");

        const auto firstCommands = execute(machine, "G1 F10 X3\n");
        require(firstCommands.size() == 1, "expected one command in the first run");

        machine.beginProgramRun();
        require(machine.state().modeMotion == ngc::GCMotion::G0, "beginProgramRun must restore G0");
        requireNear(machine.memory().read(ngc::Var::G54_X), 7.0, "beginProgramRun must retain coordinate offsets");
        require(!machine.memory().read(firstProgramAddress).has_value(),
                "beginProgramRun must discard program-owned memory");
        const auto secondProgramAddress = machine.memory().addData(
            ngc::MemoryCell(ngc::MemoryCell::Flags::READ | ngc::MemoryCell::Flags::WRITE, 84.0));
        require(secondProgramAddress == firstProgramAddress,
                "new runs should reuse the program-storage address range");

        const auto secondCommands = execute(machine, "G1 F10 X3\n");
        require(secondCommands.size() == 1, "second run should emit one command");

        const auto *move = std::get_if<ngc::MoveLine>(&secondCommands.front());
        require(move != nullptr, "expected a line move in the second run");
        requireNear(move->from().x, 0.0, "second run must begin at the machine origin");
        requireNear(move->to().x, 10.0, "second run must apply the retained G54 offset");
    }

    void testProgramAbortResetPreservesPhysicalTool() {
        ngc::Machine machine(UNIT);
        ngc::ToolTable tools;
        tools.set(2, {.number = 2, .x = 0.0, .y = 0.0, .z = 2.0,
                      .a = 0.0, .b = 0.0, .c = 0.0, .diameter = 0.25,
                      .comment = "recovery tool"});
        machine.toolTable() = tools;
        machine.prepareToolChange(2);
        static_cast<void>(execute(machine, "G55\nG43 H2\nG91\n"));

        const ngc::position_t recoveredPosition {
            1.0, 2.0, 3.0, 4.0, 5.0, 6.0,
        };
        machine.resetAfterProgramAbort(recoveredPosition);
        const auto checkpoint = machine.checkpoint();

        require(checkpoint.physicalToolNumber == 2,
                "program-abort reset must retain the physically mounted tool");
        require((checkpoint.position - recoveredPosition).length() <= 1e-12,
                "program-abort reset must use the recovered backend position");
        require(machine.toolOffset().length() <= 1e-12,
                "program-abort reset must clear tool compensation");
        require(machine.state().modeToolOffset == ngc::GCTLen::G49
                    && machine.state().modeDistance == ngc::GCDist::G90,
                "program-abort reset must restore transient modal defaults");
        require(machine.state().modeCoordSys == ngc::GCCoord::G55,
                "program-abort reset must retain the persistent active WCS");
    }

    void testLinearUnitConversion() {
        ngc::Machine metric(ngc::Machine::Unit::Millimeter);
        const auto huge = "1" + std::string(307, '0');
        bool rejected = false;
        try {
            static_cast<void>(execute(metric, "G20 G10 L2 P1 X2 Y" + huge + "\n"));
        } catch (const std::exception &error) {
            rejected = std::string_view(error.what()).contains("finite");
        }
        require(rejected && metric.memory().read(ngc::Var::G54_X) == 0.0,
                "overflow during unit conversion must reject the entire offset update");

        struct Case {
            ngc::Machine::Unit machineUnit;
            std::string_view gcodeUnit;
            double sourceValue;
            double expectedValue;
        };

        constexpr std::array cases {
            Case { ngc::Machine::Unit::Inch, "G20", 1.0, 1.0 },
            Case { ngc::Machine::Unit::Inch, "G21", 25.4, 1.0 },
            Case { ngc::Machine::Unit::Millimeter, "G20", 1.0, 25.4 },
            Case { ngc::Machine::Unit::Millimeter, "G21", 25.4, 25.4 },
        };

        for(const auto &[machineUnit, gcodeUnit, sourceValue, expectedValue] : cases) {
            ngc::Machine machine(machineUnit);
            const auto source = std::format(
                "{}\nG10 L2 P1 X{} Y{} Z{}\nG1 F{} X{} Y{} Z{}\nG17 G3 X0 Y0 I-{} J0\nG18 G2 X{} Z0 I0 K-{}\n",
                gcodeUnit,
                sourceValue, sourceValue, sourceValue,
                sourceValue, sourceValue, sourceValue, sourceValue,
                sourceValue,
                sourceValue, sourceValue);
            const auto commands = execute(machine, source);

            requireNear(machine.memory().read(ngc::Var::G54_X), expectedValue, "G10 X conversion is incorrect");
            requireNear(machine.memory().read(ngc::Var::G54_Y), expectedValue, "G10 Y conversion is incorrect");
            requireNear(machine.memory().read(ngc::Var::G54_Z), expectedValue, "G10 Z conversion is incorrect");
            require(commands.size() == 3, "expected a line and two arcs");

            const auto *line = std::get_if<ngc::MoveLine>(&commands[0]);
            const auto *g17Arc = std::get_if<ngc::MoveArc>(&commands[1]);
            const auto *g18Arc = std::get_if<ngc::MoveArc>(&commands[2]);
            require(line != nullptr && g17Arc != nullptr && g18Arc != nullptr, "expected one line and two arcs");

            requireNear(line->speed(), expectedValue, "feedrate conversion is incorrect");
            requireNear(line->to().x, expectedValue * 2.0, "X conversion is incorrect");
            requireNear(line->to().y, expectedValue * 2.0, "Y conversion is incorrect");
            requireNear(line->to().z, expectedValue * 2.0, "Z conversion is incorrect");
            requireNear(g17Arc->center().x, expectedValue, "G17 I conversion is incorrect");
            requireNear(g17Arc->center().y, expectedValue * 2.0, "G17 J conversion is incorrect");
            requireNear(g18Arc->center().x, expectedValue, "G18 I conversion is incorrect");
            requireNear(g18Arc->center().z, expectedValue, "G18 K conversion is incorrect");
        }
    }

    void testToolLengthCompensation() {
        const ngc::ToolTable::tool_entry_t tool1 { 1, 0.0, 0.0, 1.234, 0.0, 0.0, 0.0, 0.25, "test tool 1" };

        struct Case {
            std::string_view gcodeUnit;
            double sourceValue;
        };

        constexpr std::array cases {
            Case { "G20", 1.0 },
            Case { "G21", 25.4 },
        };

        for(const auto &[gcodeUnit, sourceValue] : cases) {
            ngc::Machine machine(ngc::Machine::Unit::Inch);
            machine.toolTable().set(tool1.number, tool1);
            const auto commands = execute(machine, std::format(
                "{}\nG43 H1\nG1 F{} X{} Z{}\nG49\nG1 X{} Z{}\n",
                gcodeUnit, sourceValue, sourceValue, sourceValue, sourceValue, sourceValue));

            require(commands.size() == 2, "expected one G43 move and one G49 move");
            const auto *compensated = std::get_if<ngc::MoveLine>(&commands[0]);
            const auto *cancelled = std::get_if<ngc::MoveLine>(&commands[1]);
            require(compensated != nullptr && cancelled != nullptr, "expected line moves");
            requireNear(compensated->to().x, 1.0, "G43 must not rescale the tool-table X offset");
            requireNear(compensated->to().z, 2.234, "G43 H must apply the tool-table Z offset");
            requireNear(cancelled->to().z, 1.0, "G49 must cancel the active tool offset");
        }
    }

    void testG10L11CalibratesToolAgainstG593() {
        ngc::Machine machine(UNIT);
        const ngc::ToolTable::tool_entry_t original {
            7, 0.25, 0.5, 2.0, 3.0, 4.0, 5.0, 0.25, "probe tool"
        };
        machine.toolTable().set(original.number, original);
        machine.memory().write(ngc::Var::G59_3_X, 10.0);
        machine.memory().write(ngc::Var::G59_3_Y, 20.0);
        machine.memory().write(ngc::Var::G59_3_Z, 30.0);

        static_cast<void>(execute(machine, "G53 G0 X15 Y27 Z40\nG43 H7\n"));
        const auto appliedOffset = machine.toolOffset();
        static_cast<void>(execute(machine, "G10 L11 P7 X1 Y2 Z3 A4 R0.5\n"));

        const auto calibrated = machine.toolTable().get(7);
        require(calibrated.has_value(), "G10 L11 should retain the calibrated tool");
        requireNear(calibrated->x, 4.0, "G10 L11 X calibration is incorrect");
        requireNear(calibrated->y, 5.0, "G10 L11 Y calibration is incorrect");
        requireNear(calibrated->z, 7.0, "G10 L11 Z calibration is incorrect");
        requireNear(calibrated->a, -4.0, "G10 L11 A calibration is incorrect");
        requireNear(calibrated->b, original.b,
                    "G10 L11 should preserve unspecified tool axes");
        requireNear(calibrated->diameter, 1.0,
                    "G10 L11 R should update tool diameter from programmed radius");
        require(calibrated->comment == original.comment,
                "G10 L11 should preserve tool metadata");
        requireNear((machine.toolOffset() - appliedOffset).length(), 0.0,
                    "G10 L11 must not silently replace an already-applied G43 offset");
    }

    void testG10L11RequiresSynchronization() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::Simulation);
        auto tools = fixtureToolTable();
        session.machine().toolTable() = tools;
        session.machine().memory().write(ngc::Var::G59_3_X, 0.0);
        compileSession(session, "G53 G0 X1\nG10 L11 P1 X0\n");

        bool sawMotion = false;
        bool sawSynchronization = false;
        for (int guard = 0; guard < 30 && !sawSynchronization; ++guard) {
            const auto event = session.nextWithBlocks([](const auto &callback) { callback(); });
            sawMotion = sawMotion || std::holds_alternative<ngc::MachineCommand>(event);
            sawSynchronization =
                std::holds_alternative<ngc::InterpreterWaitingForSynchronization>(event);
        }
        require(sawMotion && sawSynchronization,
                "G10 L11 should fence after prior motion and before calibration");
        requireNear(session.machine().toolTable().get(1)->x, tools.get(1)->x,
                    "G10 L11 must not calibrate before synchronization is released");

        session.provideSynchronization();
        bool completed = false;
        for (int guard = 0; guard < 30 && !completed; ++guard) {
            const auto event = session.nextWithBlocks([](const auto &callback) { callback(); });
            completed = std::holds_alternative<ngc::InterpreterCompleted>(event);
        }
        require(completed, "G10 L11 synchronization fixture should complete");
        requireNear(session.machine().toolTable().get(1)->x, 1.0,
                    "G10 L11 should calibrate from the synchronized MCS position");
    }

    void testToolLengthCompensationUsesActiveTool() {
        ngc::Machine machine(ngc::Machine::Unit::Inch);
        const ngc::ToolTable::tool_entry_t tool2 { 2, 0.0, 0.0, 3.321, 0.0, 0.0, 0.0, 0.5, "test tool 2" };
        machine.toolTable().set(tool2.number, tool2);
        const auto commands = execute(machine, "T2\nG43\nG1 F1 X1 Z1\n");

        require(commands.size() == 1, "expected one compensated move");
        const auto *move = std::get_if<ngc::MoveLine>(&commands.front());
        require(move != nullptr, "expected a line move");
        requireNear(move->to().z, 4.321, "G43 without H must use the active T tool offset");
    }

    void testToolLengthCompensationWithWorkOffset() {
        ngc::Machine machine(ngc::Machine::Unit::Inch);
        const ngc::ToolTable::tool_entry_t tool { 1, 2.0, 3.0, 4.0, 0.0, 0.0, 0.0, 0.25, "test tool" };
        machine.toolTable().set(tool.number, tool);
        machine.memory().write(ngc::Var::G54_X, 10.0);
        machine.memory().write(ngc::Var::G54_Y, 20.0);
        machine.memory().write(ngc::Var::G54_Z, 30.0);

        const auto commands = execute(machine, "G43 H1\nG1 F1 X1 Y1 Z1\n");

        require(commands.size() == 1, "expected one compensated G54 move");
        const auto *move = std::get_if<ngc::MoveLine>(&commands.front());
        require(move != nullptr, "expected a line move");
        requireNear(move->to().x, 13.0, "G43 must combine X tool and G54 offsets");
        requireNear(move->to().y, 24.0, "G43 must combine Y tool and G54 offsets");
        requireNear(move->to().z, 35.0, "G43 must combine Z tool and G54 offsets");
    }

    void testG53BypassesWorkOffsetButRetainsToolOffset() {
        ngc::Machine machine(ngc::Machine::Unit::Inch);
        const ngc::ToolTable::tool_entry_t tool { 1, 2.0, 3.0, 4.0, 0.0, 0.0, 0.0, 0.25, "test tool" };
        machine.toolTable().set(tool.number, tool);
        machine.memory().write(ngc::Var::G54_X, 10.0);
        machine.memory().write(ngc::Var::G54_Y, 20.0);
        machine.memory().write(ngc::Var::G54_Z, 30.0);

        const auto commands = execute(machine, "G43 H1\nG1 F1\nG53 X1 Y1 Z1\n");

        require(commands.size() == 1, "expected one compensated G53 move");
        const auto *move = std::get_if<ngc::MoveLine>(&commands.front());
        require(move != nullptr, "expected a line move");
        requireNear(move->to().x, 3.0, "G53 must bypass G54 X while retaining the tool offset");
        requireNear(move->to().y, 4.0, "G53 must bypass G54 Y while retaining the tool offset");
        requireNear(move->to().z, 5.0, "G53 must bypass G54 Z while retaining the tool offset");
        require(move->machineCoordinates(), "G53 motion should retain its machine-coordinate display metadata");
    }

    void testG53RequiresLinearMotion() {
        requireInterpreterError("G53 G2 F1 X1 Y1 I1\n", "G53 requires G0 or G1 to be active");
        requireInterpreterError("G3 F1\nG53 X1 Y1 I1\n", "G53 requires G0 or G1 to be active");
    }

    void testArcAllowsOmittedZeroCenterOffsets() {
        struct Case {
            std::string_view source;
            ngc::vec3_t expectedCenter;
        };

        const std::array cases {
            Case { "G17 G2 F1 X2 I1\n", { 1.0, 0.0, 0.0 } },
            Case { "G17 G2 F1 Y2 J1\n", { 0.0, 1.0, 0.0 } },
            Case { "G18 G2 F1 X2 I1\n", { 1.0, 0.0, 0.0 } },
            Case { "G18 G2 F1 Z2 K1\n", { 0.0, 0.0, 1.0 } },
            Case { "G19 G2 F1 Y2 J1\n", { 0.0, 1.0, 0.0 } },
            Case { "G19 G2 F1 Z2 K1\n", { 0.0, 0.0, 1.0 } },
        };

        for(const auto &[source, expectedCenter] : cases) {
            const auto commands = run(source);
            require(commands.size() == 1, "expected one arc with an omitted zero center offset");
            const auto *arc = std::get_if<ngc::MoveArc>(&commands.front());
            require(arc != nullptr, "expected an arc move");
            requireNear(arc->center().x, expectedCenter.x, "arc center X is incorrect");
            requireNear(arc->center().y, expectedCenter.y, "arc center Y is incorrect");
            requireNear(arc->center().z, expectedCenter.z, "arc center Z is incorrect");
        }
    }

    void testArcGeometryValidation() {
        for(const auto unit : { ngc::Machine::Unit::Inch, ngc::Machine::Unit::Millimeter }) {
            ngc::Machine machine(unit);
            const auto tolerance = machine.arcTolerance();
            const ngc::vec3_t center { 0.0, 0.0, 0.0 };
            const ngc::position_t start { 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
            const ngc::position_t exactEnd { 0.0, 1.0, 0.0, 0.0, 0.0, 0.0 };
            const ngc::position_t roundedEnd { 0.0, 1.0 + tolerance * 0.5, 0.0, 0.0, 0.0, 0.0 };
            const ngc::position_t invalidEnd { 0.0, 1.0 + tolerance * 2.0, 0.0, 0.0, 0.0, 0.0 };
            const ngc::position_t zeroRadiusStart { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

            require(machine.validateArc(start, exactEnd, center).has_value(), "equal-radius arc must be valid");
            require(machine.validateArc(start, roundedEnd, center).has_value(), "rounding-sized radius mismatch must be valid");
            require(!machine.validateArc(start, invalidEnd, center).has_value(), "large radius mismatch must be invalid");
            require(!machine.validateArc(zeroRadiusStart, exactEnd, center).has_value(), "zero-radius arc must be invalid");
            require(machine.validateArc(start, start, center).has_value(), "full-circle arc must be valid");
        }

        ngc::Machine inchMachine(ngc::Machine::Unit::Inch);
        ngc::Machine millimeterMachine(ngc::Machine::Unit::Millimeter);
        requireNear(inchMachine.arcTolerance(), 0.0005, "inch arc tolerance is incorrect");
        requireNear(millimeterMachine.arcTolerance(), 0.0127, "millimeter arc tolerance is incorrect");
    }

    void testArcRadiusMismatchIsRecoverableInterpreterError() {
        requireInterpreterError("G3 F1 X1 Y1.001 I1\n", "arc radius mismatch");
    }

    void testInterpreterSessionOwnsCompilationAndExecution() {
        const auto synchronize = [](const auto &callback) { callback(); };
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::MachineRun);

        session.setPrograms({ { "G0 X10\nG1 F20 X15\n", "session.ngc" } });
        session.compile(synchronize);
        require(session.compiled(), "interpreter session should compile a valid program");
        require(session.parserErrors().empty(), "valid session program should have no parser errors");

        session.begin();
        const auto first = session.next();
        require(std::holds_alternative<ngc::MachineCommand>(first), "first next call should emit the first command");
        require(session.blockMessages().size() == 1, "first next call must not process the second block");
        require(session.blockMessages().size() == 1, "first next call should process exactly one block");

        const auto second = session.next();
        require(std::holds_alternative<ngc::MachineCommand>(second), "second next call should emit the second command");
        require(session.blockMessages().size() == 2, "second next call should process the second block");

        const auto completed = session.next();
        require(std::holds_alternative<ngc::InterpreterCompleted>(completed), "interpreter session should complete after its commands are consumed");
        require(session.blockMessages().size() == 2, "interpreter session should retain executed block messages");

        session.setPrograms({ { "let #i = 0\nwhile #i < 2 {\nG1 F1 X#i\n#i = #i + 1\n}\n", "loop.ngc" } });
        session.compile(synchronize);
        require(session.compiled(), "interpreter session should compile a loop program");
        session.begin();
        require(std::holds_alternative<ngc::MachineCommand>(session.next()), "next should yield from inside a loop");
        require(session.blockMessages().size() == 1, "loop evaluation must pause after its first emitted command");
        require(std::holds_alternative<ngc::MachineCommand>(session.next()), "next should resume the suspended loop");
        require(session.blockMessages().size() == 2, "resumed loop should emit its second command");
        require(std::holds_alternative<ngc::InterpreterCompleted>(session.next()), "loop program should complete after resuming");

        session.setPrograms({ { "G0 X[\n", "invalid.ngc" } });
        session.compile(synchronize);
        require(!session.compiled(), "interpreter session should reject an invalid program");
        require(!session.parserErrors().empty(), "invalid session program should retain its parser error");
    }

    void compileSession(ngc::InterpreterSession &session, const std::string_view source) {
        session.setPrograms({ { std::string(source), "incremental.ngc" } });
        session.compile([](const auto &callback) { callback(); });
        require(session.compiled(), "incremental session test program should compile");
        session.begin();
    }

    ngc::MoveLine nextLine(ngc::InterpreterSession &session, const std::string_view message) {
        const auto event = session.next();
        const auto command = std::get_if<ngc::MachineCommand>(&event);
        require(command != nullptr, message);
        const auto line = std::get_if<ngc::MoveLine>(command);
        require(line != nullptr, message);
        return *line;
    }

    void requireCompleted(ngc::InterpreterSession &session, const std::string_view message) {
        require(std::holds_alternative<ngc::InterpreterCompleted>(session.next()), message);
    }

    void testInterpreterTaskVariable() {
        const auto testMode = [](const ngc::InterpretationMode mode, const double expectedTaskValue) {
            ngc::InterpreterSession session(UNIT, mode);
            compileSession(session,
                "let #task_ptr = &#_task\n"
                "G1 F1 X&#_task\n"
                "G1 X##task_ptr\n");

            requireNear(session.machine().memory().read(ngc::Var::TASK), expectedTaskValue,
                        "session should install the correct _task value");
            requireNear(nextLine(session, "_task address should produce a line move").to().x, 6000.0,
                        "&_task should resolve to parameter 6000");
            requireNear(nextLine(session, "indirect _task read should produce a line move").to().x, expectedTaskValue,
                        "indirect _task read should match the session mode");
            requireCompleted(session, "_task program should complete");
        };

        testMode(ngc::InterpretationMode::Preview, 0.0);
        testMode(ngc::InterpretationMode::Simulation, 1.0);
        testMode(ngc::InterpretationMode::MachineRun, 2.0);

        const auto requireWriteRejected = [](const std::string_view source) {
            ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::MachineRun);
            compileSession(session, source);
            const auto event = session.next();
            const auto error = std::get_if<ngc::InterpreterError>(&event);
            require(error != nullptr, "writing _task should produce an interpreter error");
            require(error->message.find("WRITE") != std::string::npos,
                    "writing _task should fail because the memory cell is read-only");
            require(error->message.find("incremental.ngc:") != std::string::npos,
                    "writing _task error should identify its source location");
        };

        requireWriteRejected("#_task = 0\n");
        requireWriteRejected("#6000 = 0\n");
        requireWriteRejected("let #task_ptr = &#_task\n##task_ptr = 0\n");
    }

    void testIncrementalSessionControlFlow() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::MachineRun);

        compileSession(session,
            "if 0 {\n"
            "G1 F1 X1\n"
            "} else {\n"
            "G1 F1 X2\n"
            "}\n");
        requireNear(nextLine(session, "if/else should yield its selected branch").to().x, 2.0, "else branch should be selected");
        requireCompleted(session, "if/else session should complete");

        compileSession(session,
            "sub inner[#x] {\n"
            "G1 F1 X#x\n"
            "return #x + 1\n"
            "}\n"
            "sub outer[#x] {\n"
            "return inner[#x]\n"
            "}\n"
            "let #result = outer[3]\n"
            "G1 X#result\n");
        requireNear(nextLine(session, "nested subroutine should yield from its inner call").to().x, 3.0, "inner subroutine move is incorrect");
        require(session.blockMessages().size() == 1, "nested call must remain suspended after its first command");
        requireNear(nextLine(session, "subroutine should resume through its return").to().x, 4.0, "returned subroutine value is incorrect");
        requireCompleted(session, "nested subroutine session should complete");

        compileSession(session,
            "let #i = 0\n"
            "while #i < 5 {\n"
            "#i = #i + 1\n"
            "if #i == 2 { continue }\n"
            "if #i == 4 { break }\n"
            "G1 F1 X#i\n"
            "}\n");
        requireNear(nextLine(session, "loop should yield before continue").to().x, 1.0, "first loop move is incorrect");
        requireNear(nextLine(session, "loop should resume after continue").to().x, 3.0, "continued loop move is incorrect");
        requireCompleted(session, "break should complete the loop without another command");

        compileSession(session,
            "sub return_from_if[] {\n"
            "if 1 {\n"
            "return 7\n"
            "return 8\n"
            "}\n"
            "return 9\n"
            "}\n"
            "G1 F1 X[return_from_if[]]\n"
            "sub return_from_loop[] {\n"
            "let #i = 0\n"
            "while #i < 1 {\n"
            "return 6\n"
            "#i = #i + 1\n"
            "}\n"
            "return 9\n"
            "}\n"
            "G1 X[return_from_loop[]]\n");
        requireNear(nextLine(session, "return should propagate out of an if").to().x, 7.0,
                    "statements after a nested return must not execute");
        requireNear(nextLine(session, "return should propagate out of a loop").to().x, 6.0,
                    "a loop must preserve a nested return value");
        requireCompleted(session, "nested return session should complete");

        compileSession(session,
            "let #i = 0\n"
            "let #side_effect = 0\n"
            "while #i < 2 {\n"
            "#i = #i + 1\n"
            "if #i == 1 {\n"
            "continue\n"
            "#side_effect = 99\n"
            "}\n"
            "#side_effect = #side_effect + 1\n"
            "}\n"
            "G1 F1 X#side_effect\n"
            "while 1 {\n"
            "break\n"
            "#side_effect = 99\n"
            "}\n"
            "G1 X#side_effect\n");
        requireNear(nextLine(session, "continue should skip its remaining compound body").to().x, 1.0,
                    "statements after continue must not execute");
        requireNear(nextLine(session, "break should skip its remaining compound body").to().x, 1.0,
                    "statements after break must not execute");
        requireCompleted(session, "nested break and continue session should complete");

        compileSession(session,
            "let #x = 1\n"
            "G1 F1 X#x\n"
            "#x = 7\n"
            "G1 X#x\n");
        requireNear(nextLine(session, "first parameter-dependent move should yield").to().x, 1.0, "initial parameter value is incorrect");
        requireNear(nextLine(session, "updated parameter-dependent move should yield").to().x, 7.0, "updated parameter value is incorrect");
        requireCompleted(session, "parameter-dependent session should complete");

        compileSession(session, "G1 F1 X1\nG1 X2\n");
        nextLine(session, "session should yield before it is stopped");
        session.stop();
        compileSession(session, "G1 F1 X9\n");
        requireNear(nextLine(session, "stopped session should be reusable").to().x, 9.0, "restarted session move is incorrect");
        requireCompleted(session, "restarted session should complete");

        compileSession(session, "undefined_subroutine[]\n");
        const auto error = session.next();
        const auto interpreterError = std::get_if<ngc::InterpreterError>(&error);
        require(interpreterError != nullptr, "runtime evaluator failure should produce InterpreterError");
        require(interpreterError->message.find("undefined sub") != std::string::npos, "InterpreterError should retain the evaluator failure");
        require(interpreterError->message.find("incremental.ngc:1:1") != std::string::npos,
                "runtime evaluator failure should include its statement location");
    }

    void testProbeCommandAndBarrier() {
        ngc::Machine machine(UNIT);
        const auto commands = execute(machine, "G38.3 F5 Z-1\n");
        require(commands.size() == 1, "G38.3 should emit one probe command");
        const auto probe = std::get_if<ngc::ProbeMove>(&commands.front());
        require(probe != nullptr, "G38.3 should emit ProbeMove");
        require(probe->id() != 0, "probe command should have a nonzero ID");
        requireNear(probe->from().z, 0.0, "probe start position is incorrect");
        requireNear(probe->target().z, -1.0, "probe target position is incorrect");
        requireNear(probe->feed(), 5.0, "probe feedrate is incorrect");
        require(probe->stopOnContact(), "G38.3 should stop on contact");
        require(!probe->errorIfNotFound(), "G38.3 should not error when contact is not found");

        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::MachineRun);
        compileSession(session, "G38.3 F5 Z-1\nG1 X1\n");
        const auto command = session.next();
        const auto emitted = std::get_if<ngc::MachineCommand>(&command);
        require(emitted != nullptr && std::holds_alternative<ngc::ProbeMove>(*emitted), "session should emit ProbeMove before its barrier");
        const auto waiting = session.next();
        const auto probeBarrier = std::get_if<ngc::InterpreterWaitingForProbe>(&waiting);
        require(probeBarrier != nullptr, "session should wait for a probe result");
        require(session.blockMessages().size() == 1, "session must not evaluate beyond a probe barrier");
        const auto sessionProbe = std::get<ngc::ProbeMove>(*emitted);
        require(probeBarrier->commandId == sessionProbe.id(), "probe barrier should identify its command");
        session.provideProbeResult({ sessionProbe.id(), ngc::ProbeStatus::Triggered, sessionProbe.target(), sessionProbe.target() });
        requireNear(session.machine().memory().read(ngc::Var::PROBE_Z), -1.0, "probe result should update #5063");
        requireNear(session.machine().memory().read(ngc::Var::PROBE_SUCCESS), 1.0, "probe result should update #5070");
        require(std::holds_alternative<ngc::MachineCommand>(session.next()), "session should resume after receiving a probe result");
        requireCompleted(session, "session should complete after its probe result");
    }

    void testAutomaticToolChangeReachesProbeBarrier() {
        ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::MachineRun);
        session.machine().toolTable()=fixtureToolTable();
        session.setPrograms({
            { std::string(TOOL_CHANGE_FIXTURE), "fixture/tool_change.ngc" },
            { "T2 M6\n", "tool-change-test.ngc" },
        });
        session.compile([](const auto &callback) { callback(); });
        require(session.compiled(), "automatic tool-change program should compile");
        session.begin();

        const auto toolChangeSynchronization = session.nextWithBlocks(
            [](const auto &callback) { callback(); });
        require(std::holds_alternative<ngc::InterpreterWaitingForSynchronization>(toolChangeSynchronization),
                "M6 should synchronize before preparing or entering the tool-change subroutine");
        session.provideSynchronization();
        const auto toolChangeEvent = session.nextWithBlocks([](const auto &callback) { callback(); });
        const auto toolChangeBlock = std::get_if<ngc::InterpreterBlockLifecycle>(&toolChangeEvent);
        require(toolChangeBlock != nullptr && toolChangeBlock->phase == ngc::BlockLifecyclePhase::Entered
                    && toolChangeBlock->block.text == "T2 M6",
                "M6 block should be published before entering the tool-change subroutine");
        const auto spindleStopEvent =
            session.nextWithBlocks([](const auto &callback) { callback(); });
        const auto *spindleStopCommand =
            std::get_if<ngc::MachineCommand>(&spindleStopEvent);
        require(spindleStopCommand
                    && std::holds_alternative<ngc::SpindleStop>(*spindleStopCommand),
                "M6 should emit an intrinsic spindle stop before the tool-change routine");
        const auto spindleStopSynchronization =
            session.nextWithBlocks([](const auto &callback) { callback(); });
        require(std::holds_alternative<ngc::InterpreterWaitingForSynchronization>(
                    spindleStopSynchronization),
                "M6 should wait for its intrinsic spindle stop before calling the routine");
        session.provideSynchronization();

        const auto safeZ = nextLine(session, "tool change should retract to safe Z");
        requireNear(safeZ.to().z, -0.1, "tool-change safe Z should use parameter #5163");

        const auto probeXY = nextLine(session, "tool change should move over the probe");
        requireNear(probeXY.to().x, -13.940, "probe X should use parameter #5381");
        requireNear(probeXY.to().y, 2.895, "probe Y should use parameter #5382");

        nextLine(session, "tool change should move to its probe approach height");
        const auto probeEvent = session.next();
        const auto command = std::get_if<ngc::MachineCommand>(&probeEvent);
        require(command != nullptr, "tool change should emit a probe command");
        const auto probe = std::get_if<ngc::ProbeMove>(command);
        require(probe != nullptr, "tool change should emit ProbeMove");
        requireNear(probe->target().x, -13.940, "probe target X is incorrect");
        requireNear(probe->target().y, 2.895, "probe target Y is incorrect");
        requireNear(probe->target().z, -6.560, "probe target Z should use parameter #5383");
        requireNear(probe->feed(), 50.0, "fast probe feedrate is incorrect");
        require(std::holds_alternative<ngc::InterpreterWaitingForProbe>(session.next()), "tool change should stop at the probe barrier");
        session.provideProbeResult({ probe->id(), ngc::ProbeStatus::Triggered, probe->target(), probe->target() });

        const auto retract = nextLine(session, "tool change should retract after the fast probe");
        requireNear(retract.to().z, -6.310, "fast-probe retract distance is incorrect");

        const auto slowProbeEvent = session.next();
        const auto slowCommand = std::get_if<ngc::MachineCommand>(&slowProbeEvent);
        require(slowCommand != nullptr, "tool change should emit its slow probe command");
        const auto slowProbe = std::get_if<ngc::ProbeMove>(slowCommand);
        require(slowProbe != nullptr, "slow probe should be a ProbeMove");
        requireNear(slowProbe->feed(), 10.0, "slow probe feedrate is incorrect");
        require(std::holds_alternative<ngc::InterpreterWaitingForProbe>(session.next()), "tool change should wait for the slow probe result");
        session.provideProbeResult({ slowProbe->id(), ngc::ProbeStatus::Triggered, slowProbe->target(), slowProbe->target() });

        const auto finalRetract = nextLine(session, "tool change should retract to safe Z after probing");
        requireNear(finalRetract.to().z, -0.1, "final tool-change retract should use #5163");
        const auto restoredStop = session.next();
        const auto *restoredStopCommand =
            std::get_if<ngc::MachineCommand>(&restoredStop);
        require(restoredStopCommand
                    && std::holds_alternative<ngc::SpindleStop>(*restoredStopCommand),
                "tool-change modal restoration should leave the spindle stopped");
        requireCompleted(session, "dummy probe results should allow the tool-change program to finish");
    }

    void testSpscChannelIsBoundedAndOrdered() {
        ngc::SpscChannel<std::uint64_t, 4> bounded;
        require(bounded.tryPush(1) && bounded.tryPush(2) && bounded.tryPush(3) && bounded.tryPush(4),
                "SPSC channel should accept exactly its advertised capacity");
        require(!bounded.tryPush(5), "SPSC channel should report backpressure when full");
        std::uint64_t value = 0;
        require(bounded.tryPop(value) && value == 1, "SPSC channel should preserve FIFO order");

        ngc::SpscChannel<std::uint64_t, 64> channel;
        constexpr std::uint64_t COUNT = 100000;
        std::thread producer([&] {
            for(std::uint64_t i = 0; i < COUNT; ++i) while(!channel.tryPush(i)) std::this_thread::yield();
        });
        for(std::uint64_t expected = 0; expected < COUNT; ++expected) {
            while(!channel.tryPop(value)) std::this_thread::yield();
            require(value == expected, "SPSC channel should preserve cross-thread publication order");
        }
        producer.join();
    }

    void testOwningSpscChannelTransfersMoveOnlyValues() {
        ngc::OwningSpscChannel<std::unique_ptr<std::uint64_t>, 4> bounded;
        require(bounded.capacity() == 4, "owning SPSC must advertise its usable capacity");
        for(std::uint64_t value = 0; value < 4; ++value)
            require(bounded.tryPush(std::make_unique<std::uint64_t>(value)),
                    "owning SPSC should accept every advertised slot");
        auto retained = std::make_unique<std::uint64_t>(99);
        require(!bounded.tryPush(std::move(retained)), "owning SPSC must report full");
        require(retained && *retained == 99,
                "a failed owning SPSC push must preserve caller ownership");
        for(std::uint64_t value = 0; value < 4; ++value) {
            std::unique_ptr<std::uint64_t> popped;
            require(bounded.tryPop(popped) && popped && *popped == value,
                    "owning SPSC must preserve FIFO order");
            require(bounded.tryPush(std::make_unique<std::uint64_t>(value + 4)),
                    "owning SPSC should wrap without losing usable capacity");
        }
        for(std::uint64_t value = 4; value < 8; ++value) {
            std::unique_ptr<std::uint64_t> popped;
            require(bounded.tryPop(popped) && popped && *popped == value,
                    "owning SPSC wraparound order is incorrect");
        }
        require(bounded.empty(), "owning SPSC should be empty after draining");

        ngc::OwningSpscChannel<std::unique_ptr<std::uint64_t>, 64> threaded;
        constexpr std::uint64_t COUNT = 100000;
        std::jthread producer([&] {
            for(std::uint64_t value = 0; value < COUNT; ++value) {
                auto item = std::make_unique<std::uint64_t>(value);
                require(threaded.waitPush(std::move(item), [] { return false; }),
                        "blocking owning SPSC push should not be cancelled");
            }
        });
        for(std::uint64_t value = 0; value < COUNT; ++value) {
            std::unique_ptr<std::uint64_t> item;
            require(threaded.waitPop(item, [] { return false; }),
                    "blocking owning SPSC pop should not be cancelled");
            require(item && *item == value,
                    "threaded owning SPSC transfer must remain ordered and lossless");
        }

        ngc::OwningSpscChannel<std::unique_ptr<std::uint64_t>, 1> cancellationChannel;
        std::atomic<bool> cancelled = false;
        std::atomic<bool> consumerStarted = false;
        std::unique_ptr<std::uint64_t> cancellationValue;
        bool cancellationResult = false;
        std::thread waitingConsumer([&] {
            consumerStarted.store(true, std::memory_order_release);
            cancellationResult = cancellationChannel.waitPop(cancellationValue, [&] {
                return cancelled.load(std::memory_order_acquire);
            });
        });
        while(!consumerStarted.load(std::memory_order_acquire)) std::this_thread::yield();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        require(cancellationChannel.tryPush(std::make_unique<std::uint64_t>(42)),
                "owning SPSC cancellation regression should publish its terminal value");
        cancelled.store(true, std::memory_order_release);
        cancellationChannel.notifyAll();
        waitingConsumer.join();
        require(cancellationResult && cancellationValue && *cancellationValue == 42,
                "owning SPSC cancellation must not discard an already-published terminal value");
    }

    void testShortClusterSharedBoundary() {
        std::vector<ngc::PreparedCommandRecord> records;
        ngc::position_t previous{};
        for (std::size_t i = 1; i <= 129; ++i) {
            const auto x = static_cast<double>(i) * 0.004;
            const ngc::position_t next{x, 0.02 * std::sin(13 * x), 0.01 * std::sin(25 * x), 0, 0, 0};
            auto &record = records.emplace_back();
            record.id = i;
            record.command = ngc::MoveLine{previous, next, i == 32 ? 30.0 : 60.0};
            previous = next;
        }

        const auto left = ngc::prepareContinuousGeometry(std::span{records}.first(65), 0.005, {}, {},
            {.deferFinalRetainedSection = true});
        const auto start = *ngc::motionStart(records[64].command);
        const auto right = ngc::prepareContinuousGeometry(std::span{records}.subspan(64), 0.005, start, {},
            {.incomingReplacement = true});
        require(left.has_value(), left ? "" : left.error());
        require(right.has_value(), right ? "" : right.error());
        require(left->pieces.size() == 2 && right->pieces.size() == 2,
            "open short clusters should leave only the outer retained halves");
        const auto &a = left->pieces.back();
        const auto &b = right->pieces.front();
        require(a.shortEdgeCluster && b.shortEdgeCluster, "expected adjoining short-edge fits");
        require(a.replacedSourceIntervals.back().command == 65 && b.replacedSourceIntervals.front().command == 65,
            "the seam must reuse the same source entity");
        requireNear(a.replacedSourceIntervals.back().curveTo, b.replacedSourceIntervals.front().curveFrom,
            "the two halves must partition their shared source");
        require(a.activationStations.back().command == 65 && b.activationStations.front().command == 66,
            "shared source must activate only on its incoming side");
        require(std::ranges::any_of(a.splineKnotIntervals, [](const auto &interval) {
            return interval.programmedFeed == 0.5;
        }), "a sparse fit must retain an isolated slower feed");

        ngc::CurveEvaluationWorkspace workspace;
        const auto end = ngc::positionAtDistance(*a.curve, a.curveTo, workspace);
        const auto begin = ngc::positionAtDistance(*b.curve, b.curveFrom, workspace);
        require((end - begin).length() < 1e-11, "shared midpoint position mismatch");
        const auto leftTangent = ngc::tangentAtDistance(*a.curve, a.curveTo, workspace);
        const auto rightTangent = ngc::tangentAtDistance(*b.curve, b.curveFrom, workspace);
        require((leftTangent - rightTangent).length() < 1e-10, "shared midpoint tangent mismatch");
        const auto leftCurvature = ngc::curvatureAtDistance(*a.curve, a.curveTo, workspace);
        const auto rightCurvature = ngc::curvatureAtDistance(*b.curve, b.curveFrom, workspace);
        require((leftCurvature - rightCurvature).length() < 1e-9, "shared midpoint curvature mismatch");
    }

    void testIncrementalGeometryDefersAndDoesNotRebuildAnchorSection() {
        const auto lineRecord = [](const ngc::PreparedCommandId id,
                                   const ngc::position_t &from,
                                   const ngc::position_t &to) {
            ngc::PreparedCommandRecord record;
            record.id = id;
            record.command = ngc::MoveLine{from, to, 60.0};
            return record;
        };
        const std::array<ngc::PreparedCommandRecord, 3> records {
            lineRecord(1, {}, {1, 0, 0, 0, 0, 0}),
            lineRecord(2, {1, 0, 0, 0, 0, 0}, {1, 1, 0, 0, 0, 0}),
            lineRecord(3, {1, 1, 0, 0, 0, 0}, {2, 1, 0, 0, 0, 0}),
        };
        const ngc::GeometryPreparationEffort effort{
            .certifySourceTube = false,
            .generateSamples = true,
            .lengthTableIntervalsPerKnotSpan = 32,
            .splineVelocityLimits = {},
        };
        const ngc::ContinuousGeometryBoundaries rollingEnd{
            .deferFinalRetainedSection = true,
        };
        const auto first = ngc::prepareContinuousGeometry(
            std::span{records}.first(2), 0.01, {}, effort, rollingEnd);
        require(first.has_value(), first ? "" : first.error());
        require(first->pieces.size() == 2
                && first->pieces[0].kind == ngc::PreparedPieceKind::RetainedLineSection
                && first->pieces[1].kind == ngc::PreparedPieceKind::JunctionBlend,
                "an incremental window should prepare the retained prefix and incoming blend only");
        require(std::ranges::none_of(first->pieces, [](const auto &piece) {
            return piece.primaryCommand == 2
                && piece.kind == ngc::PreparedPieceKind::RetainedLineSection;
        }), "the deferred anchor retained section must not be constructed or sampled");

        const ngc::ContinuousGeometryBoundaries rollingMiddle{
            .incomingReplacement = true,
            .deferFinalRetainedSection = true,
        };
        const auto second = ngc::prepareContinuousGeometry(
            std::span{records}.subspan(1, 2), 0.01,
            ngc::position_t{1, 0, 0, 0, 0, 0}, effort, rollingMiddle);
        require(second.has_value(), second ? "" : second.error());
        require(second->pieces.size() == 2
                && second->pieces[0].primaryCommand == 2
                && second->pieces[0].kind == ngc::PreparedPieceKind::RetainedLineSection
                && second->pieces[1].kind == ngc::PreparedPieceKind::JunctionBlend,
                "the next window should prepare the previous anchor exactly when it becomes final");
        requireNear(second->pieces[0].curveFrom, 0.03,
                    "an incoming replacement should trim the retained anchor beginning by 3P");

        ngc::CurveEvaluationWorkspace workspace;
        const auto firstEnd = ngc::positionAtDistance(
            *first->pieces.back().curve, first->pieces.back().curveTo, workspace);
        const auto secondBeginning = ngc::positionAtDistance(
            *second->pieces.front().curve, second->pieces.front().curveFrom, workspace);
        require((firstEnd - secondBeginning).length() <= 1e-12,
                "incremental windows must meet at the ordinary adjacent-piece boundary");

        const ngc::ContinuousGeometryBoundaries finalBoundary{
            .incomingReplacement = true,
        };
        const auto final = ngc::prepareContinuousGeometry(
            std::span{records}.last(1), 0.01,
            ngc::position_t{1, 1, 0, 0, 0, 0}, effort, finalBoundary);
        require(final.has_value(), final ? "" : final.error());
        require(final->pieces.size() == 1
                && final->pieces.front().primaryCommand == 3
                && final->pieces.front().kind == ngc::PreparedPieceKind::RetainedLineSection,
                "the terminal flush should prepare the last deferred retained section once");
        const auto secondEnd = ngc::positionAtDistance(
            *second->pieces.back().curve, second->pieces.back().curveTo, workspace);
        const auto finalBeginning = ngc::positionAtDistance(
            *final->pieces.front().curve, final->pieces.front().curveFrom, workspace);
        require((secondEnd - finalBeginning).length() <= 1e-12,
                "the final deferred retained section must meet its incoming blend directly");
    }

    ngc::AxisPolynomialSpan linearSpan(const ngc::SpanId id, const double from, const double to,
                                       const double duration) {
        ngc::AxisPolynomialSpan span;
        span.id = id;
        span.duration = duration;
        span.inverseDuration = 1.0 / duration;
        span.inverseDurationSquared = span.inverseDuration * span.inverseDuration;
        span.inverseDurationCubed = span.inverseDurationSquared * span.inverseDuration;
        span.origin.x = from;
        span.coefficients[0].x = to - from;
        return span;
    }

    void testProgramControlsRequireFreshAcknowledgement() {
        ngc::SimulationExecutor executor(0.001);
        ngc::ExecutorDemandController demand(executor);
        ngc::PreparedGeometryForwardChannel forward;
        ngc::GeometryFeedbackChannel feedback;
        std::atomic<bool> cancelled = false;
        ngc::PreparedTrajectoryExecutionDriver driver(executor, demand, forward, feedback, cancelled);
        ngc::SessionCommandQueue commands;
        ngc::ProgramExecutionController controller(demand, driver, commands);
        require(driver.begin(7), "control fixture should begin");
        controller.begin(7);
        executor.serviceImmediate();
        const auto held = executor.currentSnapshot();
        require(commands.tryPush(ngc::FeedHold{}), "hold should queue");
        controller.service(held, false);
        require(!controller.paused(), "a prior held snapshot cannot acknowledge a new hold");
        executor.serviceImmediate();
        controller.service(executor.currentSnapshot(), false);
        require(controller.paused(), "an already stationary executor must acknowledge Feed Hold");
        require(commands.tryPush(ngc::Resume{}), "resume should queue");
        controller.service(executor.currentSnapshot(), false);
        executor.serviceImmediate();
        const auto beforeMotion = executor.currentSnapshot();
        controller.service(beforeMotion, false);

        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = 7;
        chunk.id = 11;
        chunk.branch = 21;
        require(chunk.normalMotion.push(linearSpan(100, 0.0, 1.0, 1.0))
                    && chunk.stopTail.push(linearSpan(101, 1.0, 1.0, 0.005)),
                "control fixture motion should fit");
        chunk.branchState.position.x = 1.0;
        chunk.stopState.position.x = 1.0;
        require(executor.tryPublish(chunk) == ngc::PublishResult::Published, "motion should publish");
        executor.advanceTick();
        require(executor.currentSnapshot().commanded.position.x > 0.0, "motion should have started");
        require(commands.tryPush(ngc::Stop{}), "stop should queue");
        controller.service(beforeMotion, false);
        require(controller.state() == ngc::ProgramExecutionState::Holding && demand.mode() == ngc::ExecutorDemandMode::Stop,
                "stale Held must not complete Stop or leave Run active");
        for (int i = 0; i < 5000 && controller.active(); ++i) {
            executor.advanceTick();
            controller.service(executor.currentSnapshot(), false);
        }
        require(controller.state() == ngc::ProgramExecutionState::StopComplete && controller.stoppedPosition(),
                "controlled stop must converge");
        const auto stopped = controller.stoppedPosition()->x;
        require(stopped > 0.0 && stopped < 1.0, "controlled stop must abandon the remaining motion");
        executor.advance(0.1);
        requireNear(executor.currentSnapshot().commanded.position.x, stopped, "motion must not continue after Stop");

        controller.finish();
        require(driver.begin(8), "completion fixture should begin");
        controller.begin(8);
        executor.serviceImmediate();
        const auto old = executor.currentSnapshot();
        require(forward.tryPush(std::make_unique<ngc::PreparedStreamMessage>(ngc::PreparedProgramEnd{8, 1})),
                "program end must fit");
        require(driver.pumpOne([](const auto &, const auto &, const auto &, const auto &, const auto) {}),
                "driver should process the end of the stream");
        controller.observeDriverState();
        controller.service(old, false);
        require(controller.active() && demand.mode() == ngc::ExecutorDemandMode::Idle,
                "a held snapshot preceding program end must not complete the epoch");
        executor.serviceImmediate();
        controller.service(executor.currentSnapshot(), false);
        require(controller.state() == ngc::ProgramExecutionState::Completed,
                "a fresh Idle acknowledgement should release completion");
    }

    void testDelayedSnapshotReaderSeesCompletedMotion() {
        ngc::SimulationExecutor executor(0.001);
        const auto submit = [&](const ngc::ControlRequest &request) {
            require(executor.trySubmit(request) == ngc::SubmitResult::Submitted,
                    "delayed snapshot reader setup should accept control");
            executor.serviceImmediate();
        };
        submit(ngc::ResetRequest{1, 7});
        submit(ngc::EnableRequest{2});

        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = 7;
        chunk.id = 11;
        chunk.branch = 21;
        require(chunk.normalMotion.push(linearSpan(100, 0.0, 1.0, 0.025))
                    && chunk.stopTail.push(linearSpan(101, 1.0, 1.0, 0.005)),
                "delayed snapshot reader plan should fit");
        chunk.branchState.position.x = 1.0;
        chunk.stopState.position.x = 1.0;
        require(executor.tryPublish(chunk) == ngc::PublishResult::Published,
                "delayed snapshot reader plan should publish");
        submit(ngc::StartRequest{3, chunk.epoch});

        // Simulate a reader descheduled until the entire batch has finished.
        for (int tick = 0; tick < 40; ++tick) {
            executor.advanceTick();
        }
        const auto finalState = executor.currentSnapshot();
        require(finalState.state == ngc::BackendState::Held, "executor should have reached its stop");
        requireNear(finalState.commanded.position.x, 1.0, "executor should have reached X1");

        ngc::ExecutionSnapshot observed;
        require(executor.tryTakeSnapshot(observed), "completed motion should publish a snapshot");
        while (executor.tryTakeSnapshot(observed)) { }
        requireNear(observed.commanded.position.x, finalState.commanded.position.x,
                    "draining snapshots after completion must recover the final planner origin");
        require(observed.state == finalState.state && observed.epoch == chunk.epoch,
                "the completed epoch should retain its held state");
    }

    void testMockMotionBackendUsesProductionTransportContract() {
        ngc::MockMotionBackend backend;
        ngc::PlanChunk invalid;
        require(backend.tryPublish(invalid) == ngc::PublishResult::Invalid,
                "backend should reject an incomplete trajectory chunk");

        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = 7;
        chunk.id = 11;
        chunk.branch = 21;
        require(chunk.normalMotion.push(linearSpan(100, 0.0, 1.0, 1.0)),
                "test normal span should fit in a chunk");
        auto stop = linearSpan(101, 1.0, 1.0, 0.25);
        require(chunk.stopTail.push(stop), "test stop tail should fit in a chunk");
        chunk.branchState.position.x = 1.0;
        chunk.stopState.position.x = 1.0;

        require(backend.tryPublish(chunk) == ngc::PublishResult::Published,
                "NRT should publish a validated chunk without invoking execution");
        require(backend.trySubmit(ngc::StartRequest { 1, 7 }) == ngc::SubmitResult::Submitted,
                "NRT should submit control through its independent SPSC channel");

        backend.advance(0.5);
        ngc::ExecutionSnapshot snapshot;
        require(backend.tryTakeSnapshot(snapshot), "mock backend should publish an observational snapshot");
        require(snapshot.state == ngc::BackendState::Running, "start request should place backend in running state");
        requireNear(snapshot.commanded.position.x, 0.5, "mock RT backend should evaluate the timed polynomial");

        backend.runUntilIdle();
        bool sawStopBranch = false;
        bool sawHeld = false;
        ngc::ExecutionEvent event;
        while(backend.tryTakeEvent(event)) {
            if(const auto *branch = std::get_if<ngc::BranchSelected>(&event)) {
                sawStopBranch = branch->choice == ngc::BranchChoice::Stop;
            }
            if(std::holds_alternative<ngc::BackendHeld>(event)) sawHeld = true;
        }
        require(sawStopBranch, "backend should irrevocably select its stop tail without a continuation");
        require(sawHeld, "backend should report held only after completing the stop tail");
        const auto trajectory = backend.trajectorySnapshot();
        require(trajectory.revision > 0 && trajectory.spans.size() == 2,
                "normal and stop-tail execution should retain backend-calculated position buffers");
        require(trajectory.spans.front().positions.size() >= 2,
                "mock diagnostics should retain backend-calculated positions");
        requireNear(trajectory.spans.front().positions.back().x, 1.0,
                    "mock diagnostics should end normal motion at its terminal position");
        require(trajectory.spans.back().stopTail,
                "mock diagnostics should distinguish the executed stop tail");
    }

    void testImmediateDrainFaultsWithStaleDescendants() {
        ngc::MockMotionBackend backend;
        require(backend.trySubmit(ngc::ResetRequest { 1, 6 }) == ngc::SubmitResult::Submitted,
                "stale-descendant test reset should publish");
        require(backend.trySubmit(ngc::StartRequest { 2, 6 }) == ngc::SubmitResult::Submitted,
                "stale-descendant test start should publish");
        backend.advance(0.0);
        ngc::ExecutionEvent event;
        while (backend.tryTakeEvent(event)) { }

        ngc::PlanChunk first;
        first.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        first.epoch = 6;
        first.id = 1;
        first.branch = 1;
        require(first.normalMotion.push(linearSpan(1, 0.0, 1.0, 0.01)),
                "stale-descendant lead motion should fit");
        require(first.stopTail.push(linearSpan(2, 1.0, 1.0, 1e-6)),
                "stale-descendant lead stop tail should fit");
        first.branchState.position.x = 1.0;
        first.stopState.position.x = 1.0;

        auto stale = first;
        stale.id = 2;
        stale.predecessorBranch = 999;
        stale.branch = 2;
        stale.normalMotion[0] = linearSpan(3, 1.0, 2.0, 0.01);
        stale.branchState.position.x = 2.0;
        stale.stopState.position.x = 2.0;
        require(stale.markers.push({ 200, 0, 0.0 }),
                "rejected stale-descendant marker should fit");

        auto staleBehindIt = stale;
        staleBehindIt.id = 3;
        staleBehindIt.predecessorBranch = 2;
        staleBehindIt.branch = 3;
        staleBehindIt.normalMotion[0] = linearSpan(4, 2.0, 3.0, 0.01);
        staleBehindIt.branchState.position.x = 3.0;
        staleBehindIt.stopState.position.x = 3.0;
        staleBehindIt.markers[0].id = 300;

        require(backend.tryPublish(first) == ngc::PublishResult::Published,
                "stale-descendant lead chunk should publish");
        require(backend.tryPublish(stale) == ngc::PublishResult::Published,
                "mismatched stale descendant should publish");
        require(backend.tryPublish(staleBehindIt) == ngc::PublishResult::Published,
                "a second stale descendant should queue behind the mismatched chunk");

        const auto started = std::chrono::steady_clock::now();
        backend.runUntilIdle();
        const auto elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - started).count();

        require(elapsed < 0.1,
                "immediate draining must not spin while held with stale queued descendants");
        bool rejectedStale = false;
        bool selectedStop = false;
        bool faulted = false;
        bool acceptedStale = false;
        bool emittedStaleMarker = false;
        while (backend.tryTakeEvent(event)) {
            if (const auto *rejected = std::get_if<ngc::ChunkRejected>(&event)) {
                rejectedStale = rejectedStale || rejected->chunk == stale.id;
            } else if (const auto *branch = std::get_if<ngc::BranchSelected>(&event)) {
                selectedStop = selectedStop || (branch->choice == ngc::BranchChoice::Stop
                    && branch->branch == first.branch);
            } else if (const auto *accepted = std::get_if<ngc::ChunkAccepted>(&event)) {
                acceptedStale = acceptedStale || accepted->chunk == stale.id
                    || accepted->chunk == staleBehindIt.id;
            } else if (const auto *marker = std::get_if<ngc::ExecutionMarkerReached>(&event)) {
                emittedStaleMarker = emittedStaleMarker || marker->marker == 200
                    || marker->marker == 300;
            } else if (const auto *fault = std::get_if<ngc::BackendFault>(&event)) {
                faulted = faulted
                    || fault->code
                        == ngc::PLAN_CONTINUATION_DISCONTINUITY_FAULT;
            }
        }
        require(rejectedStale && selectedStop && faulted,
                "a mismatched continuation should fault after its predecessor stop tail");
        require(!acceptedStale && !emittedStaleMarker,
                "stale descendants must not execute or emit presentation markers");

        ngc::ExecutionSnapshot snapshot;
        ngc::ExecutionSnapshot latest;
        while (backend.tryTakeSnapshot(snapshot)) {
            latest = snapshot;
        }
        require(latest.state == ngc::BackendState::Faulted
                    && latest.faultCode
                        == ngc::PLAN_CONTINUATION_DISCONTINUITY_FAULT
                    && latest.activeChunk == first.id
                    && latest.queuedExecutionItems == 0,
                "continuation fault should abandon every stale descendant");
        requireNear(latest.commanded.position.x, 1.0,
                    "immediate draining must stop at the lead chunk's proved stop state");
    }

    void testMockBackendEmitsOrderedInSpanExecutionMarkers() {
        ngc::MockMotionBackend backend;
        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = 8;
        chunk.id = 12;
        chunk.branch = 22;
        require(chunk.normalMotion.push(
                    linearSpan(110, 0.0, 1.0, 1.0))
                && chunk.normalMotion.push(
                    linearSpan(111, 1.0, 2.0, 1.0)),
                "execution-marker test normal spans should fit");
        auto stop = linearSpan(112, 2.0, 2.0, 1e-6);
        require(chunk.stopTail.push(stop),
                "execution-marker test stop tail should fit");
        chunk.branchState = ngc::executionSpanEnd(chunk.normalMotion[1]);
        chunk.stopState.position.x = 2.0;
        const std::array markers{
            ngc::ExecutionMarker{1, 0, 0.0},
            ngc::ExecutionMarker{2, 0, 0.25},
            ngc::ExecutionMarker{3, 0, 0.25},
            ngc::ExecutionMarker{4, 0, 1.0},
            ngc::ExecutionMarker{5, 1, 0.0},
            ngc::ExecutionMarker{6, 1, 0.75},
        };
        for (const auto &marker : markers) {
            require(chunk.markers.push(marker),
                    "execution marker should fit in its packet");
        }

        auto unordered = chunk;
        std::swap(unordered.markers[1], unordered.markers[4]);
        require(backend.tryPublish(unordered) == ngc::PublishResult::Invalid,
                "backend should reject unordered execution markers");
        require(backend.tryPublish(chunk) == ngc::PublishResult::Published,
                "backend should accept ordered in-span execution markers");
        require(backend.trySubmit(ngc::StartRequest{1, 8})
                    == ngc::SubmitResult::Submitted,
                "execution-marker test should submit start");

        const auto takeMarkers = [&] {
            std::vector<ngc::ExecutionMarkerReached> result;
            ngc::ExecutionEvent event;
            while (backend.tryTakeEvent(event)) {
                if (const auto *marker =
                        std::get_if<ngc::ExecutionMarkerReached>(&event)) {
                    result.push_back(*marker);
                }
            }
            return result;
        };

        backend.advanceTick(0.001, true);
        auto reached = takeMarkers();
        require(reached.size() == 1 && reached[0].marker == 1
                && reached[0].span == 110
                && reached[0].parameter == 0.0,
                "a parameter-zero marker should fire when its packet starts");

        backend.advanceTick(0.3, true);
        reached = takeMarkers();
        require(reached.size() == 2 && reached[0].marker == 2
                && reached[1].marker == 3,
                "coincident in-span markers should fire once in source order");

        backend.advanceTick(0.8, true);
        reached = takeMarkers();
        require(reached.size() == 2 && reached[0].marker == 4
                && reached[1].marker == 5
                && reached[0].span == 110
                && reached[1].span == 111,
                "one servo advance should preserve markers on both sides "
                "of a crossed span boundary");

        backend.advanceTick(0.65, true);
        reached = takeMarkers();
        require(reached.size() == 1 && reached[0].marker == 6
                && reached[0].span == 111,
                "an interior marker in the next span should fire at its "
                "normalized trajectory progress");
    }

    void testContinuousMarkerBoundPacketsExecuteWithoutIntermediateStops() {
        constexpr std::size_t COMMANDS = 600;
        constexpr std::size_t COMMANDS_PER_SOURCE = 200;
        const std::array points{
            ngc::position_t{},
            ngc::position_t{4.0, 0, 0, 0, 0, 0},
            ngc::position_t{8.0, 1.0, 0, 0, 0, 0},
            ngc::position_t{12.0, 0, 0, 0, 0, 0},
        };
        std::array<ngc::PreparedCommandRecord, 3> sourceCommands;
        for (std::size_t source = 0; source < sourceCommands.size(); ++source) {
            sourceCommands[source].id = source * COMMANDS_PER_SOURCE + 1;
            sourceCommands[source].command =
                ngc::MoveLine{points[source], points[source + 1], 2.0};
        }
        const auto prepared = ngc::prepareContinuousGeometry(
            sourceCommands, 0.01, points.front());
        require(prepared.has_value(), prepared ? "" : prepared.error());

        auto geometry = *prepared;
        geometry.commands.clear();
        geometry.commands.reserve(COMMANDS);
        for (std::size_t command = 1; command <= COMMANDS; ++command) {
            auto record =
                sourceCommands[(command - 1) / COMMANDS_PER_SOURCE];
            record.id = command;
            geometry.commands.push_back(std::move(record));
        }
        for (std::size_t source = 0; source < sourceCommands.size(); ++source) {
            const auto primary = source * COMMANDS_PER_SOURCE + 1;
            const auto retained = std::ranges::find_if(
                geometry.pieces, [&](const auto &piece) {
                    return piece.kind
                            == ngc::PreparedPieceKind::RetainedLineSection
                        && piece.primaryCommand == primary;
                });
            require(retained != geometry.pieces.end(),
                    "marker-bound packetization fixture should retain every "
                    "source line");
            retained->activationStations.reserve(COMMANDS_PER_SOURCE - 1);
            for (std::size_t offset = 1;
                    offset < COMMANDS_PER_SOURCE; ++offset) {
                retained->activationStations.push_back({
                    .command = primary + offset,
                    .curveDistance = retained->curveFrom + retained->length()
                        * static_cast<double>(offset)
                        / static_cast<double>(COMMANDS_PER_SOURCE),
                });
            }
        }

        const ngc::TrajectoryLimits limits{
            .pathAcceleration = 4.0,
            .rapidSpeed = 10.0,
            .arcChordTolerance = 0.0001,
            .pathJerk = 20.0,
            .axisVelocity = {2.0, 2.0, 2.0, 2.0, 2.0, 2.0},
            .axisAcceleration = {4.0, 4.0, 4.0, 4.0, 4.0, 4.0},
            .axisJerk = {20.0, 20.0, 20.0, 20.0, 20.0, 20.0},
            .axisPosition = {},
        };
        ngc::TrajectoryCompiler compiler(limits);
        compiler.reset(95, points.front());
        const auto planned = compiler.compileContinuous(geometry, 0.01);
        require(planned && *planned, planned ? "" : planned.error());
        auto normalSpans = std::size_t{0};
        for (const auto &chunk : (*planned)->chunks) {
            normalSpans += chunk.normalMotion.size;
        }
        const auto spanBoundPacketCount =
            (normalSpans + ngc::MAX_NORMAL_SPANS_PER_CHUNK - 1)
            / ngc::MAX_NORMAL_SPANS_PER_CHUNK;
        require((*planned)->chunks.size() > spanBoundPacketCount
                    && (*planned)->executionMarkers == COMMANDS,
                "dense prepared activations should force marker-bound "
                "continuous packetization");

        std::vector<ngc::ExecutionMarkerId> expectedMarkers;
        expectedMarkers.reserve(COMMANDS);
        for (std::size_t chunk = 0; chunk < (*planned)->chunks.size(); ++chunk) {
            const auto &packet = (*planned)->chunks[chunk];
            for (const auto &marker : packet.markers) {
                expectedMarkers.push_back(marker.id);
            }
            require(packet.markers.size
                        <= ngc::MAX_EXECUTION_MARKERS_PER_CHUNK,
                    "every continuous packet must respect marker capacity");
            if (chunk + 1 < (*planned)->chunks.size()) {
                const auto &continuation = (*planned)->chunks[chunk + 1];
                require(packet.stopTail.size > 0
                            && continuation.predecessorBranch == packet.branch,
                        "every moving intermediate packet must retain a stop "
                        "tail and dependent continuation");
                const auto continuationStart =
                    ngc::executionSpanStart(continuation.normalMotion[0]);
                require((packet.branchState.position
                            - continuationStart.position).length() < 1e-10
                            && (packet.branchState.velocity
                                - continuationStart.velocity).length() < 1e-10
                            && (packet.branchState.acceleration
                                - continuationStart.acceleration).length()
                                < 1e-9,
                        "continuous packet boundaries must preserve PVA");
            }
        }
        require(expectedMarkers.size() == COMMANDS,
                "packet marker arrays should retain every prepared activation");

        ngc::MockMotionBackend backend({}, limits);
        for (const auto &packet : (*planned)->chunks) {
            require(backend.tryPublish(packet)
                        == ngc::PublishResult::Published,
                    "mock backend should accept every dependent continuous "
                    "packet");
        }
        require(backend.trySubmit(ngc::StartRequest{
                    (*planned)->chunks.front().id,
                    (*planned)->chunks.front().epoch,
                }) == ngc::SubmitResult::Submitted,
                "marker-bound continuous execution should start");

        backend.runUntilIdle();
        std::vector<ngc::ExecutionMarkerId> reachedMarkers;
        auto intermediateStops = std::size_t{0};
        auto faults = std::size_t{0};
        ngc::ExecutionEvent event;
        while (backend.tryTakeEvent(event)) {
            if (const auto *marker =
                    std::get_if<ngc::ExecutionMarkerReached>(&event)) {
                reachedMarkers.push_back(marker->marker);
            } else if (const auto *branch =
                           std::get_if<ngc::BranchSelected>(&event);
                       branch && branch->choice == ngc::BranchChoice::Stop
                       && branch->branch
                           != (*planned)->chunks.back().branch) {
                ++intermediateStops;
            } else if (std::holds_alternative<ngc::BackendFault>(event)) {
                ++faults;
            }
        }

        require(reachedMarkers == expectedMarkers,
                "mock execution should emit every marker exactly once in "
                "prepared order across packet boundaries");
        require(intermediateStops == 0 && faults == 0,
                "dependent marker-bound packets should execute without an "
                "intermediate stop or backend fault");
    }

    void testMockBackendFeedHoldBrakesAlongActiveTrajectory() {
        ngc::TrajectoryLimits limits;
        limits.pathAcceleration = 4.0;
        limits.axisAcceleration = ngc::position_t { 4.0, 4.0, 4.0, 4.0, 4.0, 4.0 };
        ngc::MockMotionBackend backend(
            ngc::FeedHoldConfiguration { 2.0, 10.0 }, limits);

        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = 17;
        chunk.id = 31;
        chunk.branch = 41;
        require(chunk.normalMotion.push(linearSpan(201, 0.0, 10.0, 10.0)),
                "feed-hold test normal span should fit");
        auto stop = linearSpan(202, 10.0, 10.0, 1e-6);
        require(chunk.stopTail.push(stop), "feed-hold test stop tail should fit");
        chunk.branchState = ngc::executionSpanEnd(chunk.normalMotion[0]);
        chunk.stopState.position.x = 10.0;
        require(chunk.markers.push({7, 0, 0.2}),
                "feed-hold execution marker should fit");

        require(backend.tryPublish(chunk) == ngc::PublishResult::Published,
                "feed-hold test chunk should publish");
        require(backend.trySubmit(ngc::StartRequest { 1, 17 }) == ngc::SubmitResult::Submitted,
                "feed-hold test should submit start");
        backend.advanceTick(0.5, true);
        ngc::ExecutionSnapshot snapshot;
        while(backend.tryTakeSnapshot(snapshot)) { }
        const auto holdStart = snapshot.commanded;
        requireNear(holdStart.position.x, 0.5,
                    "feed hold should begin from the currently executed position");

        require(backend.trySubmit(ngc::FeedHoldRequest { 2 }) == ngc::SubmitResult::Submitted,
                "feed-hold request should fit in the control channel");
        bool sawHolding = false;
        bool sawVelocityReduction = false;
        for(int tick = 0; tick < 5000 && snapshot.state != ngc::BackendState::Held; ++tick) {
            backend.advanceTick(0.001, true);
            while(backend.tryTakeSnapshot(snapshot)) {
                sawHolding = sawHolding || snapshot.state == ngc::BackendState::Holding;
                sawVelocityReduction = sawVelocityReduction
                    || (snapshot.commanded.velocity.x > 0.0
                        && snapshot.commanded.velocity.x < holdStart.velocity.x - 1e-8);
                require(std::abs(snapshot.commanded.acceleration.x) <= 4.0 + 1e-8,
                        "feed hold should preserve the configured X acceleration limit");
                require(snapshot.executionRate >= -1e-12 && snapshot.executionRate <= 1.0 + 1e-12,
                        "feed-hold execution rate should remain bounded");
            }
        }
        require(sawHolding, "feed hold should expose a moving Holding state");
        require(sawVelocityReduction, "feed hold should reduce velocity before becoming held");
        require(snapshot.state == ngc::BackendState::Held,
                "feed hold should reach a stationary backend state");
        require(snapshot.commanded.position.x > holdStart.position.x
                && snapshot.commanded.position.x < 10.0,
                "feed hold should brake forward on normal motion before its branch");
        require(std::abs(snapshot.commanded.velocity.x) <= 1e-12
                && std::abs(snapshot.commanded.acceleration.x) <= 1e-12,
                "BackendHeld should publish zero velocity and acceleration");

        bool sawFeedHeld = false;
        bool selectedStopTail = false;
        bool markerReachedBeforeResume = false;
        ngc::ExecutionEvent event;
        while(backend.tryTakeEvent(event)) {
            if(const auto *held = std::get_if<ngc::BackendHeld>(&event))
                sawFeedHeld = held->reason == ngc::BackendHoldReason::FeedHold;
            if(const auto *branch = std::get_if<ngc::BranchSelected>(&event))
                selectedStopTail = branch->choice == ngc::BranchChoice::Stop;
            if (const auto *marker =
                    std::get_if<ngc::ExecutionMarkerReached>(&event)) {
                markerReachedBeforeResume =
                    markerReachedBeforeResume || marker->marker == 7;
            }
        }
        require(sawFeedHeld, "feed hold should identify its held-state reason");
        require(!selectedStopTail,
                "a feed hold completed inside normal motion should not select the stop tail");
        require(!markerReachedBeforeResume,
                "feed hold should not emit a marker beyond its held "
                "trajectory cursor");

        const auto heldPosition = snapshot.commanded.position.x;
        require(backend.trySubmit(ngc::ResumeRequest { 3, 17 }) == ngc::SubmitResult::Submitted,
                "held normal motion should accept a resume request");
        bool sawResumeAcceleration = false;
        bool resumeAccepted = false;
        auto markerReachCount = 0U;
        for(int tick = 0; tick < 5000
            && !(snapshot.state == ngc::BackendState::Running
                 && snapshot.executionRate >= 1.0 - 1e-10); ++tick) {
            backend.advanceTick(0.001, true);
            while(backend.tryTakeSnapshot(snapshot)) {
                sawResumeAcceleration = sawResumeAcceleration
                    || (snapshot.executionRate > 0.0
                        && snapshot.executionRate < 1.0
                        && snapshot.executionRateAcceleration > 0.0);
                require(snapshot.commanded.position.x + 1e-12 >= heldPosition,
                        "feed resume should continue from the held normal-motion cursor");
                require(std::abs(snapshot.commanded.acceleration.x) <= 4.0 + 1e-8,
                        "feed resume should preserve the configured X acceleration limit");
            }
            while(backend.tryTakeEvent(event)) {
                if(const auto *completed = std::get_if<ngc::RequestCompleted>(&event))
                    if(completed->request == 3) resumeAccepted = completed->succeeded;
                if (const auto *marker =
                        std::get_if<ngc::ExecutionMarkerReached>(&event)) {
                    if (marker->marker == 7) {
                        ++markerReachCount;
                    }
                }
            }
        }
        require(resumeAccepted, "backend should acknowledge feed resume");
        require(sawResumeAcceleration,
                "feed resume should accelerate through an intermediate execution rate");
        require(snapshot.state == ngc::BackendState::Running
                && snapshot.executionRate >= 1.0 - 1e-10,
                "feed resume should restore the normal execution rate");
        require(snapshot.commanded.position.x > heldPosition,
                "feed resume should advance along the retained normal branch");
        for (auto tick = 0; tick < 5000 && markerReachCount == 0; ++tick) {
            backend.advanceTick(0.001, true);
            while (backend.tryTakeEvent(event)) {
                if (const auto *marker =
                        std::get_if<ngc::ExecutionMarkerReached>(&event)) {
                    if (marker->marker == 7) {
                        ++markerReachCount;
                    }
                }
            }
        }
        require(markerReachCount == 1,
                "feed resume should emit a retained in-span marker exactly "
                "once when the trajectory cursor reaches it");

        const auto samples = backend.takeExecutedJerkSamples();
        require(std::ranges::any_of(samples, [](const auto &sample) {
                    return sample.feedHolding && sample.executionRate < 1.0;
                }),
                "mock servo telemetry should retain feed-hold execution-rate samples");
        require(std::ranges::any_of(samples, [](const auto &sample) {
                    return !sample.feedHolding && sample.executionRate > 0.0
                        && sample.executionRate < 1.0
                        && sample.executionRateAcceleration > 0.0;
                }),
                "mock servo telemetry should retain feed-resume acceleration samples");
    }

    void testMockBackendControlledStopBrakesAndCannotResume() {
        ngc::TrajectoryLimits limits;
        limits.pathAcceleration = 4.0;
        limits.axisAcceleration = ngc::position_t { 4.0, 4.0, 4.0, 4.0, 4.0, 4.0 };
        ngc::MockMotionBackend backend(
            ngc::FeedHoldConfiguration { 2.0, 10.0 }, limits);

        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = 27;
        chunk.id = 51;
        chunk.branch = 61;
        require(chunk.normalMotion.push(linearSpan(301, 0.0, 10.0, 10.0)),
                "controlled-stop normal span should fit");
        require(chunk.stopTail.push(linearSpan(302, 10.0, 10.0, 1e-6)),
                "controlled-stop tail should fit");
        chunk.branchState = ngc::executionSpanEnd(chunk.normalMotion[0]);
        chunk.stopState.position.x = 10.0;

        ngc::PlanChunk queued;
        queued.epoch = chunk.epoch;
        queued.id = 52;
        queued.predecessorBranch = chunk.branch;
        queued.branch = 62;
        require(queued.normalMotion.push(linearSpan(303, 10.0, 20.0, 10.0)),
                "controlled-stop queued span should fit");
        require(queued.stopTail.push(linearSpan(304, 20.0, 20.0, 1e-6)),
                "controlled-stop queued tail should fit");
        queued.branchState = ngc::executionSpanEnd(queued.normalMotion[0]);
        queued.stopState.position.x = 20.0;

        require(backend.tryPublish(chunk) == ngc::PublishResult::Published
                    && backend.tryPublish(queued) == ngc::PublishResult::Published,
                "controlled-stop horizon should publish");
        require(backend.trySubmit(ngc::StartRequest { 1, chunk.epoch })
                    == ngc::SubmitResult::Submitted,
                "controlled-stop test should submit start");
        backend.advanceTick(0.5, true);

        ngc::ExecutionSnapshot snapshot;
        while (backend.tryTakeSnapshot(snapshot)) { }
        const auto stopStart = snapshot.commanded;
        require(backend.trySubmit(ngc::ControlledStopRequest { 2 })
                    == ngc::SubmitResult::Submitted,
                "controlled-stop request should fit in the control channel");

        bool sawHolding = false;
        for (auto tick = 0; tick < 5000
             && snapshot.state != ngc::BackendState::Held; ++tick) {
            backend.advanceTick(0.001, true);
            while (backend.tryTakeSnapshot(snapshot)) {
                sawHolding = sawHolding
                    || snapshot.state == ngc::BackendState::Holding;
            }
        }
        require(sawHolding,
                "controlled stop should expose physical braking through Holding");
        require(snapshot.state == ngc::BackendState::Held,
                "controlled stop should finish in the stationary backend state");
        require(snapshot.commanded.position.x > stopStart.position.x
                    && snapshot.commanded.position.x < 10.0,
                "controlled stop should brake forward before the end of active motion");
        require(std::abs(snapshot.commanded.velocity.x) <= 1e-12
                    && std::abs(snapshot.commanded.acceleration.x) <= 1e-12,
                "controlled stop should publish rest before completion");
        require(snapshot.queuedExecutionItems == 0,
                "controlled stop should discard the unpublished execution horizon at rest");

        bool accepted = false;
        bool sawControlledStop = false;
        ngc::ExecutionEvent event;
        while (backend.tryTakeEvent(event)) {
            if (const auto *completed = std::get_if<ngc::RequestCompleted>(&event)) {
                if (completed->request == 2) {
                    accepted = completed->succeeded;
                }
            } else if (const auto *held = std::get_if<ngc::BackendHeld>(&event)) {
                sawControlledStop =
                    held->reason == ngc::BackendHoldReason::ControlledStop;
            }
        }
        require(accepted && sawControlledStop,
                "controlled stop should acknowledge its request and identify completion");

        require(backend.trySubmit(ngc::ResumeRequest { 3, chunk.epoch })
                    == ngc::SubmitResult::Submitted,
                "post-stop resume should fit for rejection testing");
        backend.advanceTick(0.0, true);
        bool resumeRejected = false;
        while (backend.tryTakeEvent(event)) {
            if (const auto *completed = std::get_if<ngc::RequestCompleted>(&event)) {
                if (completed->request == 3) {
                    resumeRejected = !completed->succeeded;
                }
            }
        }
        require(resumeRejected,
                "controlled stop should permanently reject resume for the abandoned epoch");
    }

    void testDriverFailureStopsAndAbortsBeforeBecomingTerminal() {
        ngc::TrajectoryLimits limits;
        limits.pathAcceleration = 4.0;
        limits.axisAcceleration =
            ngc::position_t { 4.0, 4.0, 4.0, 4.0, 4.0, 4.0 };
        ngc::MockMotionBackend backend(
            ngc::FeedHoldConfiguration { 2.0, 10.0 }, limits);
        ngc::PreparedGeometryForwardChannel forward;
        ngc::GeometryFeedbackChannel feedback;
        std::atomic<bool> cancelled { false };
        ngc::ExecutorDemandController demand(backend);
        ngc::PreparedTrajectoryExecutionDriver driver(
            backend, demand, forward, feedback, cancelled, limits);
        ngc::SessionCommandQueue commands;
        ngc::ProgramExecutionController controller(
            demand, driver, commands);
        constexpr ngc::EpochId epoch = 28;

        require(driver.begin(epoch),
                "failure-stop fixture should initialize the trajectory driver");
        controller.begin(epoch);
        backend.advanceTick(0.0, true);
        driver.serviceBackend([&](const ngc::ExecutionEvent &event) {
            controller.observeBackendEvent(event);
        });

        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = epoch;
        chunk.id = 61;
        chunk.branch = 71;
        require(chunk.normalMotion.push(
                    linearSpan(401, 0.0, 10.0, 10.0)),
                "failure-stop normal span should fit");
        require(chunk.stopTail.push(
                    linearSpan(402, 10.0, 10.0, 1e-6)),
                "failure-stop terminal span should fit");
        chunk.branchState.position.x = 10.0;
        chunk.stopState.position.x = 10.0;
        require(backend.tryPublish(chunk)
                    == ngc::PublishResult::Published,
                "failure-stop motion should publish");
        backend.advanceTick(0.25, true);

        ngc::ExecutionSnapshot snapshot;
        while (backend.tryTakeSnapshot(snapshot)) { }
        require(snapshot.state == ngc::BackendState::Running
                    && snapshot.commanded.velocity.x > 0.0,
                "failure-stop fixture should establish active motion");
        require(forward.tryPush(
                    std::make_unique<ngc::PreparedStreamMessage>(
                        ngc::PreparedFailure {
                            epoch, 1, "late prepared geometry failure",
                        })),
                "failure-stop fixture should publish its late driver error");
        require(!driver.pumpOne(
                    [](const auto &, const auto &, const auto &,
                       const auto &, const auto) { }),
                "a prepared failure should stop trajectory-driver pumping");
        controller.observeDriverState();
        require(controller.state() == ngc::ProgramExecutionState::Holding
                    && controller.error()
                        == "late prepared geometry failure",
                "a driver error should remain nonterminal while safety stopping");

        controller.service(snapshot, false);
        require(controller.state() == ngc::ProgramExecutionState::Holding,
                "requesting the controlled stop should remain nonterminal");

        auto sawControlledStop = false;
        auto waitedForSnapshot = false;
        for (auto tick = 0; tick < 5'000
             && controller.state() != ngc::ProgramExecutionState::Error;
             ++tick) {
            backend.advanceTick(0.001, true);
            while (backend.tryTakeSnapshot(snapshot)) { }
            driver.serviceBackend([&](const ngc::ExecutionEvent &event) {
                controller.observeBackendEvent(event);
                if (const auto *held =
                        std::get_if<ngc::BackendHeld>(&event)) {
                    if (held->reason
                        == ngc::BackendHoldReason::ControlledStop) {
                        sawControlledStop = true;
                        waitedForSnapshot = controller.state() == ngc::ProgramExecutionState::Holding;
                    }
                }
            });
            controller.service(snapshot, false);
        }

        require(sawControlledStop && waitedForSnapshot,
                "driver failure should terminalize only after reaching rest");
        require(controller.state() == ngc::ProgramExecutionState::Error
                    && controller.error()
                        == "late prepared geometry failure",
                "stationary demand completion should expose the preserved terminal error");
        require(snapshot.state == ngc::BackendState::Held
                    && snapshot.commanded.velocity.length() <= 1e-12
                    && snapshot.commanded.acceleration.length() <= 1e-12
                    && snapshot.queuedExecutionItems == 0,
                "terminal driver failure should leave no active backend motion");
    }

    void testMockBackendFeedHoldPausesAndResumesProbeApproach() {
        ngc::MockMotionBackend backend;
        const ngc::TriggeredMove probe {
            .epoch = 19,
            .id = 33,
            .branch = 43,
            .moveId = 53,
            .target = { 10.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
            .limits = {
                .velocity = { 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
                .acceleration = { 2.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
                .jerk = { 10.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
            },
            .input = 0,
            .condition = ngc::InputCondition::Active,
            .triggerRequired = false,
        };
        require(backend.tryPublish(probe) == ngc::PublishResult::Published,
                "probe feed-hold fixture should publish");
        require(backend.trySubmit(ngc::StartRequest { 7, 19 }) == ngc::SubmitResult::Submitted,
                "probe feed-hold fixture should start");
        backend.advanceTick(0.5, true);
        ngc::ExecutionSnapshot snapshot;
        while(backend.tryTakeSnapshot(snapshot)) { }
        require(snapshot.state == ngc::BackendState::Running
                && snapshot.commanded.velocity.x > 0.0,
                "probe approach should be moving before feed hold");

        require(backend.trySubmit(ngc::FeedHoldRequest { 8 }) == ngc::SubmitResult::Submitted,
                "moving probe approach should accept feed hold");
        for(int tick = 0; tick < 5000 && snapshot.state != ngc::BackendState::Held; ++tick) {
            backend.advanceTick(0.001, true);
            while(backend.tryTakeSnapshot(snapshot)) { }
        }
        require(snapshot.state == ngc::BackendState::Held
                && snapshot.commanded.velocity.length() <= 1e-12
                && snapshot.commanded.acceleration.length() <= 1e-12,
                "probe feed hold should reach a stationary held state");
        const auto heldPosition = snapshot.commanded.position.x;

        bool sawFeedHeld = false;
        bool completedProbe = false;
        bool selectedBranch = false;
        bool holdAccepted = false;
        ngc::ExecutionEvent event;
        while(backend.tryTakeEvent(event)) {
            if(const auto *held = std::get_if<ngc::BackendHeld>(&event))
                sawFeedHeld = held->reason == ngc::BackendHoldReason::FeedHold;
            completedProbe = completedProbe
                || std::holds_alternative<ngc::TriggeredMoveCompleted>(event);
            selectedBranch = selectedBranch || std::holds_alternative<ngc::BranchSelected>(event);
            if(const auto *completed = std::get_if<ngc::RequestCompleted>(&event))
                if(completed->request == 8) holdAccepted = completed->succeeded;
        }
        require(holdAccepted && sawFeedHeld && !completedProbe && !selectedBranch,
                std::format("holding a probe should retain it without reporting completion or a "
                            "branch (accepted={} held={} completed={} branch={} position={})",
                            holdAccepted, sawFeedHeld, completedProbe, selectedBranch,
                            snapshot.commanded.position.x));

        require(backend.trySubmit(ngc::ResumeRequest { 9, 19 }) == ngc::SubmitResult::Submitted,
                "held probe approach should accept resume");
        bool resumeAccepted = false;
        for(int tick = 0; tick < 5000
            && !(snapshot.state == ngc::BackendState::Running
                 && snapshot.commanded.velocity.x > 1e-4); ++tick) {
            backend.advanceTick(0.001, true);
            while(backend.tryTakeSnapshot(snapshot)) { }
            while(backend.tryTakeEvent(event))
                if(const auto *completed = std::get_if<ngc::RequestCompleted>(&event))
                    if(completed->request == 9) resumeAccepted = completed->succeeded;
        }
        require(resumeAccepted && snapshot.state == ngc::BackendState::Running
                && snapshot.commanded.velocity.x > 1e-4,
                "probe resume should generate a new moving approach from rest");
        require(snapshot.commanded.position.x >= heldPosition && snapshot.commanded.position.x < 10.0,
                "probe resume should continue toward the original target from its held position");
    }

    void testMockBackendProbeContactDuringFeedHoldStopIsDetected() {
        ngc::MockMotionBackend backend;
        const ngc::TriggeredMove probe {
            .epoch = 20,
            .id = 34,
            .branch = 44,
            .moveId = 54,
            .target = { 10.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
            .limits = {
                .velocity = { 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
                .acceleration = { 2.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
                .jerk = { 10.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
            },
            .input = 0,
            .condition = ngc::InputCondition::Active,
            .triggerRequired = true,
        };
        require(backend.tryPublish(probe) == ngc::PublishResult::Published,
                "feed-hold contact fixture should publish");
        require(backend.trySubmit(ngc::StartRequest { 10, 20 }) == ngc::SubmitResult::Submitted,
                "feed-hold contact fixture should start");
        backend.advanceTick(0.5, true);
        ngc::ExecutionSnapshot snapshot;
        while(backend.tryTakeSnapshot(snapshot)) { }
        require(snapshot.commanded.velocity.x > 0.0,
                "feed-hold contact fixture should be moving before hold");
        const auto contactPosition = snapshot.commanded.position.x + 0.01;
        require(backend.configureSyntheticInput(
                    probe.moveId, { contactPosition, 0.0, 0.0, 0.0, 0.0, 0.0 }),
                "feed-hold contact transition should fit");
        require(backend.trySubmit(ngc::FeedHoldRequest { 11 }) == ngc::SubmitResult::Submitted,
                "feed-hold contact request should fit");

        for(int tick = 0; tick < 5000 && snapshot.state != ngc::BackendState::Held; ++tick) {
            backend.advanceTick(0.001, true);
            while(backend.tryTakeSnapshot(snapshot)) { }
        }
        require(snapshot.state == ngc::BackendState::Held,
                "contact during feed-hold braking should finish in Held");

        bool holdAccepted = false;
        bool sawFeedHeld = false;
        bool selectedStop = false;
        std::optional<ngc::TriggeredMoveCompleted> completion;
        ngc::ExecutionEvent event;
        while(backend.tryTakeEvent(event)) {
            if(const auto *completed = std::get_if<ngc::RequestCompleted>(&event))
                if(completed->request == 11) holdAccepted = completed->succeeded;
            if(const auto *held = std::get_if<ngc::BackendHeld>(&event))
                sawFeedHeld = sawFeedHeld
                    || held->reason == ngc::BackendHoldReason::FeedHold;
            if(const auto *branch = std::get_if<ngc::BranchSelected>(&event))
                selectedStop = selectedStop || branch->choice == ngc::BranchChoice::Stop;
            if(const auto *triggered = std::get_if<ngc::TriggeredMoveCompleted>(&event))
                completion = *triggered;
        }
        require(holdAccepted, "probe feed hold should be accepted before contact");
        require(completion && completion->status == ngc::TriggeredMoveStatus::Triggered,
                "contact sampled during feed-hold braking should complete the probe as triggered");
        require(completion->triggerState.position.x + 1e-12 >= contactPosition
                && completion->triggerState.position.x <= contactPosition + 0.0011,
                "probe contact should latch at the first servo sample crossing the transition");
        require(selectedStop && !sawFeedHeld,
                "probe contact should supersede feed hold and complete through the probe branch");
    }

    void testMachineSessionManagerFeedHoldReachesPausedAtRest() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        ngc::MachineSessionManager worker(*configuration);
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        ngc::ToolTable tools;
        const std::vector<std::tuple<std::string, std::string>> program {
            { "G1 F60 G53 X10\n", "feed-hold-worker.ngc" },
        };
        require(worker.start(authority, program, tools, true),
                "feed-hold worker regression should start a program");

        auto snapshot = worker.snapshot();
        for(int attempt = 0; attempt < 10000
            && !(snapshot.status == ngc::SimulationStatus::Running
                 && snapshot.trajectoryBackendVelocity > 1e-4); ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Running
                && snapshot.trajectoryBackendVelocity > 1e-4,
                "feed-hold worker regression should observe active program motion");
        const auto holdStart = snapshot.machinePosition.x;
        require(worker.feedHold(authority),
                "active program motion should accept Feed Hold");

        snapshot = worker.snapshot();
        bool sawHolding = false;
        bool sawFeedHoldPending = snapshot.programOperation
            == ngc::ProgramOperationPresentation::FeedHoldPending;
        for(int attempt = 0; attempt < 10000
            && snapshot.status != ngc::SimulationStatus::Paused
            && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
            sawHolding = sawHolding || snapshot.status == ngc::SimulationStatus::Holding;
            sawFeedHoldPending = sawFeedHoldPending
                || snapshot.programOperation
                    == ngc::ProgramOperationPresentation::FeedHoldPending;
        }
        require(snapshot.status == ngc::SimulationStatus::Paused,
                std::format("feed hold should reach Paused rather than freezing or failing: {}",
                            snapshot.error));
        require(sawHolding, "the manager should expose Holding while the backend brakes");
        require(sawFeedHoldPending,
                "the manager should expose the feed-hold acknowledgement transition");
        require(snapshot.programOperation == ngc::ProgramOperationPresentation::Held,
                "a completed feed hold should expose the held operation state");
        require(snapshot.machinePosition.x > holdStart && snapshot.machinePosition.x < 10.0,
                "manager feed hold should stop forward on the active path");
        require(snapshot.trajectoryBackendVelocity <= 1e-10
                && snapshot.trajectoryBackendAcceleration <= 1e-10,
                "the manager should publish Paused only at rest");
        const auto heldPosition = snapshot.machinePosition.x;
        require(worker.resume(authority), "a completed feed hold should accept Resume");
        require(!worker.feedHold(authority),
                "a second feed hold should wait until resume restores normal execution rate");
        for(int attempt = 0; attempt < 10000
            && !(snapshot.status == ngc::SimulationStatus::Running
                 && snapshot.trajectoryBackendVelocity > 1e-4); ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Running
                && snapshot.trajectoryBackendVelocity > 1e-4,
                std::format("feed resume should return to moving Running state: {}",
                            snapshot.error));
        require(snapshot.machinePosition.x >= heldPosition && snapshot.machinePosition.x < 10.0,
                "feed resume should continue forward from the held path cursor");
        worker.stop(authority);
        worker.join();
    }

    void testMachineSessionManagerStopBrakesAndAbandonsProgram() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        ngc::MachineSessionManager worker(*configuration);
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        const std::vector<std::tuple<std::string, std::string>> program {
            { "G1 F60 G53 X10\n", "controlled-stop-worker.ngc" },
        };
        require(worker.start(authority, program, {}, true),
                "controlled-stop worker regression should start a program");

        auto snapshot = worker.snapshot();
        for (auto attempt = 0; attempt < 10000
             && !(snapshot.status == ngc::SimulationStatus::Running
                  && snapshot.trajectoryBackendVelocity > 1e-4); ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Running
                    && snapshot.trajectoryBackendVelocity > 1e-4,
                "controlled-stop worker regression should observe active motion");
        const auto stopStart = snapshot.machinePosition.x;

        worker.stop(authority);
        require(worker.snapshot().programOperation
                    == ngc::ProgramOperationPresentation::Stopping,
                "Stop should immediately expose the controlled-stop transition");
        bool sawHolding =
            worker.snapshot().status == ngc::SimulationStatus::Holding;
        for (auto attempt = 0; attempt < 10000
             && snapshot.status != ngc::SimulationStatus::Stopped
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
            sawHolding = sawHolding
                || snapshot.status == ngc::SimulationStatus::Holding;
        }
        require(sawHolding,
                "session Stop should expose constrained braking before completion");
        require(snapshot.status == ngc::SimulationStatus::Stopped,
                std::format("session Stop should abandon the program at rest: {}",
                            snapshot.error));
        require(snapshot.programOperation == ngc::ProgramOperationPresentation::Stopped,
                "a completed controlled Stop should retain its terminal operation outcome");
        require(snapshot.machinePosition.x > stopStart
                    && snapshot.machinePosition.x < 10.0,
                "session Stop should retain the physical braking position");
        require(snapshot.trajectoryBackendVelocity <= 1e-10
                    && snapshot.trajectoryBackendAcceleration <= 1e-10,
                "session Stop should publish Stopped only after reaching rest");
        require(!worker.resume(authority),
                "a stopped program epoch should not be resumable");

        const auto stoppedPosition = snapshot.machinePosition.x;
        require(worker.start(
                    authority, { { "G91 G1 F60 X1\n", "post-stop-worker.ngc" } }, {}, true),
                "the powered session should accept a new program after Stop");
        for (auto attempt = 0; attempt < 10000
             && snapshot.status != ngc::SimulationStatus::Completed
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Completed,
                std::format("post-stop program should complete normally: {}",
                            snapshot.error));
        require(snapshot.machinePosition.x >= stoppedPosition + 1.0 - 1e-8,
                std::format(
                    "a new program should continue from the retained stopped position: "
                    "stopped={} completed={}",
                    stoppedPosition, snapshot.machinePosition.x));
        worker.join();
    }

    void testMachineSessionManagerFeedHoldResumesProbeApproach() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        ngc::MachineSessionManager worker(*configuration);
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        ngc::ToolTable tools;
        const std::vector<std::tuple<std::string, std::string>> program {
            { "G38.3 F60 X10\n", "feed-hold-probe-worker.ngc" },
        };
        require(worker.start(authority, program, tools, true),
                "probe feed-hold worker regression should start");

        auto snapshot = worker.snapshot();
        for(int attempt = 0; attempt < 10000
            && !(snapshot.status == ngc::SimulationStatus::Running
                 && snapshot.trajectoryBackendVelocity > 1e-4); ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Running
                && snapshot.trajectoryBackendVelocity > 1e-4,
                std::format("probe approach should begin moving before feed hold: {}",
                            snapshot.error));
        require(snapshot.trajectoryBackendSpan == 0,
                "triggered probe motion should remain distinct from normal execution spans");
        const auto holdStart = snapshot.machinePosition.x;
        require(worker.feedHold(authority), "moving probe approach should accept Feed Hold");
        for(int attempt = 0; attempt < 10000
            && snapshot.status != ngc::SimulationStatus::Paused
            && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Paused,
                std::format("probe feed hold should reach Paused: {}", snapshot.error));
        require(snapshot.machinePosition.x >= holdStart && snapshot.machinePosition.x < 10.0,
                "probe feed hold should stop before the probe target");
        const auto heldPosition = snapshot.machinePosition.x;

        require(worker.resume(authority), "held probe approach should accept Resume");
        for(int attempt = 0; attempt < 10000
            && !(snapshot.status == ngc::SimulationStatus::Running
                 && snapshot.trajectoryBackendVelocity > 1e-4); ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Running
                && snapshot.trajectoryBackendVelocity > 1e-4,
                std::format("resumed probe approach should return to moving Running state: {}",
                            snapshot.error));
        require(snapshot.machinePosition.x >= heldPosition && snapshot.machinePosition.x < 10.0,
                "resumed probe should continue toward its original target");
        worker.stop(authority);
        worker.join();
    }

    void testMachineSessionManagerReconcilesEarlyProbeBeforeG64Motion() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        ngc::MachineSessionManager worker(*configuration);
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        ngc::ToolTable tools;
        // With no physical tool selected, this active offset places the
        // Simulation contact 0.5 units before the probe target.
        tools.set(1, {
            .number = 1,
            .x = 0.5,
            .y = 0.0,
            .z = 0.0,
            .a = 0.0,
            .b = 0.0,
            .c = 0.0,
            .diameter = 0.25,
            .comment = "early probe fixture",
        });
        require(worker.start(authority, {{
                    "G43 H1\n"
                    "G64 P0.01\n"
                    "G38.3 F60 X2\n"
                    "G1 X3\n",
                    "early-probe-g64-worker.ngc",
                }}, tools, true),
                "early-probe G64 regression should start");

        auto snapshot = worker.snapshot();
        for (int attempt = 0; attempt < 10000
             && snapshot.status != ngc::SimulationStatus::Completed
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Completed,
                std::format("G64 motion after an early probe should complete: {}",
                            snapshot.error));
        requireNear(snapshot.machinePosition.x, 3.5,
                    "G64 motion after an early probe stopped at the wrong machine position");
        worker.join();
    }

    void testMachineSessionManagerProbeContactSupersedesFeedHold() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        ngc::MachineSessionManager worker(*configuration);
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        ngc::ToolTable tools;
        const std::vector<std::tuple<std::string, std::string>> program {
            { "G38.3 F200 X13\n", "feed-hold-probe-contact-worker.ngc" },
        };
        require(worker.start(authority, program, tools, true),
                "probe-contact feed-hold worker regression should start");

        auto snapshot = worker.snapshot();
        for(int attempt = 0; attempt < 10000
            && !(snapshot.status == ngc::SimulationStatus::Running
                 && snapshot.machinePosition.x >= 12.85
                 && snapshot.trajectoryBackendVelocity > 1.0); ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Running
                && snapshot.machinePosition.x >= 12.85
                && snapshot.machinePosition.x < 13.0,
                std::format("probe should approach contact before the late feed hold: {}",
                            snapshot.error));
        require(worker.feedHold(authority), "late probe feed hold should be accepted");

        bool sawPaused = false;
        for(int attempt = 0; attempt < 10000
            && snapshot.status != ngc::SimulationStatus::Completed
            && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
            sawPaused = sawPaused || snapshot.status == ngc::SimulationStatus::Paused;
        }
        require(snapshot.status == ngc::SimulationStatus::Completed,
                std::format("probe contact during feed-hold braking should complete normally: {}",
                            snapshot.error));
        require(!sawPaused,
                "probe contact during feed-hold braking should supersede Paused/Resume state");
        worker.join();
    }

    void testJogControlUsesBoundedBackendTransport() {
        const ngc::JogTarget group {
            .type = ngc::JogTargetType::JointGroup,
            .axis = ngc::AxisId::Y,
            .joints = ngc::JointMask { (1U << 1U) | (1U << 2U) },
        };
        const ngc::StartContinuousJogRequest jog {
            .id = 41,
            .jog = 73,
            .target = group,
            .signedVelocity = -0.5,
            .limits = { .velocity = 1.0, .acceleration = 2.0, .jerk = 10.0 },
            .stopLimits = { .velocity = 1.0, .acceleration = 8.0, .jerk = 40.0 },
            .leaseTicks = 3,
        };
        const ngc::ControlRequest control = jog;
        const auto *transported = std::get_if<ngc::StartContinuousJogRequest>(&control);
        require(transported != nullptr && transported->target.joints == group.joints,
                "one bounded control request should retain the complete atomic joint group");

        ngc::MockMotionBackend backend;
        require(backend.trySubmit(ngc::ResetRequest { 1, 9 }) == ngc::SubmitResult::Submitted,
                "jog test reset should fit in the control channel");
        require(backend.trySubmit(ngc::EnableRequest { 2 }) == ngc::SubmitResult::Submitted,
                "jog test enable should fit in the control channel");
        backend.advance(0.0);
        ngc::ExecutionEvent event;
        while(backend.tryTakeEvent(event)) { }

        require(backend.trySubmit(control) == ngc::SubmitResult::Submitted,
                "jog control should use the existing bounded backend control channel");
        backend.advance(0.0);
        for(int tick = 0; tick < 3; ++tick) backend.advanceTick(0.001, true);
        backend.runUntilIdle(0.001);

        bool accepted = false;
        std::optional<ngc::JogStopped> stopped;
        while(backend.tryTakeEvent(event)) {
            if(const auto *completed = std::get_if<ngc::RequestCompleted>(&event))
                accepted = completed->request == jog.id && completed->succeeded;
            if(const auto *jogEvent = std::get_if<ngc::JogStopped>(&event)) stopped = *jogEvent;
        }
        require(accepted, "held mock backend should accept a valid grouped jog");
        require(stopped && stopped->reason == ngc::JogStopReason::LeaseExpired,
                "an unrenewed continuous jog must stop when its backend lease expires");
        require(stopped->jointState.position[1] < 0.0,
                "lease-protected jog should calculate motion before stopping");
        requireNear(stopped->jointState.position[1], stopped->jointState.position[2],
                    "one scalar grouped-jog profile must keep both gantry joints synchronized");
        requireNear(stopped->jointState.velocity[1], 0.0,
                    "lease expiration must finish with a constrained zero-velocity state");

        const ngc::StartIncrementalJogRequest incremental {
            .id = 42,
            .jog = 74,
            .target = group,
            .distance = 0.1,
            .velocity = 0.5,
            .limits = { .velocity = 1.0, .acceleration = 2.0, .jerk = 10.0 },
            .stopLimits = { .velocity = 1.0, .acceleration = 8.0, .jerk = 40.0 },
        };
        require(backend.trySubmit(incremental) == ngc::SubmitResult::Submitted,
                "incremental jog should use the same bounded control channel");
        backend.runUntilIdle(0.001);
        std::optional<ngc::JogStopped> incrementalStopped;
        while(backend.tryTakeEvent(event))
            if(const auto *jogEvent = std::get_if<ngc::JogStopped>(&event)) incrementalStopped = *jogEvent;
        require(incrementalStopped
                    && incrementalStopped->reason == ngc::JogStopReason::TargetReached,
                "incremental jog should report bounded target completion");
        requireNear(incrementalStopped->jointState.position[1],
                    stopped->jointState.position[1] + incremental.distance,
                    "incremental jog should move the requested group distance");

        auto heldJog = jog;
        heldJog.id = 43;
        heldJog.jog = 75;
        heldJog.signedVelocity = 0.5;
        heldJog.leaseTicks = 1000;
        require(backend.trySubmit(heldJog) == ngc::SubmitResult::Submitted,
                "second continuous jog should submit from held state");
        backend.advanceTick(0.01, true);
        require(backend.trySubmit(ngc::SetContinuousJogVelocityRequest {
                    44, heldJog.jog, -0.25 }) == ngc::SubmitResult::Submitted,
                "matching continuous-jog velocity update should use the bounded control channel");
        backend.advance(0.0);
        ngc::ExecutionSnapshot reversed;
        bool haveReversed = false;
        while(backend.tryTakeSnapshot(reversed)) { }
        for(int tick = 0; tick < 500; ++tick) {
            backend.advanceTick(0.001, true);
            while(backend.tryTakeSnapshot(reversed)) haveReversed = true;
        }
        require(haveReversed && reversed.commandedJoints.velocity[1] < 0.0,
                "velocity update should reverse the active stable-token jog through constrained motion");
        require(backend.trySubmit(ngc::StopJogRequest { 45, 999 }) == ngc::SubmitResult::Submitted,
                "stale-token stop should still traverse the bounded control channel");
        require(backend.trySubmit(ngc::StopJogRequest { 46, heldJog.jog }) == ngc::SubmitResult::Submitted,
                "matching stop should traverse the bounded control channel");
        backend.runUntilIdle(0.001);
        bool staleStopRejected = false;
        std::optional<ngc::JogStopped> requestedStop;
        while(backend.tryTakeEvent(event)) {
            if(const auto *completed = std::get_if<ngc::RequestCompleted>(&event))
                if(completed->request == 45) staleStopRejected = !completed->succeeded;
            if(const auto *jogEvent = std::get_if<ngc::JogStopped>(&event)) requestedStop = *jogEvent;
        }
        require(staleStopRejected, "a delayed token must not stop a newer jog");
        require(requestedStop && requestedStop->reason == ngc::JogStopReason::RequestedStop,
                "matching StopJog should produce a constrained requested stop");
    }

    ngc::position_t evaluateSpan(const ngc::AxisPolynomialSpan &span, const double u) {
        return ngc::evaluateExecutionPolynomial(span, u).state.position;
    }

    double spanAcceleration(const ngc::AxisPolynomialSpan &span, const double u) {
        return ngc::evaluateExecutionPolynomial(
            span, u).state.acceleration.length();
    }

    double spanJerk(const ngc::AxisPolynomialSpan &span) {
        return ngc::trajectory_detail::maximumPathJerk(span);
    }

    double spanAxisVelocity(const ngc::AxisPolynomialSpan &span,
                            const double ngc::position_t::*component) {
        return ngc::trajectory_detail::maximumAxisVelocity(span, component);
    }

    double spanAxisAcceleration(const ngc::AxisPolynomialSpan &span,
                                const double ngc::position_t::*component) {
        return ngc::trajectory_detail::maximumAxisAcceleration(
            span, component);
    }

    double spanAxisJerk(const ngc::AxisPolynomialSpan &span,
                        const double ngc::position_t::*component) {
        return ngc::trajectory_detail::maximumAxisJerk(span, component);
    }

    void requireAxisLimits(const ngc::PlanChunk &chunk, const double ngc::position_t::*component,
                           const double velocity, const double acceleration, const double jerk,
                           const std::string_view context) {
        for(const auto &span : chunk.normalMotion) {
            require(spanAxisVelocity(span, component) <= velocity + 1e-8,
                    std::format("{} should respect axis velocity", context));
            require(spanAxisAcceleration(span, component) <= acceleration + 1e-8,
                    std::format("{} should respect axis acceleration", context));
            require(spanAxisJerk(span, component) <= jerk + 1e-8,
                    std::format("{} should respect axis jerk", context));
        }
    }

    void testExactStopPlannerCompilesLinesAndArcs() {
        constexpr double ACCELERATION = 4.0;
        constexpr double JERK = 8.0;
        ngc::TrajectoryCompiler planner({
            .pathAcceleration = ACCELERATION,
            .rapidSpeed = 120.0,
            .arcChordTolerance = 0.0001,
            .pathJerk = JERK,
            .axisPosition = {},
        });
        planner.reset(9);

        const auto line = planner.compile(ngc::MoveLine { {}, { 2, 0, 0, 0, 0, 0 }, 60.0 });
        require(line.has_value(), line ? "" : line.error());
        const auto lineTimeLaw=ngc::totalTimeLawCalls(planner.lastTimeLawDiagnostics());
        require(lineTimeLaw.calls==1&&lineTimeLaw.successes==1&&lineTimeLaw.failures==0
                    &&lineTimeLaw.solverCalls==1&&lineTimeLaw.cacheHits==0
                    &&planner.lastTimeLawDiagnostics().exactStop.calls==1,
                "exact-stop line should report its successful scalar Ruckig solve");
        require(line->normalMotion.size >= 2, "exact-stop line should contain acceleration and deceleration spans");
        requireNear(evaluateSpan(line->normalMotion[0], 0.0).x, 0.0,
                    "compiled line should begin at the canonical start");
        requireNear(evaluateSpan(line->normalMotion[line->normalMotion.size-1], 1.0).x, 2.0,
                    "compiled line should end at the canonical endpoint");
        requireNear(line->normalMotion[0].coefficients[0].x, 0.0,
                    "exact-stop line should start at zero velocity");
        requireNear(ngc::executionSpanEnd(
                        line->normalMotion[line->normalMotion.size - 1])
                        .velocity.x,
                    0.0,
                    "exact-stop line should finish at zero velocity");
        for(const auto &span : line->normalMotion) {
            require(spanAcceleration(span, 0.0) <= ACCELERATION + 1e-8,
                    "compiled line should respect acceleration at its span start");
            require(spanAcceleration(span, 1.0) <= ACCELERATION + 1e-8,
                    "compiled line should respect acceleration at its span end");
            require(spanJerk(span) <= JERK + 1e-8,
                    "compiled line should respect the configured jerk limit");
        }
        for(std::size_t i = 1; i < line->normalMotion.size; ++i) {
            const auto &previous = line->normalMotion[i-1];
            const auto &current = line->normalMotion[i];
            const auto previousEndAcceleration =
                ngc::executionSpanEnd(previous).acceleration.x;
            const auto currentStartAcceleration =
                ngc::executionSpanStart(current).acceleration.x;
            requireNear(previousEndAcceleration, currentStartAcceleration,
                        "Ruckig phases should have continuous acceleration");
        }

        const auto arc = planner.compile(ngc::MoveArc {
            { 2, 0, 0, 0, 0, 0 }, { 1, 1, 0, 0, 0, 0 }, { 1, 0, 0 }, { 0, 0, 1 }, 60.0 });
        require(arc.has_value(), arc ? "" : arc.error());
        require(arc->normalMotion.size > 2, "arc should be adaptively represented by multiple polynomial spans");
        const auto arcStart = evaluateSpan(arc->normalMotion[0], 0.0);
        const auto arcEnd = evaluateSpan(arc->normalMotion[arc->normalMotion.size-1], 1.0);
        requireNear(arcStart.x, 2.0, "compiled arc should preserve its start X");
        requireNear(arcStart.y, 0.0, "compiled arc should preserve its start Y");
        requireNear(arcEnd.x, 1.0, "compiled arc should preserve its endpoint X");
        requireNear(arcEnd.y, 1.0, "compiled arc should preserve its endpoint Y");
        requireNear(arc->normalMotion[0].coefficients[0].x, 0.0,
                    "exact-stop arc should begin at zero velocity");
        const auto arcTerminal = ngc::executionSpanEnd(
            arc->normalMotion[arc->normalMotion.size - 1]);
        requireNear(arcTerminal.velocity.x, 0.0,
                    "exact-stop arc should end with zero X velocity");
        requireNear(arcTerminal.velocity.y, 0.0,
                    "exact-stop arc should end with zero Y velocity");
        for(const auto &span : arc->normalMotion) {
            require(spanAcceleration(span, 0.0) <= ACCELERATION + 1e-8,
                    "compiled arc should respect acceleration at its span start");
            require(spanAcceleration(span, 1.0) <= ACCELERATION + 1e-8,
                    "compiled arc should respect acceleration at its span end");
            require(spanJerk(span) <= JERK + 1e-8,
                    "compiled arc should respect the configured jerk limit");
        }

        ngc::TrajectoryCompiler instantaneous({
            .pathAcceleration = std::numeric_limits<double>::infinity(),
            .rapidSpeed = 120.0,
            .arcChordTolerance = 0.0001,
            .axisPosition = {},
        });
        instantaneous.reset(10);
        const auto constantSpeed = instantaneous.compile(
            ngc::MoveLine { {}, { 2, 0, 0, 0, 0, 0 }, 60.0 });
        require(constantSpeed.has_value(), constantSpeed ? "" : constantSpeed.error());
        require(constantSpeed->normalMotion.size == 1,
                "infinite acceleration should compile a line into one constant-speed span");
        requireNear(constantSpeed->normalMotion[0].coefficients[2].x, 0.0,
                    "constant-speed line should have no cubic position term");
        requireNear(constantSpeed->normalMotion[0].coefficients[1].x, 0.0,
                    "constant-speed line should have no quadratic position term");
        requireNear(constantSpeed->normalMotion[0].duration, 2.0,
                    "constant-speed line duration should be distance divided by feed");
    }

    void testIndependentTailRejectsFeasibleOnPathStop() {
        ngc::TrajectoryLimits limits;
        limits.pathAcceleration = 4.0;
        limits.pathJerk = 20.0;
        limits.axisPosition.maximum.x = 1.31;

        ngc::MotionState boundary{};
        boundary.position.x = 1.0;
        boundary.velocity.x = 1.0;
        ngc::position_t end{};
        end.x = 1.30;
        const auto line = [](const ngc::position_t from, const ngc::position_t to) {
            std::array<ngc::PreparedCommandRecord, 1> commands{};
            commands.front().id = 1;
            commands.front().command = ngc::MoveLine{from, to, 120.0};
            auto geometry = ngc::prepareContinuousGeometry(commands, 0.01, from);
            require(geometry.has_value(), geometry ? "" : geometry.error());

            return std::move(*geometry);
        };

        ngc::TrajectoryCompiler compiler(limits);
        compiler.reset(1, boundary.position);
        const auto suffix = compiler.compileContinuous(line(boundary.position, end), 0.01, boundary);
        require(suffix && *suffix, suffix ? "missing on-path stop" : suffix.error());
        const auto &rest = (*suffix)->chunks.back().branchState;
        requireNear(rest.position.x, end.x, "on-path stop missed its endpoint");
        require(rest.velocity.length() == 0 && rest.acceleration.length() == 0, "on-path stop did not reach rest");

        const auto prefix = line({}, boundary.position);
        compiler.reset(2);
        const auto rejected = compiler.compileContinuous(prefix, 0.01, std::nullopt, boundary);
        require(!rejected && rejected.error().contains("stop-tail") && rejected.error().contains("axis X"),
                rejected ? "infeasible independent tail was accepted" : rejected.error());

        limits.axisPosition.maximum.x = 2.0;
        ngc::TrajectoryCompiler reference(limits);
        reference.reset(3);
        const auto accepted = reference.compileContinuous(prefix, 0.01, std::nullopt, boundary);
        require(accepted && *accepted, accepted ? "missing reference prefix" : accepted.error());
        require((*accepted)->chunks.back().stopState.position.x > 1.31, "reference independent tail should exceed X travel");
    }

    void testTrajectoryCompilerRejectsAxisPositionLimitViolations() {
        ngc::TrajectoryLimits limits;
        limits.axisPosition.minimum.x = -1.0;
        limits.axisPosition.maximum.x = 1.0;
        ngc::TrajectoryCompiler compiler(limits);
        compiler.reset(1);

        const auto accepted = compiler.compile(
            ngc::MoveLine{{}, {1.0, 0, 0, 0, 0, 0}, 60.0});
        require(accepted.has_value(),
                accepted ? "" : accepted.error());

        compiler.reset(2);
        const auto rejected = compiler.compile(
            ngc::MoveLine{{}, {1.1, 0, 0, 0, 0, 0}, 60.0});
        require(!rejected.has_value()
                    && rejected.error().contains("axis X")
                    && rejected.error().contains("outside"),
                "the frontend compiler accepted an out-of-range line");

        ngc::AxisPolynomialSpan interior;
        interior.degree = ngc::ExecutionPolynomialDegree::Quintic;
        interior.coefficients[0].x = 4.0;
        interior.coefficients[1].x = -4.0;
        const auto range = ngc::trajectory_detail::axisPositionRange(
            interior, &ngc::position_t::x);
        requireNear(range.minimum, 0.0,
                    "position-range validation lost the polynomial endpoints");
        requireNear(range.maximum, 1.0,
                    "position-range validation missed an interior extremum");

        const ngc::ProbeMove probe {
            1, {}, {1.1, 0, 0, 0, 0, 0}, 60.0, true, false,
        };
        const auto rejectedProbe = compiler.compileTriggeredMove(probe);
        require(!rejectedProbe.has_value()
                    && rejectedProbe.error().contains("triggered-move target")
                    && rejectedProbe.error().contains("axis X"),
                "the frontend compiler accepted an out-of-range probe target");
    }

    void testExactStopPlannerEnforcesIndependentAxisLimits() {
        constexpr auto infinity = std::numeric_limits<double>::infinity();
        ngc::TrajectoryCompiler planner({
            .pathAcceleration = infinity,
            .rapidSpeed = 600.0,
            .arcChordTolerance = 0.0001,
            .pathJerk = infinity,
            .axisVelocity = { 0.25, 0.5, infinity, 0.1, infinity, infinity },
            .axisAcceleration = { 0.5, 1.0, infinity, 0.2, infinity, infinity },
            .axisJerk = { 2.0, 4.0, infinity, 0.5, infinity, infinity },
            .axisPosition = {},
        });
        planner.reset(11);

        const ngc::position_t diagonalEnd { 1, 1, 0, 1, 0, 0 };
        const auto diagonal = planner.compile(ngc::MoveLine { {}, diagonalEnd, 600.0 });
        require(diagonal.has_value(), diagonal ? "" : diagonal.error());
        requireAxisLimits(*diagonal, &ngc::position_t::x, 0.25, 0.5, 2.0, "diagonal X");
        requireAxisLimits(*diagonal, &ngc::position_t::y, 0.5, 1.0, 4.0, "diagonal Y");
        requireAxisLimits(*diagonal, &ngc::position_t::a, 0.1, 0.2, 0.5, "diagonal A");

        auto rapidEnd = diagonalEnd;
        rapidEnd.x += 1.0;
        const auto rapid = planner.compile(ngc::MoveLine { diagonalEnd, rapidEnd, -1.0 });
        require(rapid.has_value(), rapid ? "" : rapid.error());
        requireAxisLimits(*rapid, &ngc::position_t::x, 0.25, 0.5, 2.0, "rapid X");

        ngc::TrajectoryCompiler arcPlanner({
            .pathAcceleration = infinity,
            .rapidSpeed = 600.0,
            .arcChordTolerance = 0.0001,
            .pathJerk = infinity,
            .axisVelocity = { 0.2, 0.35, infinity, infinity, infinity, infinity },
            .axisAcceleration = { 0.3, 0.6, infinity, infinity, infinity, infinity },
            .axisJerk = { 2.0, 3.0, infinity, infinity, infinity, infinity },
            .axisPosition = {},
        });
        const ngc::position_t arcStart { 1, 0, 0, 0, 0, 0 };
        arcPlanner.reset(12, arcStart);
        const auto arc = arcPlanner.compile(ngc::MoveArc {
            arcStart, { 0, 1, 0, 0, 0, 0 }, {}, { 0, 0, 1 }, 600.0 });
        require(arc.has_value(), arc ? "" : arc.error());
        requireAxisLimits(*arc, &ngc::position_t::x, 0.2, 0.3, 2.0, "arc X");
        requireAxisLimits(*arc, &ngc::position_t::y, 0.35, 0.6, 3.0, "arc Y");
    }

    void testMockBackendAdvancesOneFixedServoTick() {
        ngc::MockMotionBackend backend;
        ngc::PlanChunk chunk;
        chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
        chunk.epoch = 31;
        chunk.id = 1;
        chunk.branch = 1;
        require(chunk.normalMotion.push(linearSpan(1,0.0,1.0,0.01)),
                "fixed-tick test motion should fit in its chunk");
        require(chunk.stopTail.push(linearSpan(2, 1.0, 1.0, 1e-6)),
                "fixed-tick test stop tail should fit in its chunk");
        chunk.branchState = ngc::executionSpanEnd(chunk.normalMotion[0]);
        chunk.stopState.position.x = 1.0;
        require(backend.tryPublish(chunk) == ngc::PublishResult::Published,
                "fixed-tick test chunk should publish");
        ngc::PlanChunk continuation;
        continuation.epoch=31;
        continuation.id=2;
        continuation.predecessorBranch=1;
        continuation.branch=2;
        require(continuation.normalMotion.push(linearSpan(3,1.0,3.0,0.02)),
                "fixed-tick continuation should fit in its chunk");
        require(continuation.stopTail.push(linearSpan(4,3.0,3.0,0.005)),
                "fixed-tick continuation stop tail should fit in its chunk");
        continuation.branchState =
            ngc::executionSpanEnd(continuation.normalMotion[0]);
        continuation.stopState.position.x=3.0;
        require(backend.tryPublish(continuation)==ngc::PublishResult::Published,
                "fixed-tick continuation should publish");
        require(backend.trySubmit(ngc::StartRequest { 1, 31 }) == ngc::SubmitResult::Submitted,
                "fixed-tick test backend should start");

        backend.advanceTick(0.001, true);
        ngc::ExecutionSnapshot snapshot;
        while(backend.tryTakeSnapshot(snapshot)) { }
        requireNear(snapshot.commanded.position.x, 0.1,
                    "one 1 ms servo tick should advance one tenth of a 10 ms linear span");
        requireNear(snapshot.activeNormalMotionRemainingSeconds,0.009,
                    "backend status should report the active normal-motion remainder");
        requireNear(snapshot.queuedNormalMotionSeconds,0.02,
                    "backend status should report queued normal-motion time");
        requireNear(snapshot.committedNormalMotionSeconds,0.029,
                    "backend status should sum active and queued normal-motion time");
        requireNear(snapshot.stopBranchRemainingSeconds,1e-6,
                    "backend status should report stop-branch time separately");
        require(snapshot.queuedExecutionItems==1,
                "backend status should report one queued continuation");

        for(int tick = 0; tick < 9; ++tick) backend.advanceTick(0.001, tick == 8);
        while(backend.tryTakeSnapshot(snapshot)) { }
        requireNear(snapshot.commanded.position.x, 1.0,
                    "ten fixed servo ticks should complete the 10 ms span exactly");
        requireNear(snapshot.activeNormalMotionRemainingSeconds,0.02,
                    "continuation activation should transfer queued time to active time");
        requireNear(snapshot.queuedNormalMotionSeconds,0.0,
                    "continuation activation should remove its time from the queue");
        requireNear(snapshot.committedNormalMotionSeconds,0.02,
                    "committed time should remain continuous across a packet boundary");
        require(snapshot.queuedExecutionItems==0,
                "continuation activation should decrement the queued item count");

        ngc::MockMotionBackend jerkBackend;
        ngc::PlanChunk jerkChunk;
        jerkChunk.epoch=32;
        jerkChunk.id=2;
        jerkChunk.branch=2;
        ngc::AxisPolynomialSpan cubic;
        cubic.id=3;
        cubic.duration=1.0;
        cubic.inverseDuration=1.0;
        cubic.inverseDurationSquared=1.0;
        cubic.inverseDurationCubed=1.0;
        cubic.coefficients[2].x = 1.0;
        require(jerkChunk.normalMotion.push(cubic),
                "jerk telemetry cubic should fit in its chunk");
        require(jerkChunk.stopTail.push(linearSpan(4,1.0,1.0,1e-6)),
                "jerk telemetry stop tail should fit in its chunk");
        jerkChunk.branchState = ngc::executionSpanEnd(cubic);
        jerkChunk.stopState.position.x=1.0;
        require(jerkBackend.tryPublish(jerkChunk)==ngc::PublishResult::Published,
                "jerk telemetry chunk should publish");
        require(jerkBackend.trySubmit(ngc::StartRequest{2,32})==ngc::SubmitResult::Submitted,
                "jerk telemetry backend should start");
        jerkBackend.advanceTick(0.1,true);
        requireNear(jerkBackend.currentProgramJerkMagnitude(),6.0,
                    "mock presentation telemetry should report analytic active-span jerk");
        const auto jerkSamples=jerkBackend.takeExecutedJerkSamples();
        require(jerkSamples.size()==100,
                std::format("mock jerk diagnostics should retain every calculated servo position (got {})",
                            jerkSamples.size()));
        requireNear(jerkSamples.back().position.x,0.001,
                    "mock jerk diagnostic should use the backend-calculated position");
        requireNear(jerkSamples.front().magnitude,6.0,
                    "mock jerk diagnostic should retain the active cubic jerk");
        require(jerkBackend.takeExecutedJerkSamples().empty(),
                "taking mock jerk diagnostics should consume the incremental samples");
    }

    void testPreparedArcJunctionMatchesSourceCurvature() {
        constexpr double RADIUS=0.05;
        const ngc::position_t first{RADIUS,0,0,0,0,0};
        const ngc::position_t junction{0,RADIUS,0,0,0,0};
        const ngc::position_t last{-RADIUS,0,0,0,0,0};
        const auto arcRecord=[](const ngc::PreparedCommandId id,
                                const ngc::position_t &from,
                                const ngc::position_t &to) {
            ngc::PreparedCommandRecord record;
            record.id=id;
            record.command=ngc::MoveArc{from,to,{0,0,0},{0,0,1},60.0};
            return record;
        };
        const std::array<ngc::PreparedCommandRecord,2> records{
            arcRecord(1,first,junction),arcRecord(2,junction,last),
        };
        const auto prepared=ngc::prepareContinuousGeometry(records,0.1,first);
        require(prepared.has_value(),prepared?"":prepared.error());
        require(prepared->pieces.size()==3
                    &&prepared->pieces[0].kind==ngc::PreparedPieceKind::RetainedArcSection
                    &&prepared->pieces[1].kind==ngc::PreparedPieceKind::JunctionBlend
                    &&prepared->pieces[2].kind==ngc::PreparedPieceKind::RetainedArcSection,
                "two long arcs should produce retained sections around one junction blend");
        require(prepared->pieces[1].sourceCommands
                    ==std::vector<ngc::PreparedCommandId>{1,2},
                "a junction blend should retain both adjacent source entities for preview selection");
        const auto &replaced = prepared->pieces[1].replacedSourceIntervals;
        require(replaced.size() == 2 && replaced[0].command == 1
                    && replaced[1].command == 2 && replaced[0].curve && replaced[1].curve,
                "a junction blend should retain both replaced source-curve intervals");
        requireNear(replaced[0].curveTo, replaced[0].curve->length,
                    "junction source preview should end at the incoming source endpoint");
        requireNear(replaced[1].curveFrom, 0.0,
                    "junction source preview should begin at the outgoing source endpoint");
        require(replaced[0].curveFrom > 0.0
                    && replaced[1].curveTo < replaced[1].curve->length,
                "junction source preview should retain only the replaced portions");

        ngc::CurveEvaluationWorkspace workspace;
        const auto &incoming=prepared->pieces[0];
        const auto &blend=prepared->pieces[1];
        const auto &outgoing=prepared->pieces[2];
        const auto *blendSpline=std::get_if<ngc::PreparedSplineCurve>(&blend.curve->value);
        require(blendSpline&&blendSpline->degree==3,
                "a junction blend should retain its cubic B-spline representation");
        require(blend.splineKnotIntervals.size()
                    ==blendSpline->controls.size()-blendSpline->degree,
                "a cubic junction blend should prepare one timing piece per knot interval");
        require(blend.geometricSamples.size()
                    ==(ngc::PREPARED_CURVE_SAMPLE_INTERVALS+1)
                        *blend.splineKnotIntervals.size(),
                "each cubic junction interval should retain 17 owned samples");
        auto foundOneSidedThirdDerivativeJump=false;
        for(std::size_t interval=0;interval<blend.splineKnotIntervals.size();++interval) {
            const auto &metadata=blend.splineKnotIntervals[interval];
            require(metadata.parameterSpan==interval,
                "junction knot metadata should retain its original parameter span");
            require(metadata.firstGeometricSample
                        ==(ngc::PREPARED_CURVE_SAMPLE_INTERVALS+1)*interval,
                "junction knot intervals should own disjoint sample ranges");
            if(interval==0) continue;
            const auto &previous=blend.splineKnotIntervals[interval-1];
            const auto &left=blend.geometricSamples[
                previous.firstGeometricSample+previous.geometricSampleCount-1];
            const auto &right=blend.geometricSamples[metadata.firstGeometricSample];
            requireNear(left.distance,right.distance,
                "adjacent junction intervals should sample the same knot distance");
            require((left.tangent-right.tangent).length()<1e-9,
                "a cubic junction knot should retain its continuous tangent");
            require((left.curvature-right.curvature).length()<1e-8,
                "a cubic junction knot should retain its continuous curvature");
            foundOneSidedThirdDerivativeJump |=
                (left.curvatureDerivative-right.curvatureDerivative).length()>1e-6;
        }
        require(foundOneSidedThirdDerivativeJump,
            "cubic junction knot samples should preserve distinct one-sided q''' values");
        require(incoming.geometricSamples.size()
                    ==ngc::PREPARED_CURVE_SAMPLE_INTERVALS+1
                    &&outgoing.geometricSamples.size()
                        ==ngc::PREPARED_CURVE_SAMPLE_INTERVALS+1,
                "arcs and spline knot intervals should use the same sampling density");
        const auto incomingCurvature=ngc::curvatureAtDistance(
            *incoming.curve,incoming.curveTo,workspace);
        const auto blendStartCurvature=ngc::curvatureAtDistance(
            *blend.curve,blend.curveFrom,workspace);
        const auto blendEndCurvature=ngc::curvatureAtDistance(
            *blend.curve,blend.curveTo,workspace);
        const auto outgoingCurvature=ngc::curvatureAtDistance(
            *outgoing.curve,outgoing.curveFrom,workspace);
        require((blendStartCurvature-incomingCurvature).length()<1e-8,
                "an arc-to-arc junction blend must match incoming arc curvature");
        require((blendEndCurvature-outgoingCurvature).length()<1e-8,
                "an arc-to-arc junction blend must match outgoing arc curvature");
        require(blendStartCurvature.length()>19.0&&blendEndCurvature.length()>19.0,
                "arc junction blend endpoint curvature must not collapse to zero");
        const auto &geometricSample=incoming.geometricSamples.back();
        const auto tangential=geometricSample.tangent.x*geometricSample.curvatureDerivative.x
            +geometricSample.tangent.y*geometricSample.curvatureDerivative.y
            +geometricSample.tangent.z*geometricSample.curvatureDerivative.z
            +geometricSample.tangent.a*geometricSample.curvatureDerivative.a
            +geometricSample.tangent.b*geometricSample.curvatureDerivative.b
            +geometricSample.tangent.c*geometricSample.curvatureDerivative.c;
        const ngc::position_t normal{
            geometricSample.curvatureDerivative.x-geometricSample.tangent.x*tangential,
            geometricSample.curvatureDerivative.y-geometricSample.tangent.y*tangential,
            geometricSample.curvatureDerivative.z-geometricSample.tangent.z*tangential,
            geometricSample.curvatureDerivative.a-geometricSample.tangent.a*tangential,
            geometricSample.curvatureDerivative.b-geometricSample.tangent.b*tangential,
            geometricSample.curvatureDerivative.c-geometricSample.tangent.c*tangential};
        require(normal.length()<1e-8,
                "constant-curvature arc samples should have zero normal sharpness");
        require(std::abs(geometricSample.curvatureDerivative.length()
                         -1.0/(RADIUS*RADIUS))<1e-6,
                "prepared samples must retain the tangential curvature-squared jerk component");
    }

    void testInProcessBackendConformance() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());

        ngc::test::runBackendConformanceSuite({
            .name = "InProcessSimulationRuntime",
            .createRuntime = [configuration = *configuration] {
                return std::make_unique<ngc::InProcessSimulationRuntime>(configuration);
            },
            .makeTriggeredJointMove = [] {
                ngc::TriggeredJointMove move;
                move.id = 1;
                move.branch = 1;
                move.moveId = 1;
                move.joints = ngc::JointMask{1};
                move.targetMode = ngc::JointTargetMode::Relative;
                move.target[0] = 14.0;
                move.limits.velocity[0] = 3.0;
                move.limits.acceleration[0] = 5.0;
                move.limits.jerk[0] = 100.0;
                require(move.triggers.push({
                            0, 1, ngc::InputCondition::Active}),
                        "backend conformance joint trigger should fit");
                move.triggerRequired = true;

                return move;
            },
        });
    }

#ifdef __linux__
    void testProductionExecutorBackendConformance() {
        const auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());

        ngc::test::runBackendConformanceSuite({
            .name = "HostedExecutorRuntime",
            .createRuntime = [configuration = *configuration] {
                return std::make_unique<ngc::HostedExecutorRuntime>(
                    configuration,
                    std::make_unique<ScheduledTriggerProductionExecutorIo>());
            },
            .makeTriggeredJointMove = [] {
                ngc::TriggeredJointMove move;
                move.id = 1;
                move.branch = 1;
                move.moveId = 1;
                move.joints = ngc::JointMask{1};
                move.targetMode = ngc::JointTargetMode::Relative;
                move.target[0] = 14.0;
                move.limits.velocity[0] = 3.0;
                move.limits.acceleration[0] = 5.0;
                move.limits.jerk[0] = 100.0;
                require(move.triggers.push({
                            0, 1, ngc::InputCondition::Active}),
                        "production backend conformance joint trigger should fit");
                move.triggerRequired = true;

                return move;
            },
        });
    }
#endif

    void testPreparedLineJunctionRetainsExactEndpointCurvature() {
        const ngc::position_t first{-1.0644,13.9651,-0.4068730132094953,0,0,0};
        const ngc::position_t junction{-1.2583,13.2669,-0.4068730132094953,0,0,0};
        const ngc::position_t last{-1.0,10.5,-0.4068730132094953,0,0,0};
        const auto lineRecord=[](const ngc::PreparedCommandId id,
                                 const ngc::position_t &from,
                                 const ngc::position_t &to) {
            ngc::PreparedCommandRecord record;
            record.id=id;
            record.command=ngc::MoveLine{from,to,120.0,false};
            return record;
        };
        const std::array<ngc::PreparedCommandRecord,2> records{
            lineRecord(1,first,junction),lineRecord(2,junction,last),
        };
        const auto prepared=ngc::prepareContinuousGeometry(records,0.001,first);
        require(prepared.has_value(),prepared?"":prepared.error());
        require(prepared->pieces.size()==3
                    &&prepared->pieces[1].kind==ngc::PreparedPieceKind::JunctionBlend,
                "two long translated lines should produce one junction blend");

        const auto &blend=prepared->pieces[1];
        ngc::CurveEvaluationWorkspace workspace;
        require(ngc::curvatureAtDistance(
                    *blend.curve,blend.curveFrom,workspace).length()==0.0
                &&ngc::curvatureAtDistance(
                    *blend.curve,blend.curveTo,workspace).length()==0.0,
                "a line-to-line junction blend must retain exact zero endpoint curvature");
        require(blend.geometricSamples.front().curvature.length()==0.0
                    &&blend.geometricSamples.back().curvature.length()==0.0,
                "junction timing samples must retain exact source endpoint curvature");
    }

    void testNoneSplineSmoothingPreservesCubicControls() {
        const std::vector<ngc::position_t> controls{
            {0.0,0.0,0.0,0.0,0.0,0.0},
            {0.1,0.2,0.0,0.0,0.0,0.0},
            {0.2,0.3,0.0,0.0,0.0,0.0},
            {0.3,0.4,0.0,0.0,0.0,0.0},
            {0.4,0.3,0.0,0.0,0.0,0.0},
            {0.5,0.2,0.0,0.0,0.0,0.0},
            {0.6,0.0,0.0,0.0,0.0,0.0},
        };
        const auto reconstructed=ngc::spline_detail::reconstructSpline(controls,
            ngc::spline_detail::SplineReconstructionSource{},0.01,true,
            ngc::spline_detail::SplineFitSolver::None);
        require(reconstructed.has_value(),
            reconstructed?"":reconstructed.error());
        require(reconstructed->degree==3&&reconstructed->controls.size()==controls.size(),
            "none spline smoothing must retain the input cubic representation");
        for(std::size_t index=0;index<controls.size();++index)
            require((reconstructed->controls[index]-controls[index]).length()==0.0,
                "none spline smoothing must preserve every cubic control exactly");
    }

    void testSingleShortEntityClusterRetainsMidpointControl() {
        const auto lineRecord=[](const ngc::PreparedCommandId id,
                                 const ngc::position_t &from,
                                 const ngc::position_t &to) {
            ngc::PreparedCommandRecord record;
            record.id=id;
            record.command=ngc::MoveLine{from,to,60.0};
            return record;
        };
        const std::array points{
            ngc::position_t{0,0,0,0,0,0},
            ngc::position_t{1,0,0,0,0,0},
            ngc::position_t{1.1,0.01,0,0,0,0},
            ngc::position_t{2.1,0.01,0,0,0,0},
        };
        const std::array records{
            lineRecord(1,points[0],points[1]),
            lineRecord(2,points[1],points[2]),
            lineRecord(3,points[2],points[3]),
        };
        ngc::GeometryPreparationEffort effort;
        effort.certifySourceTube=false;
        effort.generateSamples=false;
        effort.splineFitSolver=ngc::spline_detail::SplineFitSolver::None;
        const auto unsmoothed=ngc::prepareContinuousGeometry(
            records,0.05,points.front(),effort);
        require(unsmoothed.has_value(),unsmoothed?"":unsmoothed.error());
        const auto findCluster=[](const ngc::PreparedContinuousGeometry &geometry) {
            return std::ranges::find_if(geometry.pieces,[](const auto &piece) {
                return piece.kind==ngc::PreparedPieceKind::ClusterSpline;
            });
        };
        const auto unsmoothedCluster=findCluster(*unsmoothed);
        require(unsmoothedCluster!=unsmoothed->pieces.end(),
            "one short source entity between long anchors must form a cluster spline");
        const auto *cubic=std::get_if<ngc::PreparedSplineCurve>(
            &unsmoothedCluster->curve->value);
        require(cubic&&cubic->degree==3&&cubic->controls.size()==7,
            "a one-entity unsmoothed cluster must retain one interior control");
        const ngc::position_t midpoint{1.05,0.005,0,0,0,0};
        require((cubic->controls[3]-midpoint).length()<1e-12,
            "the cluster seed control must be the short source entity midpoint");

        effort.splineFitSolver=ngc::spline_detail::continuousSplineFitSolver();
        const auto smoothed=ngc::prepareContinuousGeometry(
            records,0.05,points.front(),effort);
        require(smoothed.has_value(),smoothed?"":smoothed.error());
        const auto smoothedCluster=findCluster(*smoothed);
        const auto *quintic=smoothedCluster==smoothed->pieces.end()?nullptr
            :std::get_if<ngc::PreparedSplineCurve>(&smoothedCluster->curve->value);
        require(quintic&&quintic->degree==5&&quintic->controls.size()==9,
            "smoothing a one-entity cluster must retain one optimizable interior control");
    }

    void testClusterSplinePreparesKnotIntervalSamplesAndFeeds(ngc::ContinuousBoundaryAccelerationMode mode) {
        static_assert(ngc::spline_detail::continuousSplineFitSolver()
            ==ngc::spline_detail::SplineFitSolver::VelocityTargetedBandedFairness);
        const auto lineRecord=[](const ngc::PreparedCommandId id,
                                 const ngc::position_t &from,
                                 const ngc::position_t &to,const double feed) {
            ngc::PreparedCommandRecord record;
            record.id=id;
            record.command=ngc::MoveLine{from,to,feed};
            return record;
        };
        std::array points{
            ngc::position_t{0,0,0,0,0,0},
            ngc::position_t{1,0,0,0,0,0},
            ngc::position_t{1.04,0.03,0,0,0,0},
            ngc::position_t{1.08,0,0,0,0,0},
            ngc::position_t{1.12,0.03,0,0,0,0},
            ngc::position_t{1.16,0,0,0,0,0},
            ngc::position_t{1.20,0.03,0,0,0,0},
            ngc::position_t{1.24,0,0,0,0,0},
            ngc::position_t{1.28,0.03,0,0,0,0},
            ngc::position_t{2.28,0.03,0,0,0,0},
        };
        const ngc::position_t translation{2.3,9.1,1.1,0,0,0};
        for (auto &point : points) {
            point = point + translation;
        }
        constexpr std::array feeds{60.0,120.0,120.0,30.0,120.0,
                                   120.0,120.0,120.0,180.0};
        std::vector<ngc::PreparedCommandRecord> records;
        records.reserve(feeds.size());
        for(std::size_t index=0;index<feeds.size();++index)
            records.push_back(lineRecord(index+1,points[index],points[index+1],feeds[index]));
        const ngc::GeometryPreparationEffort effort{
            .certifySourceTube=false,
            .generateSamples=true,
            .lengthTableIntervalsPerKnotSpan=32,
            .splineVelocityLimits={
                .pathAcceleration=20.0,.pathJerk=501.0,
                .axisVelocity={3.333333333,3.333333333,3.333333333,
                               3.333333333,3.333333333,3.333333333},
                .axisAcceleration={20,20,20,20,20,20},
                .axisJerk={501,501,501,501,501,501},
            },
        };
        const auto prepared=ngc::prepareContinuousGeometry(records,0.05,points.front(),effort);
        require(prepared.has_value(),prepared?"":prepared.error());
        const auto found=std::ranges::find_if(prepared->pieces,[](const auto &piece) {
            return piece.kind==ngc::PreparedPieceKind::ClusterSpline;
        });
        require(found!=prepared->pieces.end(),
                "mixed-feed short source entities should produce a cluster spline");
        std::vector<ngc::PreparedCommandId> expectedSourceCommands(records.size());
        std::iota(expectedSourceCommands.begin(),expectedSourceCommands.end(),1);
        require(found->sourceCommands==expectedSourceCommands,
                "a cluster spline should retain every reconstructed source entity for preview selection");
        require(found->activationStations.size()+1==records.size(),
                "cluster preparation should retain one curve-distance activation for every "
                "source command after the incoming anchor");
        for(std::size_t activation=0;activation<found->activationStations.size();++activation) {
            const auto &station=found->activationStations[activation];
            require(station.command==activation+2
                        &&station.curveDistance>found->curveFrom
                        &&station.curveDistance<found->curveTo,
                    "cluster activation stations should preserve source-command order inside "
                    "the prepared curve");
            if(activation>0)
                require(station.curveDistance
                            >found->activationStations[activation-1].curveDistance,
                        "cluster activation curve distances should be strictly ordered");
        }
        require(found->replacedSourceIntervals.size()==records.size(),
                "a cluster spline should retain one replaced interval per contributing source entity");
        for(std::size_t source=0;source<records.size();++source) {
            const auto &interval=found->replacedSourceIntervals[source];
            require(interval.command==source+1&&interval.curve,
                    "cluster replaced intervals should preserve source-command order");
            if(source==0) {
                requireNear(interval.curveFrom,interval.curve->length-0.15,
                            "cluster source preview should show only the incoming long-entity trim");
                requireNear(interval.curveTo,interval.curve->length,
                            "cluster incoming source preview should reach its endpoint");
            } else if(source+1==records.size()) {
                requireNear(interval.curveFrom,0.0,
                            "cluster outgoing source preview should begin at its endpoint");
                requireNear(interval.curveTo,0.15,
                            "cluster source preview should show only the outgoing long-entity trim");
            } else {
                requireNear(interval.curveFrom,0.0,
                            "cluster source preview should show each complete short source entity");
                requireNear(interval.curveTo,interval.curve->length,
                            "cluster source preview should show each complete short source entity");
            }
        }
        const auto *spline=std::get_if<ngc::PreparedSplineCurve>(&found->curve->value);
        require(spline&&spline->degree==5,
                "the focused cluster sampling case should use quintic reconstruction");
        require(found->geometricSamples.front().curvature.length()<1e-9
                    &&found->geometricSamples.back().curvature.length()<1e-9,
                "translated cluster endpoint curvature must match its straight anchors");
        auto noneEffort=effort;
        noneEffort.splineFitSolver=ngc::spline_detail::SplineFitSolver::None;
        const auto unsmoothed=ngc::prepareContinuousGeometry(
            records,0.05,points.front(),noneEffort);
        require(unsmoothed.has_value(),unsmoothed?"":unsmoothed.error());
        const auto unsmoothedCluster=std::ranges::find_if(
            unsmoothed->pieces,[](const auto &piece) {
                return piece.kind==ngc::PreparedPieceKind::ClusterSpline;
            });
        const auto *unsmoothedSpline=unsmoothedCluster==unsmoothed->pieces.end()
            ?nullptr:std::get_if<ngc::PreparedSplineCurve>(&unsmoothedCluster->curve->value);
        require(unsmoothedSpline&&unsmoothedSpline->degree==3,
            "none smoothing must preserve the cluster's unsmoothed cubic construction");
        const auto intervalCount=spline->controls.size()-spline->degree;
        require(found->splineKnotIntervals.size()==intervalCount,
                "cluster preparation should retain one metadata record per knot interval");
        require(found->geometricSamples.size()
                    ==(ngc::PREPARED_CURVE_SAMPLE_INTERVALS+1)*intervalCount,
                "cluster preparation should retain 17 owned samples per knot interval");
        requireNear(found->programmedFeed,2.0,
                    "cluster-wide programmed feed must remain unchanged");
        ngc::CurveEvaluationWorkspace proofWorkspace;
        auto minimumIntervalFeed=std::numeric_limits<double>::infinity();
        for(std::size_t interval=0;interval<intervalCount;++interval) {
            const auto &metadata=found->splineKnotIntervals[interval];
            require(metadata.firstGeometricSample
                        ==(ngc::PREPARED_CURVE_SAMPLE_INTERVALS+1)*interval
                    &&metadata.geometricSampleCount
                        ==ngc::PREPARED_CURVE_SAMPLE_INTERVALS+1,
                    "cluster knot interval should address its configured samples without a search");
            require(metadata.parameterSpan==interval,
                "cluster knot metadata should retain its original parameter span");
            require(metadata.curveTo>metadata.curveFrom,
                    "cluster knot interval distances should be strictly ordered");
            const auto start = ngc::splineParameterAtDistance(*found->curve, metadata.curveFrom, proofWorkspace);
            const auto end = ngc::splineParameterAtDistance(*found->curve, metadata.curveTo, proofWorkspace);
            require(start < end && std::abs(start - double(interval)) < 1e-8
                        && std::abs(end - double(interval + 1)) < 1e-8,
                    "the geometry proof should recover the original knot interval");
            const auto chord = spline->positionAtParameter(start) + spline->positionAtParameter(end);
            const auto mid = spline->positionAtParameter(std::midpoint(start, end));
            require((mid + mid - chord).length() <= 2 * spline->chordErrorBoundAtParameters(start, end) + 1e-12,
                    "the native spline bound should cover the midpoint deviation from the chord");
            require(metadata.geometricVelocityLimit>0.0
                        &&!std::isnan(metadata.geometricVelocityLimit),
                    "geometry preparation should attach a reusable static velocity cap to "
                    "each cluster knot interval");
            if(interval>0)
                requireNear(metadata.curveFrom,
                    found->splineKnotIntervals[interval-1].curveTo,
                    "adjacent cluster knot intervals should share one curve boundary");
            requireNear(found->geometricSamples[metadata.firstGeometricSample].distance,
                        metadata.curveFrom-found->curveFrom,
                        "cluster knot interval first sample distance is incorrect");
            requireNear(found->geometricSamples[
                            metadata.firstGeometricSample+metadata.geometricSampleCount-1].distance,
                        metadata.curveTo-found->curveFrom,
                        "cluster knot interval last sample distance is incorrect");
            minimumIntervalFeed=std::min(minimumIntervalFeed,metadata.programmedFeed);
        }
        requireNear(minimumIntervalFeed,0.5,
                    "a knot interval overlapping the slow source entity should retain its minimum feed");

        std::vector<std::pair<double,double>> expectedTimingIntervals;
        for(const auto &piece:prepared->pieces) {
            if(piece.kind==ngc::PreparedPieceKind::ClusterSpline) {
                for(const auto &interval:piece.splineKnotIntervals)
                    expectedTimingIntervals.emplace_back(
                        interval.curveTo-interval.curveFrom,interval.programmedFeed);
            } else {
                expectedTimingIntervals.emplace_back(piece.length(),piece.programmedFeed);
            }
        }
        const ngc::TrajectoryLimits trajectoryLimits{
            .pathAcceleration=20.0,.rapidSpeed=199.8,.arcChordTolerance=0.0001,
            .pathJerk=501.0,
            .axisVelocity={3.333333333,3.333333333,3.333333333,
                           3.333333333,3.333333333,3.333333333},
            .axisAcceleration={20,20,20,20,20,20},
            .axisJerk={501,501,501,501,501,501},
            .axisPosition = {},
        };
        const std::array accelerationControls{
            ngc::position_t{},
            ngc::position_t{0.04,0,0,0,0,0},
            ngc::position_t{0.02,0,0,0,0,0},
            ngc::position_t{},
        };
        requireNear(
            ngc::trajectory_detail::accelerationControlHullExcursionRatio(
                accelerationControls, 0.001, 100.0,
                ngc::position_t{50,50,50,50,50,50}),
            0.8,
            "the isolated quintic acceleration-control hull should use the "
            "strictest path or axis servo-period jerk budget");
        require(ngc::trajectory_detail::servoAwareJerkAccepted(
                    0.0005, 1.5, 0.8, 0.001),
                "a sub-servo jerk peak with a bounded acceleration excursion "
                "should pass the production policy");
        require(!ngc::trajectory_detail::servoAwareJerkAccepted(
                    0.001, 1.5, 0.8, 0.001),
                "a full-servo jerk violation should remain a strict failure");
        require(!ngc::trajectory_detail::servoAwareJerkAccepted(
                    0.0005, 1.5, 1.1, 0.001),
                "a sub-servo jerk peak with excessive acceleration excursion "
                "should fail the production policy");
        require(ngc::trajectory_detail::servoAwareJerkAccepted(
                    0.001, 1.01, 2.0, 0.001)
                    && !ngc::trajectory_detail::servoAwareJerkAccepted(
                        0.001, 1.0101, 0.0, 0.001),
                "the production jerk policy should allow one percent but no more");
        require(ngc::trajectory_detail::dynamicLimitRatioAccepted(1.01)
                    && !ngc::trajectory_detail::dynamicLimitRatioAccepted(1.0101),
                "the production acceleration policy should allow one percent "
                "but no more");
        require(ngc::trajectory_detail::velocityRatioAccepted(1.00000005)
                    && !ngc::trajectory_detail::velocityRatioAccepted(1.0000002),
                "the production velocity policy should allow only its small "
                "numerical tolerance");
        const auto independentlyClassified =
            ngc::trajectory_detail::classifyQuinticConstraints(
                0.0005, 1.0000002, 1.005, 1.5, 0.8, 0.001);
        require(!independentlyClassified.velocityAccepted
                    && independentlyClassified.accelerationAccepted
                    && independentlyClassified.jerkAccepted
                    && independentlyClassified.subServoJerkAccepted
                    && !independentlyClassified.constraintsVerified,
                "a strict velocity failure must not suppress the independent "
                "sub-servo jerk exception");
        require(independentlyClassified.correctionCategory
                    == ngc::trajectory_detail::QuinticConstraintCategory::Velocity,
                "an accepted sub-servo jerk peak must leave correction ownership "
                "with the failed velocity category");
        requireNear(independentlyClassified.maximumFailedCorrectionRatio,
            1.0000002,
            "an accepted sub-servo jerk peak must retain only the velocity "
            "correction ratio");
        const std::vector<std::size_t> denseMarkerCounts(200, 2);
        const auto markerBoundPackets =
            ngc::trajectory_detail::continuousPacketRanges(
                denseMarkerCounts);
        require(markerBoundPackets && markerBoundPackets->size() == 2
                    && (*markerBoundPackets)[0].firstSpan == 0
                    && (*markerBoundPackets)[0].pastLastSpan == 128
                    && (*markerBoundPackets)[0].markerCount
                        == ngc::MAX_EXECUTION_MARKERS_PER_CHUNK
                    && (*markerBoundPackets)[1].firstSpan == 128
                    && (*markerBoundPackets)[1].pastLastSpan == 200
                    && (*markerBoundPackets)[1].markerCount == 144,
                "continuous packetization should split at marker capacity "
                "before execution-span capacity");
        const std::vector<std::size_t> sparseMarkerCounts(300, 0);
        const auto spanBoundPackets =
            ngc::trajectory_detail::continuousPacketRanges(
                sparseMarkerCounts);
        require(spanBoundPackets && spanBoundPackets->size() == 2
                    && (*spanBoundPackets)[0].pastLastSpan
                        == ngc::MAX_NORMAL_SPANS_PER_CHUNK
                    && (*spanBoundPackets)[1].firstSpan
                        == ngc::MAX_NORMAL_SPANS_PER_CHUNK
                    && (*spanBoundPackets)[1].pastLastSpan == 300,
                "continuous packetization should retain the independent "
                "execution-span capacity");
        const std::array oversizedSpanMarkerCounts {
            ngc::MAX_EXECUTION_MARKERS_PER_CHUNK + 1,
        };
        const auto oversizedSpanPackets =
            ngc::trajectory_detail::continuousPacketRanges(
                oversizedSpanMarkerCounts);
        require(!oversizedSpanPackets && oversizedSpanPackets.error() == 0,
                "a single emitted span that exceeds marker capacity must "
                "remain a bounded fatal planning error");
        ngc::TrajectoryCompiler compiler(trajectoryLimits);
        auto planningEffort = compiler.continuousPlanningEffort();
        require(planningEffort.boundaryAccelerationMode
                    == ngc::ContinuousBoundaryAccelerationMode::Optimized
                    && name(planningEffort.boundaryAccelerationMode) == "optimized"
                    && name(ngc::ContinuousBoundaryAccelerationMode::Zero) == "zero",
                "continuous planning should default to PathTempo's optimized boundary mode");
        planningEffort.boundaryAccelerationMode = mode;
        compiler.setContinuousPlanningEffort(planningEffort);
        compiler.reset(94,points.front());
        const auto planned=compiler.compileContinuous(*prepared,0.05);
        require(planned&&*planned,planned?"":planned.error());
        const auto &timing = (*planned)->timeLaw.compilation;
        require(timing.calls == 1 && timing.callbacks == (*planned)->materialization.callbackPasses
                    && timing.totalSeconds >= timing.pathTempoSeconds + timing.materializationSeconds
                        + timing.stopTailSeconds + timing.positionCheckSeconds,
                "continuous timing should count callbacks once and exclude them from PathTempo time");
        if (mode == ngc::ContinuousBoundaryAccelerationMode::Spatial) {
            const auto &spatial = (*planned)->spatial;
            require(spatial.iterations > 0 && spatial.accepted + spatial.baselineRetained == 1,
                    "the cluster spline should reach a verified spatial decision");
        }
        require(!(*planned)->chunks.empty()
                    && (*planned)->chunks.back().stopTailPolicy
                        == ngc::StopTailPolicy::StopAllowed
                    && std::ranges::all_of(
                        std::span((*planned)->chunks).first(
                            (*planned)->chunks.size() - 1),
                        [](const auto &chunk) {
                            return chunk.stopTailPolicy
                                == ngc::StopTailPolicy::ContinuationRequired;
                        }),
                "terminal continuous planning should allow only its final "
                "packet to stop normally");
        require(std::ranges::all_of((*planned)->chunks, [](const auto &chunk) {
                    return std::ranges::all_of(
                               chunk.normalMotion, [](const auto &span) {
                                   return span.degree
                                       == ngc::ExecutionPolynomialDegree::Quintic;
                               })
                        && std::ranges::all_of(
                               chunk.stopTail, [](const auto &span) {
                                   return span.degree
                                       == ngc::ExecutionPolynomialDegree::Cubic;
                               });
                }),
                "materialized continuous planning should emit proved quintic "
                "normal motion with cubic stop tails");

        ngc::TrajectoryCompiler zeroBoundaryCompiler(trajectoryLimits);
        auto zeroBoundaryEffort = planningEffort;
        zeroBoundaryEffort.boundaryAccelerationMode =
            ngc::ContinuousBoundaryAccelerationMode::Zero;
        zeroBoundaryCompiler.setContinuousPlanningEffort(zeroBoundaryEffort);
        zeroBoundaryCompiler.reset(94, points.front());
        const auto zeroBoundaryPlan = zeroBoundaryCompiler.compileContinuous(*prepared, 0.05);
        require(zeroBoundaryPlan && *zeroBoundaryPlan,
                zeroBoundaryPlan ? "" : zeroBoundaryPlan.error());
        require(std::ranges::all_of((*zeroBoundaryPlan)->pieceTiming, [](const auto &piece) {
                    return std::abs(piece.entryAcceleration) < 1e-9
                        && std::abs(piece.exitAcceleration) < 1e-9;
                }),
                "zero boundary mode should force zero acceleration at every PathPiece boundary");

        auto roundedEndpointGeometry=*prepared;
        auto roundedCluster=std::ranges::find_if(
            roundedEndpointGeometry.pieces,[](const auto &piece) {
                return piece.kind==ngc::PreparedPieceKind::ClusterSpline;
            });
        require(roundedCluster!=roundedEndpointGeometry.pieces.end()
                    &&roundedCluster->splineKnotIntervals.size()>1,
            "endpoint-rounding regression requires a multi-interval cluster spline");
        const auto &roundedInterval=roundedCluster->splineKnotIntervals[1];
        const auto roundedSample=roundedInterval.firstGeometricSample
            +roundedInterval.geometricSampleCount-1;
        roundedCluster->geometricSamples[roundedSample].distance+=5e-11;
        ngc::TrajectoryCompiler roundedEndpointCompiler(trajectoryLimits);
        roundedEndpointCompiler.setContinuousPlanningEffort(planningEffort);
        roundedEndpointCompiler.reset(94,points.front());
        const auto roundedEndpointPlan=roundedEndpointCompiler.compileContinuous(
            roundedEndpointGeometry,0.05);
        require(roundedEndpointPlan&&*roundedEndpointPlan,
            roundedEndpointPlan?"":roundedEndpointPlan.error());

        require((*planned)->activations.size()==records.size(),
                "continuous timing should resolve every prepared command activation");
        std::vector<ngc::SpanId> commandActivationSpans(records.size());
        auto interiorExecutionMarkers = 0U;
        for (const auto &activation : (*planned)->activations) {
            commandActivationSpans[activation.input]=activation.span;
            require(activation.marker != 0
                        && activation.chunk < (*planned)->chunks.size()
                        && activation.parameter >= 0.0
                        && activation.parameter <= 1.0,
                    "continuous command activation should retain a bounded "
                    "backend execution marker");
            const auto &markers =
                (*planned)->chunks[activation.chunk].markers;
            const auto marker = std::ranges::find(
                markers, activation.marker, &ngc::ExecutionMarker::id);
            require(marker != markers.end()
                        && (*planned)->chunks[activation.chunk]
                                .normalMotion[marker->span].id
                            == activation.span
                        && marker->parameter == activation.parameter,
                    "continuous activation metadata should match its packet marker");
            if (activation.parameter > 0.0
               && activation.parameter < 1.0) {
                ++interiorExecutionMarkers;
            }
        }
        require(std::ranges::all_of(commandActivationSpans,[](const auto span) {
                    return span!=0;
                })&&std::ranges::is_sorted(commandActivationSpans)
                &&commandActivationSpans[1]!=commandActivationSpans.back(),
                "cluster source commands should activate progressively through emitted spans");
        require(interiorExecutionMarkers > 0,
                "cluster source commands should use exact in-span backend "
                "markers instead of early span-start activation");
        require((*planned)->executionMarkers == (*planned)->activations.size()
                    && (*planned)->interiorExecutionMarkers
                        == interiorExecutionMarkers
                    && (*planned)->maximumExecutionMarkersPerChunk > 0
                    && (*planned)->maximumExecutionMarkersPerChunk
                        <= ngc::MAX_EXECUTION_MARKERS_PER_CHUNK,
                "continuous marker diagnostics should account for the "
                "bounded production packet representation");
        require(std::ranges::any_of((*planned)->pieceTiming,[](const auto &piece) {
                    return std::isfinite(piece.staticVelocityLimit);
                })
                    &&std::ranges::all_of((*planned)->pieceTiming,[](const auto &piece) {
                        return piece.velocityLimit
                            <=std::min(piece.programmedVelocityLimit,
                                piece.staticVelocityLimit)+1e-12;
                    }),
                "PathTempo should retain prepared static velocity caps without caller-side "
                "acceleration or jerk reduction");
        require((*planned)->correctionPasses >= 1
                    && (*planned)->correctionHistory.contains("pass 0:")
                    && (*planned)->materialization.callbackPasses >= 1
                    && (*planned)->correctionPasses
                        >= (*planned)->materialization.callbackPasses
                    && (*planned)->materialization.quintic
                            .constraintBoundNodes > 0,
                "PathTempo should run its sampled passes before production "
                "materialization proves a candidate's quintics");

        const auto planFingerprint=[](const ngc::ContinuousTrajectoryPlan &plan) {
            std::vector<std::uint64_t> result;
            const auto appendInteger=[&](const auto value) {
                result.push_back(static_cast<std::uint64_t>(value));
            };
            const auto appendDouble=[&](const double value) {
                result.push_back(std::bit_cast<std::uint64_t>(value));
            };
            const auto appendPosition=[&](const ngc::position_t &position) {
                appendDouble(position.x);
                appendDouble(position.y);
                appendDouble(position.z);
                appendDouble(position.a);
                appendDouble(position.b);
                appendDouble(position.c);
            };
            const auto appendState=[&](const ngc::MotionState &state) {
                appendPosition(state.position);
                appendPosition(state.velocity);
                appendPosition(state.acceleration);
            };
            const auto appendSpan=[&](const ngc::AxisPolynomialSpan &span) {
                appendInteger(span.id);
                appendDouble(span.duration);
                appendDouble(span.inverseDuration);
                appendDouble(span.inverseDurationSquared);
                appendDouble(span.inverseDurationCubed);
                appendInteger(std::to_underlying(span.degree));
                appendPosition(span.origin);
                for (const auto &coefficient : span.coefficients) {
                    appendPosition(coefficient);
                }
            };

            appendInteger(plan.pieceTiming.size());
            for(const auto &piece:plan.pieceTiming) {
                appendInteger(piece.input);
                appendDouble(piece.length);
                appendInteger(piece.linear);
                appendPosition(piece.startPosition);
                appendPosition(piece.endPosition);
                appendDouble(piece.programmedVelocityLimit);
                appendDouble(piece.staticVelocityLimit);
                appendDouble(piece.velocityLimit);
                appendDouble(piece.accelerationLimit);
                appendDouble(piece.jerkLimit);
                appendDouble(piece.entryVelocity);
                appendDouble(piece.entryAcceleration);
                appendDouble(piece.exitVelocity);
                appendDouble(piece.exitAcceleration);
                appendDouble(piece.duration);
            }
            appendInteger(plan.activations.size());
            for(const auto &activation:plan.activations) {
                appendInteger(activation.input);
                appendInteger(activation.span);
                appendInteger(activation.chunk);
                appendInteger(activation.marker);
                appendDouble(activation.parameter);
            }
            appendInteger(plan.chunks.size());
            for(const auto &chunk:plan.chunks) {
                appendInteger(chunk.epoch);
                appendInteger(chunk.id);
                appendInteger(chunk.predecessorBranch);
                appendInteger(chunk.branch);
                appendInteger(chunk.normalMotion.size);
                for(const auto &span:chunk.normalMotion) appendSpan(span);
                appendInteger(chunk.stopTail.size);
                for(const auto &span:chunk.stopTail) appendSpan(span);
                appendInteger(chunk.events.size);
                appendInteger(chunk.markers.size);
                for (const auto &marker : chunk.markers) {
                    appendInteger(marker.id);
                    appendInteger(marker.span);
                    appendDouble(marker.parameter);
                }
                require(chunk.events.size==0,
                    "focused continuous-path plan should not contain scheduled events");
                appendState(chunk.branchState);
                appendState(chunk.stopState);
            }
            return result;
        };
        ngc::TrajectoryCompiler repeatedCompiler(trajectoryLimits);
        repeatedCompiler.setContinuousPlanningEffort(planningEffort);
        repeatedCompiler.reset(94,points.front());
        const auto repeatedPlan=repeatedCompiler.compileContinuous(*prepared,0.05);
        require(repeatedPlan&&*repeatedPlan,repeatedPlan?"":repeatedPlan.error());
        require(planFingerprint(**repeatedPlan)==planFingerprint(**planned)
                    &&(*repeatedPlan)->correctionHistory==(*planned)->correctionHistory
                    &&(*repeatedPlan)->geometryVerificationAttempts
                        ==(*planned)->geometryVerificationAttempts
                    &&(*repeatedPlan)->geometryVerificationHighWater
                        ==(*planned)->geometryVerificationHighWater,
                "PathTempo production planning must preserve exact timing, emitted spans, "
                "and verification outcomes across repeated compilations");

        require((*planned)->pieceTiming.size()==expectedTimingIntervals.size(),
                "continuous timing should create one timing interval per cluster knot interval");
        for(std::size_t interval=0;interval<expectedTimingIntervals.size();++interval) {
            requireNear((*planned)->pieceTiming[interval].length,
                        expectedTimingIntervals[interval].first,
                        "continuous timing interval length should match prepared geometry");
            requireNear((*planned)->pieceTiming[interval].programmedVelocityLimit,
                        expectedTimingIntervals[interval].second,
                        "continuous timing interval should use its prepared programmed feed");
        }

        auto clusterCommands=records;
        for(auto &record:clusterCommands) {
            record.metadata.pathMode=ngc::ExecutablePathMode::Continuous;
            record.metadata.pathTolerance=0.05;
        }
        const auto clusterNominalDuration=std::accumulate(
            found->splineKnotIntervals.begin(),found->splineKnotIntervals.end(),0.0,
            [](const double total,const ngc::PreparedSplineKnotInterval &interval) {
                return total+(interval.curveTo-interval.curveFrom)/interval.programmedFeed;
            });
        auto rollingLimits=trajectoryLimits;
        rollingLimits.lookaheadDuration=0.2*clusterNominalDuration;
        const auto target = found->timingPieceCount() / 2;
        ngc::TrajectoryPlanner clusterPlanner(rollingLimits, target);
        clusterPlanner.setContinuousPlanningEffort(planningEffort);
        ngc::CurveEvaluationWorkspace clusterWorkspace;
        const auto clusterStart=ngc::positionAtDistance(
            *found->curve,found->curveFrom,clusterWorkspace);
        clusterPlanner.reset(98,clusterStart);
        const ngc::PreparedGeometrySlice clusterSlice{
            .epoch=98,
            .sequence=1,
            .chain=1,
            .commands=std::move(clusterCommands),
            .pieces={*found},
            .nominalDuration=clusterNominalDuration,
        };
        require(clusterPlanner.enqueuePrepared(clusterSlice),
                clusterPlanner.lastPreparedEnqueueError());
        require(clusterPlanner.shouldPlanRollingPrefix(), "a single cluster must count each timing interval");
        require(clusterPlanner.endPreparedChain(clusterSlice.chain),
                "the focused cluster rolling chain should end cleanly");
        const auto rolledCluster=clusterPlanner.planWindow();
        require(rolledCluster&&*rolledCluster,
                rolledCluster?"cluster spline did not produce a rolling prefix"
                    :rolledCluster.error());
        require(clusterPlanner.shouldPlanImmediately(), "an ended chain must drain its retained suffix before the next message");
        require(clusterPlanner.diagnostics().rollingBoundaryCandidates>0
                    &&clusterPlanner.diagnostics().maximumRollingSuffixProbePieces>0
                    &&clusterPlanner.diagnostics().maximumRollingSuffixProbePieces
                        <found->splineKnotIntervals.size()
                    &&clusterPlanner.preparedPieceCount()==1
                    &&clusterPlanner.preparedNominalDuration()<clusterNominalDuration,
                std::format("an ended cluster spline should roll at a prepared knot boundary "
                    "and retain only the exact suffix and its future activation stations: "
                    "candidates={} proof_pieces={}/{} retained_pieces={} commands={} "
                    "duration={}/{}",
                    clusterPlanner.diagnostics().rollingBoundaryCandidates,
                    clusterPlanner.diagnostics().maximumRollingSuffixProbePieces,
                    found->splineKnotIntervals.size(),clusterPlanner.preparedPieceCount(),
                    clusterPlanner.windowSize(),
                    clusterPlanner.preparedNominalDuration(),clusterNominalDuration));

        require((*rolledCluster)->window && (*rolledCluster)->window->alternative,
                "rolling cluster must own its on-path stop");
        const auto &clusterWindow = *(*rolledCluster)->window;
        const auto &clusterStop = *clusterWindow.alternative;
        const auto &stopPiece = clusterStop.geometry.pieces.back();
        require(clusterWindow.chainEnded && clusterWindow.throughSlice == 1 && clusterWindow.chain == 1
                    && stopPiece.curve == found->curve && !stopPiece.splineKnotIntervals.empty()
                    && stopPiece.curveTo == stopPiece.splineKnotIntervals.back().curveTo,
                "stop cursor must retain the original cluster and exact knot boundary");
        if (!clusterStop.remainder.pieces.empty()) {
            const auto &next = clusterStop.remainder.pieces.front();
            require(next.curve == stopPiece.curve && next.curveFrom == stopPiece.curveTo
                        && next.splineKnotIntervals.front().curveFrom == stopPiece.curveTo,
                    "stationary cursor must partition cluster intervals without reconstructing the spline");
        } else {
            require(stopPiece.curveTo == found->curveTo, "empty cluster remainder must be at the end");
        }

        auto cappedClusterPiece = *found;
        constexpr auto LOW_CLUSTER_VELOCITY_CAP = 0.001;
        for (auto &interval : cappedClusterPiece.splineKnotIntervals) {
            interval.geometricVelocityLimit = LOW_CLUSTER_VELOCITY_CAP;
        }
        auto sourceOnlyRecord = records.back();
        sourceOnlyRecord.id = 10000;
        sourceOnlyRecord.presentationActivation = false;
        cappedClusterPiece.sourceCommands.push_back(sourceOnlyRecord.id);
        ngc::TrajectoryPlanner cappedClusterPlanner(rollingLimits, target);
        cappedClusterPlanner.setContinuousPlanningEffort(planningEffort);
        cappedClusterPlanner.reset(99, clusterStart);
        auto cappedClusterCommands = records;
        for (auto &record : cappedClusterCommands) {
            record.metadata.pathMode = ngc::ExecutablePathMode::Continuous;
            record.metadata.pathTolerance = 0.05;
        }
        sourceOnlyRecord.metadata.pathMode =
            ngc::ExecutablePathMode::Continuous;
        sourceOnlyRecord.metadata.pathTolerance = 0.05;
        cappedClusterCommands.push_back(std::move(sourceOnlyRecord));
        const ngc::PreparedGeometrySlice cappedClusterSlice {
            .epoch = 99,
            .sequence = 1,
            .chain = 1,
            .commands = std::move(cappedClusterCommands),
            .pieces = {std::move(cappedClusterPiece)},
            .nominalDuration = clusterNominalDuration,
        };
        require(cappedClusterPlanner.enqueuePrepared(cappedClusterSlice),
            cappedClusterPlanner.lastPreparedEnqueueError());
        require(cappedClusterPlanner.endPreparedChain(cappedClusterSlice.chain),
            "the low-cap cluster rolling chain should end cleanly");
        const auto cappedClusterPlan = cappedClusterPlanner.planWindow();
        require(cappedClusterPlan && *cappedClusterPlan,
            cappedClusterPlan ? "low-cap cluster spline did not produce a rolling prefix"
                              : cappedClusterPlan.error());
        const auto &cappedBoundaryChunk =
            std::get<ngc::PlanChunk>((*cappedClusterPlan)->items.back());
        require(cappedClusterPlanner.preparedPieceCount() == 1
                    && cappedBoundaryChunk.branchState.velocity.length()
                        <= LOW_CLUSTER_VELOCITY_CAP * (1.0 + 1e-7),
            "a cluster rolling boundary must honor the adjacent prepared "
            "geometric velocity caps");

        auto missingSamples=*prepared;
        const auto missingCluster=std::ranges::find_if(
            missingSamples.pieces,[](const auto &piece) {
                return piece.kind==ngc::PreparedPieceKind::ClusterSpline;
            });
        require(missingCluster!=missingSamples.pieces.end(),
                "focused missing-sample case requires a cluster spline");
        missingCluster->geometricSamples.clear();
        compiler.reset(95,points.front());
        const auto rejected=compiler.compileContinuous(missingSamples,0.05);
        require(!rejected&&rejected.error().contains("no usable geometric samples"),
                "continuous timing must reject missing producer samples without a fallback");
    }

    void testRollingPrefixFailureReuse() {
        ngc::TrajectoryLimits limits;
        limits.pathJerk = 500;
        limits.lookaheadDuration = 5;
        const ngc::ContinuousPlanningEffort effort{.boundaryAccelerationMode = ngc::ContinuousBoundaryAccelerationMode::Spatial};
        ngc::TrajectoryPlanner planner(limits);
        planner.setContinuousPlanningEffort(effort);
        planner.reset(1, {});

        // A tessellated gentle curve with many tiny junction blends. Neither
        // end of the search has a feasible moving cut at the attempted speeds.
        std::vector<ngc::PreparedCommandRecord> commands;
        ngc::position_t from{};
        for (std::size_t i = 1; i <= 225; ++i) {
            const auto t = i * 0.0001;
            const auto roundCoordinate = [](double x) { return std::round(x * 1e12) / 1e12; };
            const ngc::position_t to{roundCoordinate(std::sin(t)), roundCoordinate(1 - std::cos(t)), 0, 0, 0, 0};
            ngc::PreparedCommandRecord line;
            line.id = i;
            line.command = ngc::MoveLine{from, to, 180.0};
            line.metadata.pathMode = ngc::ExecutablePathMode::Continuous;
            line.metadata.pathTolerance = 0.00001;
            commands.push_back(line);
            from = to;
        }
        const auto geometry = ngc::prepareContinuousGeometry(commands, 0.00001, {});
        require(geometry.has_value(), geometry ? "" : geometry.error());
        const auto &pieces = geometry->pieces;
        require(pieces.size() > 385, "expected a dense prepared curve");
        const auto middle = pieces.begin() + 385;
        const ngc::PreparedGeometrySlice first{
            .epoch = 1, .sequence = 1, .chain = 1, .commands = commands, .pieces = {pieces.begin(), middle},
        };
        const ngc::PreparedGeometrySlice second{
            .epoch = 1, .sequence = 2, .chain = 1, .commands = commands, .pieces = {middle, pieces.end()},
        };
        const auto search = [&] {
            planner.clearDiagnostics();
            const auto result = planner.planWindow(false);
            require(result && !*result, result ? "unexpected rolling cut" : result.error());

            return planner.diagnostics();
        };

        require(planner.enqueuePrepared(first), planner.lastPreparedEnqueueError());
        const auto initial = search();
        require(initial.rollingPrefixProbeFailures > 0 && initial.rollingSuffixProbeFailures > 0
                    && initial.rollingPrefixCacheHits == 0, "first search must actually test both ends");
        require(planner.enqueuePrepared(second), planner.lastPreparedEnqueueError());
        const auto extended = search();
        require(extended.rollingPrefixCacheHits == initial.rollingPrefixProbeFailures
                    && extended.rollingPrefixProbeFailures == 0 && extended.rollingSuffixProbeFailures > 0,
                "appending must reuse failed prefixes but retry the changing suffix");
        require(extended.maximumRollingSuffixProbePieces < 400, "early failed cuts compiled the growing suffix");

        planner.setLimits(limits);
        require(search().rollingPrefixCacheHits == 0, "limit replacement retained stale prefix failures");
        planner.setContinuousPlanningEffort(effort);
        require(search().rollingPrefixCacheHits == 0, "effort replacement retained stale prefix failures");
        planner.reset(1, {});
        require(planner.enqueuePrepared(first), planner.lastPreparedEnqueueError());
        require(search().rollingPrefixCacheHits == 0, "reset retained failures across windows");
        require(planner.enqueuePrepared(second), planner.lastPreparedEnqueueError());
        require(planner.endPreparedChain(1), "dense chain end was rejected");
        std::uint64_t fingerprint = 0;
        planner.setContinuousDiagnosticCallback([&](const ngc::ContinuousTrajectoryPlan &plan, const auto) {
            fingerprint = plan.materialization.quintic.shadowFingerprint;
        });
        const auto terminal = planner.planWindow();
        require(terminal && *terminal, terminal ? "dense terminal plan missing" : terminal.error());
        const auto &last = std::get<ngc::PlanChunk>((*terminal)->items.back());
        requireNear((last.branchState.position - from).length(), 0.0, "terminal curve missed its endpoint");
        require(last.stopTailPolicy == ngc::StopTailPolicy::StopAllowed && planner.windowSize() == 0,
                "cached failures must still allow the terminal solve");

        const auto cached = fingerprint;
        planner.reset(1, {});
        require(planner.enqueuePrepared(first) && planner.enqueuePrepared(second) && planner.endPreparedChain(1),
                "fresh curve setup failed");
        fingerprint = 0;
        const auto fresh = planner.planWindow();
        require(fresh && *fresh && fingerprint != 0 && cached == fingerprint,
                "retained failures changed the selected polynomials or command activations");
    }

    void testOwnedRollingWindows() {
        ngc::TrajectoryLimits limits;
        limits.pathJerk = 500;
        limits.lookaheadDuration = 5;
        ngc::TrajectoryPlanner planner(limits);
        planner.setContinuousPlanningEffort({.boundaryAccelerationMode = ngc::ContinuousBoundaryAccelerationMode::Spatial});
        planner.reset(73);
        std::vector<ngc::PreparedCommandRecord> commands;
        ngc::position_t from{};
        for (std::size_t i = 1; i <= 500; ++i) {
            const ngc::position_t to{0.0001 * i, 0, 0, 0, 0, 0};
            ngc::PreparedCommandRecord line;
            line.id = i;
            line.command = ngc::MoveLine{from, to, 180.0};
            line.metadata.pathMode = ngc::ExecutablePathMode::Continuous;
            line.metadata.pathTolerance = 0.00001;
            commands.push_back(line);
            from = to;
        }
        auto geometry = ngc::prepareContinuousGeometry(commands, 0.00001, {});
        require(geometry.has_value(), geometry ? "" : geometry.error());
        const ngc::PreparedGeometrySlice slice{
            .epoch = 73, .sequence = 42, .chain = 7, .commands = commands, .pieces = std::move(geometry->pieces),
        };
        require(planner.enqueuePrepared(slice), planner.lastPreparedEnqueueError());
        require(planner.endPreparedChain(7), "end dense window chain");

        std::unordered_set<ngc::ChunkId> chunks;
        std::unordered_set<ngc::SpanId> spans;
        std::unordered_set<ngc::ExecutionMarkerId> markers;
        const auto checkChunk = [&](const ngc::PlanChunk &chunk, ngc::BranchSequence &branch) {
            require(chunk.epoch == 73 && chunk.predecessorBranch == branch && chunk.id == chunk.branch
                        && chunks.insert(chunk.id).second, "duplicate or disconnected window chunk");
            branch = chunk.branch;
            for (const auto &span : chunk.normalMotion) {
                require(spans.insert(span.id).second, "normal span ID collision");
            }
            for (const auto &span : chunk.stopTail) {
                require(spans.insert(span.id).second, "independent tail span ID collision");
            }
            for (const auto &marker : chunk.markers) {
                require(markers.insert(marker.id).second, "alternative marker ID collision");
            }
        };

        ngc::BranchSequence branch = 0;
        std::size_t normalActivations = 0;
        ngc::WindowId previous = 0;
        bool multiplePackets = false;
        while (planner.windowSize() != 0) {
            const auto result = planner.planWindow();
            require(result && *result && (*result)->window, result ? "missing dense window" : result.error());
            const auto &plan = **result;
            const auto &window = *plan.window;
            require(window.epoch == 73 && window.id > previous && window.predecessor.value_or(0) == previous,
                    "window IDs must identify the preceding moving exit in the same epoch");
            previous = window.id;
            require(window.chain == 7 && window.throughSlice == 42 && window.chainEnded, "missing chain provenance");
            for (const auto &item : plan.items) {
                checkChunk(std::get<ngc::PlanChunk>(item), branch);
            }
            normalActivations += plan.activations.size();
            if (!window.alternative) {
                require(planner.windowSize() == 0, "terminal plan left pending commands");
                break;
            }

            const auto &stop = *window.alternative;
            multiplePackets |= plan.items.size() > 1 && stop.chunks.size() > 1;
            auto stopBranch = branch;
            for (const auto &chunk : stop.chunks) {
                checkChunk(chunk, stopBranch);
            }
            for (const auto &activation : stop.activations) {
                const auto &owner = stop.chunks.at(activation.chunk);
                const auto marker = std::ranges::find(owner.markers, activation.marker, &ngc::ExecutionMarker::id);
                require(marker != owner.markers.end() && owner.normalMotion[marker->span].id == activation.span
                            && marker->parameter == activation.parameter, "alternative activation has no matching polynomial");
            }
            const auto remaining = std::ranges::count_if(stop.remainder.commands, &ngc::PreparedCommandRecord::presentationActivation);
            require(normalActivations + stop.activations.size() + remaining == commands.size(),
                    "stopping must preserve each activation exactly once across the stationary cursor");
        }
        require(multiplePackets && normalActivations == commands.size(), "expected two multi-packet routes with complete normal activation");
    }

    void testReducedSpeedStopProofSize() {
        ngc::TrajectoryLimits limits;
        limits.pathJerk = 500;
        ngc::TrajectoryPlanner planner(limits, 2);
        planner.setContinuousPlanningEffort({.boundaryAccelerationMode = ngc::ContinuousBoundaryAccelerationMode::Spatial});
        planner.reset(1, {});
        ngc::position_t from{};
        std::size_t id = 0;
        for (const double x : {0.02, 0.04, 0.29, 0.54}) {
            const ngc::position_t to{x, 0, 0, 0, 0, 0};
            ngc::PreparedCommandRecord line;
            line.id = ++id;
            line.command = ngc::MoveLine{from, to, 180.0};
            line.metadata.pathMode = ngc::ExecutablePathMode::Continuous;
            line.metadata.pathTolerance = 0.00001;
            auto geometry = ngc::prepareContinuousGeometry(std::array{line}, 0.00001, from);
            require(geometry.has_value(), geometry ? "" : geometry.error());
            geometry->pieces.front().id = id;
            const ngc::PreparedGeometrySlice slice{
                .epoch = 1, .sequence = id, .chain = 1, .commands = {line}, .pieces = geometry->pieces,
            };
            require(planner.enqueuePrepared(slice), planner.lastPreparedEnqueueError());
            from = to;
        }

        // The full-feed stopping estimate would take all three remaining
        // pieces. The reduced speed needs only the split line and its neighbor.
        const auto plan = planner.planWindow(false);
        require(plan && *plan, plan ? "missing reduced-speed cut" : plan.error());
        const auto &stats = planner.diagnostics();
        require(stats.maximumRollingSuffixProbePieces == 2 && stats.rollingSuffixProbeFailures == 0
                    && planner.preparedPieceCount() == 3 && planner.hasRollingContinuation(),
                "short proof must use candidate speed and preserve the complete suffix");
    }

    void testSpatialSuffixStopProof() {
        constexpr std::size_t TARGET = 2;
        const auto enqueueLines = [](ngc::TrajectoryPlanner &planner, const double feed, const bool rolling = true,
                                     const ngc::PreparedPathPiece *stations = nullptr) {
            for (std::size_t id = 1; id <= 4; ++id) {
                const auto x = 8.0 * static_cast<double>(id);
                ngc::PreparedCommandRecord line;
                line.id = id;
                line.command = ngc::MoveLine{{x - 8.0, 0, 0, 0, 0, 0}, {x, 0, 0, 0, 0, 0}, feed};
                line.metadata.pathMode = ngc::ExecutablePathMode::Continuous;
                line.metadata.pathTolerance = 0.01;
                auto geometry = ngc::prepareContinuousGeometry(std::array{line}, 0.01, {x - 8.0, 0, 0, 0, 0, 0});
                require(geometry.has_value(), geometry ? "" : geometry.error());
                geometry->pieces.front().id = id;
                std::vector<ngc::PreparedCommandRecord> records{line};
                if (stations && id == stations->id) {
                    for (const auto distance : {stations->curveFrom, stations->curveTo}) {
                        auto activation = line;
                        activation.id = 100 + records.size();
                        geometry->pieces.front().activationStations.push_back({activation.id, distance});
                        records.push_back(activation);
                    }
                    // Repeat the incoming command's station on the restart side.
                    geometry->pieces.front().activationStations.push_back({101, std::midpoint(stations->curveTo, geometry->pieces.front().curveTo)});
                }
                const ngc::PreparedGeometrySlice slice{
                    .epoch = 1, .sequence = id, .chain = 1, .commands = std::move(records),
                    .pieces = geometry->pieces, .nominalDuration = 480.0 / feed,
                };
                require(planner.enqueuePrepared(slice), planner.lastPreparedEnqueueError());
                require(planner.shouldPlanRollingPrefix() == (rolling && id == 2 * TARGET),
                        "rolling readiness must depend on timing pieces across slices regardless of feed");
            }
        };

        ngc::TrajectoryPlanner fast({}, TARGET);
        fast.reset(1, {});
        enqueueLines(fast, 1200.0);
        fast.reset(2, {});
        require(!fast.shouldPlanRollingPrefix(), "reset must discard the rolling window");

        ngc::TrajectoryLimits wholeLimits;
        wholeLimits.lookaheadDuration = std::numeric_limits<double>::infinity();
        ngc::TrajectoryPlanner whole(wholeLimits, TARGET);
        whole.reset(1, {});
        enqueueLines(whole, 60.0, false);
        require(whole.endPreparedChain(1), "whole-chain diagnostic should accept the chain end");
        const auto complete = whole.planWindow();
        require(complete && *complete && whole.windowSize() == 0 && whole.diagnostics().rollingBoundaryCandidates == 0,
                "whole-chain diagnostics must bypass rolling cuts even at chain end");

        require((*complete)->window && !(*complete)->window->alternative && (*complete)->window->chainEnded
                    && (*complete)->window->normalExit.velocity.length() == 0
                    && (*complete)->window->normalExit.acceleration.length() == 0,
                "terminal windows must certify rest without an alternative");

        // At unit speed the path limits suggest a 0.2 s stop. With the
        // tighter X limit, even constant deceleration needs 0.5 units.
        for (const double acceleration : {10.0, 1.0}) {
            ngc::TrajectoryLimits limits;
            limits.axisAcceleration = {acceleration, 10, 10, 10, 10, 10};
            ngc::TrajectoryPlanner planner(limits, TARGET);
            planner.setContinuousPlanningEffort({.boundaryAccelerationMode = ngc::ContinuousBoundaryAccelerationMode::Spatial});
            planner.reset(1, {});
            enqueueLines(planner, 60.0);
            const auto plan = planner.planWindow(false);
            require(plan && *plan, plan ? "expected a rolling prefix" : plan.error());
            require(planner.preparedPieceCount() == 3 && !planner.shouldPlanRollingPrefix(),
                    "the cut line and two later lines must count once each in the retained suffix");
            const auto &stats = planner.diagnostics();
            const auto &chunk = std::get<ngc::PlanChunk>((*plan)->items.back());
            require(stats.rollingBoundaryCandidates == 1 && stats.rollingSuffixProbeFailures == (acceleration == 1.0 ? 1u : 0u)
                        && std::abs(chunk.branchState.velocity.length() - 1.0) < 1e-8,
                    "extend an insufficient stop proof before reducing the boundary velocity");
            require((*plan)->window && (*plan)->window->alternative && !(*plan)->window->chainEnded,
                    "a moving window must retain the winning suffix even before chain end");
            const auto &stop = *(*plan)->window->alternative;
            require(stats.rollingSuffixProbeTimeLaw.compilation.calls == stats.rollingSuffixProbeFailures + 1,
                    "the winning proof must be compiled exactly once including on extended retry");
            require(!stop.chunks.empty() && stop.chunks.front().predecessorBranch == chunk.branch
                        && stop.chunks.back().stopTailPolicy == ngc::StopTailPolicy::StopAllowed,
                    "alternative must link to the moving branch and end at rest");
            const auto &motion = stop.chunks.back().normalMotion;
            const auto end = ngc::executionSpanEnd(motion[motion.size - 1]);
            require((stop.rest.position - end.position).length() <= 1e-8 && end.velocity.length() <= 1e-10
                        && end.acceleration.length() <= 1e-10 && stop.rest.velocity.length() == 0
                        && stop.rest.acceleration.length() == 0,
                    "the emitted last normal polynomial must reach the certified stationary exit");
            require(!stop.remainder.pieces.empty() && stop.remainder.pieces.front().curve == stop.geometry.pieces.back().curve
                        && stop.remainder.pieces.front().curveFrom == stop.geometry.pieces.back().curveTo,
                    "an interior line stop must own the exact remaining line");

            if (acceleration == 10.0) {
                ngc::TrajectoryPlanner marked(limits, TARGET);
                marked.setContinuousPlanningEffort({.boundaryAccelerationMode = ngc::ContinuousBoundaryAccelerationMode::Spatial});
                marked.reset(1);
                enqueueLines(marked, 60.0, true, &stop.geometry.pieces.front());
                const auto markedPlan = marked.planWindow(false);
                require(markedPlan && *markedPlan && (*markedPlan)->window && (*markedPlan)->window->alternative,
                        "expected a window with activation stations exactly at B and S");
                const auto &route = *(*markedPlan)->window->alternative;
                require((*markedPlan)->activations.size() == 2 && route.activations.size() == 1
                            && route.geometry.commands.at(route.activations.front().input).id == 101
                            && route.activations.front().parameter == 0.0,
                        "activation at B belongs to the outgoing route");
                require(!route.remainder.pieces.empty() && !route.remainder.pieces.front().activationStations.empty()
                            && route.remainder.pieces.front().activationStations.front().command == 102,
                        "activation at interior S must wait for restart");
                const auto &remaining = route.remainder.commands;
                const auto consumed = std::ranges::find(remaining, 101, &ngc::PreparedCommandRecord::id);
                const auto pending = std::ranges::find(remaining, 102, &ngc::PreparedCommandRecord::id);
                require(consumed != remaining.end() && !consumed->presentationActivation
                            && pending != remaining.end() && pending->presentationActivation,
                        "restart must retain the stop command without activating it twice");
            }

            require(planner.endPreparedChain(1), "retained chain must accept its end");
            auto next = planner.planWindow();
            require(next && *next, next ? "missing successor" : next.error());
            const auto &successor = std::get<ngc::PlanChunk>((*next)->items.front());
            require(successor.predecessorBranch == chunk.branch && successor.id > stop.chunks.back().id
                        && successor.normalMotion[0].id > stop.chunks.back().stopTail[stop.chunks.back().stopTail.size - 1].id,
                    "normal successor must bypass alternative IDs while linking to the original branch");
            planner.reset(2);
            require(stop.chunks.front().epoch == 1 && stop.remainder.pieces.back().curveTo > 0,
                    "planner advance and reset must leave the owned window intact");
        }
    }

    void testCollinearJunctionBlendUsesLinearTiming() {
        const ngc::position_t first{-0.8375,4.0929,-1.3,0,0,0};
        const ngc::position_t junction{-0.8375,4.0929,-1.4795,0,0,0};
        const ngc::position_t last{-0.8375,4.0929,-2.1881,0,0,0};
        const auto lineRecord=[](const ngc::PreparedCommandId id,
                                 const ngc::position_t &from,
                                 const ngc::position_t &to,const double feed) {
            ngc::PreparedCommandRecord record;
            record.id=id;
            record.command=ngc::MoveLine{from,to,feed};
            return record;
        };
        const std::array records{
            lineRecord(1,first,junction,80.0),
            lineRecord(2,junction,last,40.0),
        };
        const auto prepared=ngc::prepareContinuousGeometry(records,0.005,first);
        require(prepared.has_value(),prepared?"":prepared.error());
        const auto blend=std::ranges::find_if(prepared->pieces,[](const auto &piece) {
            return piece.kind==ngc::PreparedPieceKind::JunctionBlend;
        });
        require(blend!=prepared->pieces.end()&&blend->curve->geometricallyLinear,
                "a monotone collinear junction blend must retain its spline identity but use "
                "the exact linear timing emitter");
        ngc::CurveEvaluationWorkspace workspace;
        const auto blendStart = ngc::positionAtDistance(
            *blend->curve,blend->curveFrom,workspace);
        const auto blendEnd = ngc::positionAtDistance(
            *blend->curve,blend->curveTo,workspace);
        for (const auto fraction : {0.1,0.25,0.5,0.75,0.9}) {
            const auto actual = ngc::positionAtDistance(
                *blend->curve,
                std::lerp(blend->curveFrom,blend->curveTo,fraction),workspace);
            const ngc::position_t expected{
                std::lerp(blendStart.x,blendEnd.x,fraction),
                std::lerp(blendStart.y,blendEnd.y,fraction),
                std::lerp(blendStart.z,blendEnd.z,fraction),
                std::lerp(blendStart.a,blendEnd.a,fraction),
                std::lerp(blendStart.b,blendEnd.b,fraction),
                std::lerp(blendStart.c,blendEnd.c,fraction),
            };
            require((actual-expected).length() < 1e-11,
                    "a collinear multi-knot spline must invert chord distance "
                    "within its owning knot interval");
        }

        ngc::TrajectoryCompiler compiler({
            .pathAcceleration=20.0,.rapidSpeed=199.8,.arcChordTolerance=0.0001,
            .pathJerk=501.0,
            .axisVelocity={3.333333333,3.333333333,3.333333333,
                           3.333333333,3.333333333,3.333333333},
            .axisAcceleration={20,20,20,20,20,20},
            .axisJerk={501,501,501,501,501,501},
            .axisPosition = {},
        });
        compiler.reset(93,first);
        const auto planned=compiler.compileContinuous(*prepared,0.005);
        require(planned&&*planned,planned?"":planned.error());
        const auto expectedTimingPieces=std::accumulate(prepared->pieces.begin(),
            prepared->pieces.end(),std::size_t{0},[](const std::size_t total,
                                                     const auto &piece) {
                return total+(piece.splineKnotIntervals.empty()
                    ?std::size_t{1}:piece.splineKnotIntervals.size());
            });
        require((*planned)->pieceTiming.size()==expectedTimingPieces,
                "continuous timing should emit one piece per cubic knot interval");
        const auto duration=std::accumulate((*planned)->pieceTiming.begin(),
            (*planned)->pieceTiming.end(),0.0,[](const double total,const auto &piece) {
                return total+piece.duration;
            });
        require(duration<5.0,std::format(
            "collinear feed-transition timing must remain bounded, got {:.6f} seconds",duration));

    }

    void testExecutionPolynomialEvaluation() {
        ngc::AxisPolynomialSpan span;
        span.degree = ngc::ExecutionPolynomialDegree::Quintic;
        span.duration = 2.0;
        span.inverseDuration = 0.5;
        span.inverseDurationSquared = 0.25;
        span.inverseDurationCubed = 0.125;
        span.origin = {10.0, -4.0, 3.0, 0.0, 0.0, 0.0};
        span.coefficients = {
            ngc::position_t{1.0, 0.0, 0.0, 0.0, 0.0, 0.0},
            ngc::position_t{2.0, 0.0, 0.0, 0.0, 0.0, 0.0},
            ngc::position_t{3.0, 0.0, 0.0, 0.0, 0.0, 0.0},
            ngc::position_t{4.0, 0.0, 0.0, 0.0, 0.0, 0.0},
            ngc::position_t{5.0, 0.0, 0.0, 0.0, 0.0, 0.0},
        };
        constexpr auto parameter = 0.4;
        const auto evaluated =
            ngc::evaluateExecutionPolynomial(span, parameter);
        const auto position = 10.0 + parameter * (1.0 + parameter
            * (2.0 + parameter * (3.0 + parameter * (4.0 + parameter * 5.0))));
        const auto velocity = (1.0 + parameter * (4.0 + parameter
            * (9.0 + parameter * (16.0 + parameter * 25.0)))) * 0.5;
        const auto acceleration = (4.0 + parameter
            * (18.0 + parameter * (48.0 + parameter * 100.0))) * 0.25;
        const auto jerk =
            (18.0 + parameter * (96.0 + parameter * 300.0)) * 0.125;
        require(std::abs(evaluated.state.position.x - position) < 1e-12
                    && std::abs(evaluated.state.velocity.x - velocity) < 1e-12
                    && std::abs(evaluated.state.acceleration.x
                        - acceleration) < 1e-12
                    && std::abs(evaluated.jerk.x - jerk) < 1e-12
                    && evaluated.state.position.y == -4.0
                    && evaluated.state.position.z == 3.0,
                "the production quintic span must evaluate PVA and jerk "
                "from normalized local coefficients");
        auto cubic = span;
        cubic.degree = ngc::ExecutionPolynomialDegree::Cubic;
        cubic.coefficients[3] = {};
        cubic.coefficients[4] = {};
        const auto cubicEvaluation =
            ngc::evaluateExecutionPolynomial(cubic, parameter);
        const auto cubicPosition = 10.0 + parameter
            * (1.0 + parameter * (2.0 + parameter * 3.0));
        require(std::abs(cubicEvaluation.state.position.x
                        - cubicPosition) < 1e-12,
                "the degree-aware evaluator should accept padded cubic spans");
    }

    void testShortLineMidpointCurvatureInference() {
        constexpr double DEFLECTION=0.1;
        constexpr double LENGTH=0.02;
        const auto curvature=ngc::spline_detail::inferShortLineMidpointCurvature(
            {std::cos(DEFLECTION),-std::sin(DEFLECTION),0.0},{1.0,0.0,0.0},
            {std::cos(DEFLECTION),std::sin(DEFLECTION),0.0},LENGTH);
        require(curvature.has_value(),
                "consistent short-line turns should infer a midpoint curvature");
        const auto expected=2.0*std::tan(0.5*DEFLECTION)/LENGTH;
        requireNear((*curvature)[0],0.0,
                    "short-line midpoint curvature should remain normal to the line");
        requireNear((*curvature)[1],expected,
                    "short-line midpoint curvature should use the tangent-circle radius");
        requireNear((*curvature)[2],0.0,
                    "planar short-line curvature should remain in its turn plane");
        require(!ngc::spline_detail::inferShortLineMidpointCurvature(
                    {std::cos(DEFLECTION),-std::sin(DEFLECTION),0.0},{1.0,0.0,0.0},
                    {std::cos(DEFLECTION),-std::sin(DEFLECTION),0.0},LENGTH),
                "a reversing short-line turn should retain zero midpoint curvature");
    }

    void testInfiniteJerkTrajectoryTimeMatchesAnalyticLine() {
        constexpr auto infinity=std::numeric_limits<double>::infinity();
        const ngc::InfiniteJerkPathPiece line {
            .length=10.0,
            .velocityLimit=3.0,
            .tangentAt=[](double) { return ngc::position_t{1,0,0,0,0,0}; },
            .curvatureAt=[](double) { return ngc::position_t{}; },
        };
        const auto timed=ngc::infiniteJerkTrajectoryTime(std::span{&line,std::size_t {1}}, {
            .pathAcceleration=2.0,
            .axisVelocity={infinity,infinity,infinity,infinity,infinity,infinity},
            .axisAcceleration={infinity,infinity,infinity,infinity,infinity,infinity},
        },0.0,0.0,{.maximumRefinements=11,.relativeTolerance=1e-7});
        require(timed.has_value(),timed?"":timed.error());
        require(std::abs(timed->duration-29.0/6.0)<5e-6,std::format(
            "infinite-jerk line time should match the analytic trapezoidal profile: "
            "actual={} expected={} error={} intervals={} refinements={}",timed->duration,
            29.0/6.0,timed->estimatedDurationError,timed->intervals,timed->refinements));
        requireNear(timed->maximumVelocity,3.0,
            "infinite-jerk line time should reach its programmed velocity");

        const ngc::InfiniteJerkPathPiece shortLine {
            .length=2.0,
            .velocityLimit=10.0,
            .tangentAt=line.tangentAt,
            .curvatureAt=line.curvatureAt,
        };
        const auto triangular=ngc::infiniteJerkTrajectoryTime(
            std::span{&shortLine,std::size_t {1}}, {
                .pathAcceleration=2.0,
                .axisVelocity={infinity,infinity,infinity,infinity,infinity,infinity},
                .axisAcceleration={infinity,infinity,infinity,infinity,infinity,infinity},
            });
        require(triangular.has_value(),triangular?"":triangular.error());
        requireNear(triangular->duration,2.0,
            "infinite-jerk line time should match the analytic triangular profile");

        const ngc::simulation_detail::ArcReference quarterCircle(ngc::MoveArc {
            {1,0,0,0,0,0},{0,1,0,0,0,0},{},{0,0,1},60.0});
        require(quarterCircle.valid(),"infinite-jerk curvature fixture should be a valid arc");
        const auto curvature=quarterCircle.curvatureAtDistance(quarterCircle.length()/2.0);
        requireNear(curvature.length(),1.0,
            "analytic unit-circle arc-length curvature should have unit magnitude");
        require(std::abs(curvature.x+std::numbers::sqrt2/2.0)<1e-9
                    &&std::abs(curvature.y+std::numbers::sqrt2/2.0)<1e-9,
                "analytic unit-circle curvature should point toward the center");
    }

    void testVerifiedCubicArcSpanCounts() {
        constexpr double TOLERANCE = 0.0001;
        struct ArcCase {
            std::string_view name;
            double radius;
            double sweep;
            double rise;
            std::uint32_t expectedSpans;
        };
        constexpr std::array cases {
            ArcCase { "quarter circle", 1.0, std::numbers::pi / 2.0, 0.0, 12 },
            ArcCase { "half circle", 1.0, std::numbers::pi, 0.0, 24 },
            ArcCase { "major three-quarter circle", 1.0, 3.0 * std::numbers::pi / 2.0, 0.0, 24 },
            ArcCase { "full circle", 1.0, 2.0 * std::numbers::pi, 0.0, 48 },
            ArcCase { "full helical turn", 1.0, 2.0 * std::numbers::pi, 1.0, 48 },
            ArcCase { "large-radius quarter circle", 10.0, std::numbers::pi / 2.0, 0.0, 12 },
        };

        for(const auto &test : cases) {
            const ngc::position_t from { test.radius, 0, 0, 0, 0, 0 };
            const ngc::position_t to {
                test.radius * std::cos(test.sweep), test.radius * std::sin(test.sweep), test.rise, 0, 0, 0,
            };
            ngc::TrajectoryCompiler planner({
                .pathAcceleration = std::numeric_limits<double>::infinity(),
                .rapidSpeed = 120.0,
                .arcChordTolerance = TOLERANCE,
                .axisPosition = {},
            });
            planner.reset(20, from);
            const auto chunk = planner.compile(ngc::MoveArc { from, to, {}, { 0, 0, 1 }, 60.0 });
            require(chunk.has_value(), chunk ? "" : chunk.error());
            require(chunk->normalMotion.size == test.expectedSpans,
                    std::format("{} should compile to {} verified cubic spans, got {}",
                                test.name, test.expectedSpans, chunk->normalMotion.size));

            const auto pathLength = std::hypot(test.radius * test.sweep, test.rise);
            double elapsed = 0.0;
            double maximumError = 0.0;
            for(const auto &span : chunk->normalMotion) {
                for(int sample = 0; sample <= 64; ++sample) {
                    const auto local = static_cast<double>(sample) / 64.0;
                    const auto progress = std::clamp((elapsed + local*span.duration) / pathLength, 0.0, 1.0);
                    const auto actual = evaluateSpan(span, local);
                    const ngc::position_t expected {
                        test.radius * std::cos(test.sweep*progress),
                        test.radius * std::sin(test.sweep*progress),
                        test.rise * progress, 0, 0, 0,
                    };
                    maximumError = std::max(maximumError, ngc::vec3_t {
                        actual.x-expected.x, actual.y-expected.y, actual.z-expected.z,
                    }.length());
                }
                elapsed += span.duration;
            }
            require(maximumError <= TOLERANCE + 1e-10,
                    std::format("{} cubic error {} exceeds tolerance {}", test.name, maximumError, TOLERANCE));
        }
    }

    void testPlannedArcsPreserveCanonicalEndpointContinuity() {
        constexpr double TOLERANCE = 0.0001;
        const ngc::position_t start { 1, 0, 0, 0, 0, 0 };
        const ngc::position_t junction { 0, 1.0004, 0, 0, 0, 0 };
        const ngc::position_t secondEnd { -1.0002, 0, 0, 0, 0, 0 };
        const ngc::MoveArc firstArc { start, junction, {}, { 0, 0, 1 }, 60.0 };
        const ngc::MoveArc secondArc { junction, secondEnd, {}, { 0, 0, 1 }, 60.0 };

        ngc::TrajectoryCompiler planner({
            .pathAcceleration = std::numeric_limits<double>::infinity(),
            .rapidSpeed = 120.0,
            .arcChordTolerance = TOLERANCE,
            .axisPosition = {},
        });
        planner.reset(41, start);
        const auto first = planner.compile(firstArc);
        const auto second = planner.compile(secondArc);
        require(first.has_value(), first ? "" : first.error());
        require(second.has_value(), second ? "" : second.error());
        const auto firstStart = evaluateSpan(first->normalMotion[0], 0.0);
        const auto firstEnd = evaluateSpan(first->normalMotion[first->normalMotion.size-1], 1.0);
        const auto secondStart = evaluateSpan(second->normalMotion[0], 0.0);
        requireNear(firstStart.x, start.x, "rounded arc polynomial should start at canonical X");
        requireNear(firstStart.y, start.y, "rounded arc polynomial should start at canonical Y");
        requireNear(firstEnd.x, junction.x, "rounded arc polynomial should end at canonical X");
        requireNear(firstEnd.y, junction.y, "rounded arc polynomial should end at canonical Y");
        requireNear(firstEnd.x, secondStart.x, "consecutive arcs should have continuous X");
        requireNear(firstEnd.y, secondStart.y, "consecutive arcs should have continuous Y");
        requireNear(ngc::executionSpanEnd(
                        first->normalMotion[first->normalMotion.size - 1])
                        .position.y,
                    junction.y,
                    "cached arc terminal state should preserve the canonical endpoint");

        const ngc::position_t lineEnd { -2, 0, 0, 0, 0, 0 };
        const auto lineAfterArc = planner.compile(ngc::MoveLine { secondEnd, lineEnd, 60.0 });
        require(lineAfterArc.has_value(), lineAfterArc ? "" : lineAfterArc.error());
        const auto secondFinal = evaluateSpan(second->normalMotion[second->normalMotion.size-1], 1.0);
        const auto followingLineStart = evaluateSpan(lineAfterArc->normalMotion[0], 0.0);
        requireNear(secondFinal.x, followingLineStart.x, "arc-to-line junction should have continuous X");
        requireNear(secondFinal.y, followingLineStart.y, "arc-to-line junction should have continuous Y");

        ngc::TrajectoryCompiler lineThenArc({
            .pathAcceleration = std::numeric_limits<double>::infinity(),
            .rapidSpeed = 120.0,
            .arcChordTolerance = TOLERANCE,
            .axisPosition = {},
        });
        const ngc::position_t lineStart { 2, 0, 0, 0, 0, 0 };
        lineThenArc.reset(42, lineStart);
        const auto precedingLine = lineThenArc.compile(ngc::MoveLine { lineStart, start, 60.0 });
        const auto followingArc = lineThenArc.compile(firstArc);
        require(precedingLine.has_value(), precedingLine ? "" : precedingLine.error());
        require(followingArc.has_value(), followingArc ? "" : followingArc.error());
        const auto precedingLineEnd = evaluateSpan(
            precedingLine->normalMotion[precedingLine->normalMotion.size-1], 1.0);
        const auto followingArcStart = evaluateSpan(followingArc->normalMotion[0], 0.0);
        requireNear(precedingLineEnd.x, followingArcStart.x, "line-to-arc junction should have continuous X");
        requireNear(precedingLineEnd.y, followingArcStart.y, "line-to-arc junction should have continuous Y");

        const ngc::simulation_detail::ArcReference reference(firstArc);
        double elapsed = 0.0;
        double maximumError = 0.0;
        for(const auto &span : first->normalMotion) {
            for(int index = 0; index <= 128; ++index) {
                const auto local = static_cast<double>(index)/128.0;
                const auto actual = evaluateSpan(span, local);
                const auto expected = reference.positionAtDistance(elapsed + local*span.duration);
                maximumError = std::max(maximumError, ngc::vec3_t {
                    actual.x-expected.x, actual.y-expected.y, actual.z-expected.z,
                }.length());
            }
            elapsed += span.duration;
        }
        require(maximumError <= TOLERANCE + 1e-10,
                std::format("rounded-radius arc error {} exceeds tolerance {}", maximumError, TOLERANCE));

    }

    void testRoundedRadiusArcPreservesDynamicLimits() {
        constexpr double ACCELERATION = 4.0;
        constexpr double JERK = 8.0;
        ngc::TrajectoryCompiler planner({
            .pathAcceleration = ACCELERATION,
            .rapidSpeed = 120.0,
            .arcChordTolerance = 0.0001,
            .pathJerk = JERK,
            .axisPosition = {},
        });
        const ngc::position_t start { 1, 0, 0, 0, 0, 0 };
        planner.reset(43, start);
        const auto arc = planner.compile(ngc::MoveArc {
            start, { 0, 1.0004, 0, 0, 0, 0 }, {}, { 0, 0, 1 }, 60.0,
        });
        require(arc.has_value(), arc ? "" : arc.error());
        for(const auto &span : arc->normalMotion) {
            require(spanAcceleration(span, 0.0) <= ACCELERATION + 1e-8,
                    "rounded-radius arc should respect acceleration at span start");
            require(spanAcceleration(span, 1.0) <= ACCELERATION + 1e-8,
                    "rounded-radius arc should respect acceleration at span end");
            require(spanJerk(span) <= JERK + 1e-8,
                    "rounded-radius arc should respect the configured jerk limit");
        }
    }

    void testEndpointExactArcReferenceGeometryVariants() {
        constexpr double MISMATCH = 0.0004;
        const std::array arcs {
            ngc::MoveArc { { 1, 0, 0, 0, 0, 0 }, { 0, 1+MISMATCH, 0, 0, 0, 0 }, {}, { 0, 0, 1 }, 60.0 },
            ngc::MoveArc { { 1, 0, 0, 0, 0, 0 }, { 0, -1-MISMATCH, 0, 0, 0, 0 }, {}, { 0, 0, -1 }, 60.0 },
            ngc::MoveArc { { 1, 0, 0, 0, 0, 0 }, { 0, -1-MISMATCH, 0, 0, 0, 0 }, {}, { 0, 0, 1 }, 60.0 },
            ngc::MoveArc { { 1, 0, 0, 0, 0, 0 }, { 1, 0, 0, 0, 0, 0 }, {}, { 0, 0, 1 }, 60.0 },
            ngc::MoveArc { { 1, 0, 0, 0, 0, 0 }, { 0, 1+MISMATCH, 2, 0, 0, 0 }, {}, { 0, 0, 1 }, 60.0 },
            ngc::MoveArc { { 1, 0, 0, 0, 0, 0 }, { 0, 0, 1+MISMATCH, 0, 0, 0 }, {}, { 0, -1, 0 }, 60.0 },
        };
        for(const auto &arc : arcs) {
            ngc::simulation_detail::ArcInverseDiagnostics inverse;
            const ngc::simulation_detail::ArcReference reference(arc,&inverse);
            require(reference.valid(), "arc reference geometry variant should be valid");
            const auto from = reference.positionAtDistance(0.0);
            const auto to = reference.positionAtDistance(reference.length());
            requireNear(from.x, arc.from().x, "arc reference should preserve start X");
            requireNear(from.y, arc.from().y, "arc reference should preserve start Y");
            requireNear(from.z, arc.from().z, "arc reference should preserve start Z");
            requireNear(to.x, arc.to().x, "arc reference should preserve end X");
            requireNear(to.y, arc.to().y, "arc reference should preserve end Y");
            requireNear(to.z, arc.to().z, "arc reference should preserve end Z");
            const auto middleDistance=reference.length()*0.375;
            const auto firstParameter=reference.parameterAtDistance(middleDistance);
            const auto cachedParameter=reference.parameterAtDistance(middleDistance);
            require(firstParameter==cachedParameter&&inverse.exactCacheHits==1,
                    "arc inverse cache should return the bit-exact certified parameter");
            require(inverse.inverseIntegralEvaluations==inverse.newtonIterations
                        &&inverse.iterationLimitHits==0
                        &&inverse.maximumNewtonIterations<=12,
                    "arc geometry variants should retain bounded exact inverse correction");
        }
    }

    void testMockDiagnosticPositionsFollowServoPeriod() {
        const auto positionsAtPeriod = [](const double period) {
            ngc::MockMotionBackend backend;
            ngc::PlanChunk chunk;
            chunk.stopTailPolicy = ngc::StopTailPolicy::StopAllowed;
            chunk.epoch = 4;
            chunk.id = 8;
            chunk.branch = 12;
            require(chunk.normalMotion.push(linearSpan(20, 0.0, 1.0, 0.1)),
                    "diagnostic normal span should fit in a chunk");
            require(chunk.stopTail.push(linearSpan(21, 1.0, 1.0, 0.01)),
                    "diagnostic stop span should fit in a chunk");
            require(backend.trySubmit(ngc::StartRequest { 1, 4 }) == ngc::SubmitResult::Submitted,
                    "diagnostic start request should publish");
            require(backend.tryPublish(chunk) == ngc::PublishResult::Published,
                    "diagnostic chunk should publish");
            backend.runUntilIdle(period);
            const auto trajectory = backend.trajectorySnapshot();
            require(!trajectory.spans.empty(), "mock backend should retain calculated position buffers");
            return trajectory.spans.front().positions;
        };

        const auto coarse = positionsAtPeriod(0.01);
        const auto fine = positionsAtPeriod(0.001);
        require(coarse.size() == 101,
                "diagnostic batching must retain every fixed 1 ms executor position");
        require(fine.size() == 101,
                "a 100 ms span should retain its start and one hundred calculated 1 ms positions");
        require(std::ranges::equal(
                    fine, coarse, [](const auto &left, const auto &right) {
                        return (left - right).length() < 1e-12;
                    }),
                "diagnostic batching must not change fixed-period executor results");
        requireNear(coarse.front().x, 0.0,
                    "diagnostic position buffer should retain the span start");
        requireNear(coarse.back().x, 1.0,
                    "diagnostic position buffer should retain the span end");
    }

    void testMachineConfigurationLoadsTrajectoryLimits() {
        const auto configuration=fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        require(configuration->trajectory.pathAcceleration > 0.0,
                "machine configuration should load a validated path acceleration");
        require(configuration->trajectory.pathJerk > 0.0,
                "machine configuration should load a validated path jerk");
        require(configuration->trajectory.rapidSpeed > 0.0,
                "machine configuration should load and convert a validated rapid velocity");
        require(configuration->trajectory.arcChordTolerance > 0.0,
                "machine configuration should load a validated arc chord tolerance");
        require(configuration->trajectory.lookaheadDuration>0.0,
                "machine configuration should load a positive rolling lookahead duration");
        require(configuration->simulation.servoPeriod>0.0
                    &&configuration->simulation.schedulerPeriod
                        >=configuration->simulation.servoPeriod,
                "machine configuration should load positive compatible simulation periods");
        const auto schedulerTicks=configuration->simulation.schedulerPeriod
            /configuration->simulation.servoPeriod;
        requireNear(schedulerTicks,std::round(schedulerTicks),
                    "configured scheduler period should contain an integer number of servo periods");
        require(configuration->jogging.acceleration>0.0
                    &&configuration->jogging.jerk>0.0,
                "machine configuration should load positive global jog limits");
        require(configuration->feedHold.tangentialAcceleration > 0.0
                    && configuration->feedHold.tangentialJerk > 0.0,
                "machine configuration should load positive feed-hold braking limits");
        require(configuration->pendant.enabled
                    && configuration->pendant.driver == ngc::PendantDriver::VistaCncP2s
                    && configuration->pendant.step.fineDistance > 0.0
                    && configuration->pendant.step.coarseDistance > 0.0
                    && configuration->pendant.velocity.maxVelocityScale > 0.0
                    && configuration->pendant.velocity.maxVelocityScale <= 1.0
                    && configuration->pendant.velocity.fullScaleCountsPerSecond > 0.0
                    && configuration->pendant.velocity.leaseDuration
                        >= configuration->simulation.servoPeriod,
                "machine configuration should load validated VistaCNC P2-S jog settings");
        require(configuration->parameterStores.machine.filename() == "machine_parameters.var"
                    && configuration->parameterStores.simulation.filename()
                        == "simulation_parameters.var"
                    && configuration->parameterStores.machine
                        != configuration->parameterStores.simulation,
                "machine configuration should provide isolated typed parameter-store paths");
        require(configuration->toolTableStores.legacy.filename() == "tool_table.txt"
                    && configuration->toolTableStores.machine.filename()
                        == "machine_tool_table.txt"
                    && configuration->toolTableStores.simulation.filename()
                        == "simulation_tool_table.txt"
                    && configuration->toolTableStores.machine
                        != configuration->toolTableStores.simulation,
                "machine configuration should provide isolated typed tool-table paths");
        const auto executorConfiguration =
            ngc::loadMachineConfiguration(NGC_TEST_DIR "/machine.toml");
        require(executorConfiguration.has_value(),
                executorConfiguration
                    ? "" : executorConfiguration.error());
        require(executorConfiguration->machineExecutor.has_value()
                    && executorConfiguration->machineExecutor
                           ->executable.is_absolute()
                    && !executorConfiguration->machineExecutor
                            ->executable.filename().empty()
                    && executorConfiguration->machineExecutor
                           ->machineConfiguration.filename()
                        == "machine.toml"
                    && executorConfiguration->machineExecutor
                           ->backendConfiguration.has_value()
                    && executorConfiguration->machineExecutor
                           ->backendConfiguration->is_absolute()
                    && !executorConfiguration->machineExecutor
                            ->backendConfiguration->filename().empty()
                    && executorConfiguration->machineExecutor->servoPeriod
                        == 0.001,
                "machine configuration should enable a resolved external Machine executor");

        require(!configuration->coordinates.empty(),
                "machine configuration should load at least one logical coordinate");
        const auto axis = [&](const ngc::Machine::Axis value) -> const ngc::AxisConfiguration & {
            const auto found = std::ranges::find(configuration->axes, value, &ngc::AxisConfiguration::axis);
            require(found != configuration->axes.end(), "configured logical axis should exist");
            return *found;
        };
        const auto component=[](const ngc::Machine::Axis value) {
            switch(value) {
                case ngc::Machine::Axis::X: return &ngc::position_t::x;
                case ngc::Machine::Axis::Y: return &ngc::position_t::y;
                case ngc::Machine::Axis::Z: return &ngc::position_t::z;
                case ngc::Machine::Axis::A: return &ngc::position_t::a;
                case ngc::Machine::Axis::B: return &ngc::position_t::b;
                case ngc::Machine::Axis::C: return &ngc::position_t::c;
            }
            return &ngc::position_t::x;
        };
        for(const auto coordinate:configuration->coordinates) {
            const auto &configured=axis(coordinate);
            require(configured.minimum<configured.maximum&&!configured.joints.empty(),
                    "each logical axis should load a valid range and at least one joint");
            require(configured.maxVelocity>0.0&&configured.maxAcceleration>0.0
                        &&configured.maxJerk>0.0,
                    "each logical axis should load positive independent motion limits");
            const auto member=component(coordinate);
            requireNear(configuration->trajectory.axisPosition.minimum.*member,
                        configured.minimum,
                        "trajectory limits should retain each configured axis minimum");
            requireNear(configuration->trajectory.axisPosition.maximum.*member,
                        configured.maximum,
                        "trajectory limits should retain each configured axis maximum");
            requireNear(configuration->trajectory.axisVelocity.*member,configured.maxVelocity,
                        "trajectory limits should retain each configured axis velocity");
            requireNear(configuration->trajectory.axisAcceleration.*member,configured.maxAcceleration,
                        "trajectory limits should retain each configured axis acceleration");
            requireNear(configuration->trajectory.axisJerk.*member,configured.maxJerk,
                        "trajectory limits should retain each configured axis jerk");
        }

        const auto probingInput=std::ranges::find(
            configuration->digitalInputs,configuration->probing.input,
            &ngc::DigitalInputConfiguration::id);
        require(probingInput!=configuration->digitalInputs.end(),
                "probing should resolve to a configured digital input");
        const auto joint = [&](const ngc::JointId id) -> const ngc::JointConfiguration & {
            const auto found = std::ranges::find(configuration->joints, id, &ngc::JointConfiguration::id);
            require(found != configuration->joints.end(), "configured joint should exist");
            return *found;
        };
        require(!configuration->joints.empty()&&!configuration->homing.groups.empty(),
                "machine configuration should load physical joints and homing groups");
        for(const auto &configuredAxis:configuration->axes)
            for(const auto id:configuredAxis.joints)
                require(joint(id).axis==configuredAxis.axis,
                        "each logical axis should reference matching configured joints");
        for(const auto &configuredJoint:configuration->joints) {
            require(configuredJoint.minimum<configuredJoint.maximum
                        &&configuredJoint.maxVelocity>0.0
                        &&configuredJoint.maxAcceleration>0.0
                        &&configuredJoint.maxJerk>0.0,
                    "each joint should load a valid range and positive motion limits");
            require(configuredJoint.homing.searchVelocity!=0.0
                        &&configuredJoint.homing.latchVelocity!=0.0
                        &&configuredJoint.homing.backoffDistance>0.0,
                    "each joint should load valid homing motion values");
            require(std::ranges::find(configuration->digitalInputs,
                        configuredJoint.homing.input,&ngc::DigitalInputConfiguration::id)
                        !=configuration->digitalInputs.end(),
                    "each joint home input should resolve to a configured digital input");
            const auto groupCount=std::ranges::count_if(configuration->homing.groups,
                [&](const auto &group) { return std::ranges::contains(group.joints,configuredJoint.id); });
            require(groupCount==1,"each configured joint should belong to exactly one homing group");
        }
    }

    void testConfiguredSimulationStartsAtZeroAndHomes() {
        const auto configuration=fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        ngc::MachineSessionManager worker(*configuration);
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        worker.setTickMultiplier(1000);
        auto snapshot = worker.snapshot();
        requireNear(snapshot.machinePosition.x, 0.0, "Simulation should start with X at zero");
        requireNear(snapshot.machinePosition.y, 0.0, "Simulation should start with Y at zero");
        requireNear(snapshot.machinePosition.z, 0.0, "Simulation should start with Z at zero");
        requireNear(snapshot.machinePosition.a, 0.0, "Simulation should start with A at zero");
        requireNear(snapshot.machinePosition.b, 0.0, "Simulation should start with B at zero");
        requireNear(snapshot.machinePosition.c, 0.0, "Simulation should start with C at zero");
        require(worker.home(authority), "configured simulated homing should start");
        for(int attempt = 0; attempt < 5000
            && snapshot.status != ngc::SimulationStatus::Completed
            && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Completed,
                std::format("configured simulated homing should complete: {}", snapshot.error));
        const auto configuredHome = [&](const ngc::Machine::Axis axis) {
            double sum = 0.0;
            std::size_t count = 0;
            for(const auto &joint : configuration->joints) if(joint.axis == axis) {
                sum += joint.homing.homePosition;
                ++count;
            }
            require(count != 0, "homing regression axis should have a configured joint");
            return sum / count;
        };
        requireNear(snapshot.machinePosition.x, configuredHome(ngc::Machine::Axis::X),
                    "X should finish at its configured home position");
        requireNear(snapshot.machinePosition.y, configuredHome(ngc::Machine::Axis::Y),
                    "both Y joints should finish squared at their configured home position");
        requireNear(snapshot.machinePosition.z, configuredHome(ngc::Machine::Axis::Z),
                    "Z should finish at its configured home position");
        const auto toolPose = ngc::simulationToolPose(snapshot);
        require(toolPose.geometry.number == 0,
                "homing without a loaded tool should retain the no-tool presentation state");
        requireNear(toolPose.tipPosition.x, snapshot.machinePosition.x,
                    "the no-tool position marker should track the machine position");
        worker.join();
    }

    void testMachineSessionRequiresHomingBeforeProgramAndMdi() {
        auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        configuration->homing.requireBeforeMotion = true;
        configuration->simulation.schedulerPeriod =
            configuration->simulation.servoPeriod;
        ngc::MachineSessionManager worker(*configuration);
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority),
                "homing-required Simulation should power on explicitly");
        worker.setTickMultiplier(1000);

        const auto unhomedProgram = worker.start(
            authority, {{"G53 G1 F600 X0.01\n", "unhomed-program.ngc"}}, {});
        require(!unhomedProgram
                    && unhomedProgram.rejection
                        == ngc::SessionCommandRejection::HomingRequired,
                "configured homing policy should reject an unhomed program");
        const auto unhomedMdi = worker.start(
            authority, {{"G53 G1 F600 X0.01\n", "<MDI>"}}, {}, true);
        require(!unhomedMdi
                    && unhomedMdi.rejection
                        == ngc::SessionCommandRejection::HomingRequired,
                "configured homing policy should reject unhomed MDI");
        require(worker.snapshot().machineActivity == ngc::MachineActivity::Idle,
                "rejected unhomed execution must not acquire the machine session");

        require(worker.home(authority),
                "homing-required Simulation should begin homing");
        auto snapshot = worker.snapshot();
        for (auto attempt = 0; attempt < 5000
             && snapshot.status != ngc::SimulationStatus::Completed
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Completed,
                std::format("required homing should complete: {}", snapshot.error));

        const auto waitForProgram = [&](const std::string_view failure) {
            auto programSnapshot = worker.snapshot();
            for (auto attempt = 0; attempt < 5000
                 && programSnapshot.status != ngc::SimulationStatus::Completed
                 && programSnapshot.status != ngc::SimulationStatus::Error; ++attempt) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                programSnapshot = worker.snapshot();
            }
            require(programSnapshot.status == ngc::SimulationStatus::Completed,
                    std::format("{}: {}", failure, programSnapshot.error));
        };
        require(worker.start(
                    authority, {{"G53 G1 F600 X0.01\n", "homed-program.ngc"}}, {}),
                "homed session should admit a program");
        waitForProgram("homed program should complete");
        require(worker.start(
                    authority, {{"G53 G1 F600 X0.02\n", "<MDI>"}}, {}, true),
                "homed session should admit MDI");
        waitForProgram("homed MDI should complete");

        worker.setTickMultiplier(1);
        require(worker.home(authority),
                "homed session should admit a new homing attempt");
        require(worker.snapshot().homedJoints == 0,
                "accepting re-homing should immediately invalidate prior homing confidence");
        snapshot = worker.snapshot();
        for (auto attempt = 0; attempt < 5000
             && !snapshot.hasActiveMotion
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.hasActiveMotion,
                std::format("re-homing should begin moving before Stop: {}", snapshot.error));
        require(worker.stop(authority),
                "re-homing should accept a controlled Stop");
        for (auto attempt = 0; attempt < 5000
             && snapshot.status != ngc::SimulationStatus::Stopped
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Stopped
                    && snapshot.homedJoints == 0,
                std::format("stopped re-homing must remain unhomed: {}", snapshot.error));
        const auto afterStoppedRehome = worker.start(
            authority, {{"G53 G1 F600 X0.03\n", "stopped-rehome.ngc"}}, {});
        require(!afterStoppedRehome
                    && afterStoppedRehome.rejection
                        == ngc::SessionCommandRejection::HomingRequired,
                "stopped re-homing must restore the program admission gate");
        worker.join();
    }

    void testMachineSessionManagerStopBrakesHomingAtRest() {
        auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        configuration->simulation.schedulerPeriod =
            configuration->simulation.servoPeriod;
        ngc::MachineSessionManager worker(*configuration);
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");
        require(worker.home(authority),
                "controlled homing-stop regression should start homing");

        auto snapshot = worker.snapshot();
        for (auto attempt = 0; attempt < 5000
             && !snapshot.hasActiveMotion
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.hasActiveMotion,
                std::format("homing should begin moving before Stop: {}",
                            snapshot.error));

        worker.stop(authority);
        for (auto attempt = 0; attempt < 5000
             && snapshot.status != ngc::SimulationStatus::Stopped
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Stopped,
                std::format("homing Stop should finish at rest: {}",
                            snapshot.error));
        for (const auto &joint : configuration->joints) {
            require(std::abs(snapshot.joints.velocity[joint.id]) <= 1e-10
                        && std::abs(snapshot.joints.acceleration[joint.id]) <= 1e-10,
                    "homing Stop should publish every participating joint at rest");
        }
        require(snapshot.homedJoints == 0,
                "stopping homing early must not mark unfinished joints as homed");
        worker.join();
    }

    void testMachineSessionManagerJogsCoupledJointsBeforeHoming() {
        auto configuration=fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        configuration->simulation.schedulerPeriod = configuration->simulation.servoPeriod;
        ngc::MachineSessionManager worker(*configuration);
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");

        const auto axis = std::ranges::find(configuration->axes, ngc::Machine::Axis::Y,
                                            &ngc::AxisConfiguration::axis);
        require(axis != configuration->axes.end(), "pre-home jog test should find configured Y");
        ngc::JointMask joints = 0;
        double jerk = std::numeric_limits<double>::infinity();
        for(const auto id : axis->joints) {
            joints |= static_cast<ngc::JointMask>(ngc::JointMask { 1 } << id);
            const auto joint = std::ranges::find(configuration->joints, id,
                                                 &ngc::JointConfiguration::id);
            require(joint != configuration->joints.end(), "Y jog group joint should be configured");
            jerk = std::min(jerk, joint->maxJerk);
        }
        const ngc::StartContinuousJogRequest request {
            .id = 100,
            .jog = 200,
            .target = { ngc::JogTargetType::JointGroup, ngc::AxisId::Y, joints },
            .signedVelocity = 0.5,
            .limits = { axis->maxVelocity, configuration->jogging.acceleration,
                        configuration->jogging.jerk },
            .stopLimits = { axis->maxVelocity, axis->maxAcceleration, jerk },
            .leaseTicks = 5,
        };
        require(worker.startJog(authority, ngc::ControlRequest { request }),
                "coupled Y jogging should be allowed before homing");

        auto snapshot = worker.snapshot();
        for(int attempt = 0; attempt < 2000
            && snapshot.status != ngc::SimulationStatus::Completed
            && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Completed,
                std::format("pre-home coupled jog should stop safely: {}", snapshot.error));
        require(snapshot.lastJogStopReason == ngc::JogStopReason::LeaseExpired,
                "worker should expose backend lease expiry as the jog stop reason");
        require(snapshot.homedJoints == 0,
                "joint jogging must not falsely mark the machine as homed");
        require(snapshot.machinePosition.y > 0.0,
                "pre-home coupled jogging should visibly move the simulated Y axis");
        requireNear(snapshot.joints.position[1], snapshot.joints.position[2],
                    "pre-home coupled Y jogging should keep both ball-screw joints together");
        worker.join();
    }

    void testMachineSessionManagerStopBrakesJogAtRest() {
        auto configuration = fixtureMachineConfiguration();
        require(configuration.has_value(), configuration ? "" : configuration.error());
        configuration->simulation.schedulerPeriod =
            configuration->simulation.servoPeriod;
        ngc::MachineSessionManager worker(*configuration);
        const auto authority = worker.state().authority;
        require(worker.powerOn(authority), "Simulation should power on explicitly");

        const auto axis = std::ranges::find(configuration->axes, ngc::Machine::Axis::X,
                                            &ngc::AxisConfiguration::axis);
        require(axis != configuration->axes.end(),
                "controlled jog-stop regression should find configured X");
        const auto joint = std::ranges::find(configuration->joints, axis->joints.front(),
                                             &ngc::JointConfiguration::id);
        require(joint != configuration->joints.end(),
                "controlled jog-stop regression should find the X joint");
        const ngc::StartContinuousJogRequest request {
            .id = 300,
            .jog = 400,
            .target = {
                ngc::JogTargetType::JointGroup,
                ngc::AxisId::X,
                static_cast<ngc::JointMask>(ngc::JointMask { 1 } << joint->id),
            },
            .signedVelocity = 0.5,
            .limits = {
                axis->maxVelocity,
                configuration->jogging.acceleration,
                configuration->jogging.jerk,
            },
            .stopLimits = {
                axis->maxVelocity,
                axis->maxAcceleration,
                joint->maxJerk,
            },
            .leaseTicks = 10000,
        };
        require(worker.startJog(authority, ngc::ControlRequest { request }),
                "controlled jog-stop regression should start jogging");

        auto snapshot = worker.snapshot();
        for (auto attempt = 0; attempt < 5000
             && std::abs(snapshot.joints.velocity[joint->id]) <= 1e-4
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(std::abs(snapshot.joints.velocity[joint->id]) > 1e-4,
                std::format("jog should begin moving before Stop: {}",
                            snapshot.error));

        worker.stop(authority);
        for (auto attempt = 0; attempt < 5000
             && snapshot.status != ngc::SimulationStatus::Stopped
             && snapshot.status != ngc::SimulationStatus::Error; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            snapshot = worker.snapshot();
        }
        require(snapshot.status == ngc::SimulationStatus::Stopped,
                std::format("session Stop should finish jogging at rest: {}",
                            snapshot.error));
        require(snapshot.lastJogStopReason == ngc::JogStopReason::RequestedStop,
                "session Stop should use the backend's constrained jog-stop path");
        require(std::abs(snapshot.joints.velocity[joint->id]) <= 1e-10
                    && std::abs(snapshot.joints.acceleration[joint->id]) <= 1e-10,
                "session Stop should publish the jog joint at rest");
        worker.join();
    }

    void testProbeCompilesAsBackendOwnedTriggeredMove() {
        constexpr double ACCELERATION = 2.0;
        constexpr double JERK = 10.0;
        ngc::TrajectoryCompiler planner({
            .pathAcceleration = ACCELERATION,
            .rapidSpeed = 100.0,
            .arcChordTolerance = 0.0001,
            .pathJerk = JERK,
            .axisVelocity = { std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity(), 0.1,
                std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity() },
            .axisAcceleration = { std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity(), 0.5,
                std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity() },
            .axisJerk = { std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity(), 1.0,
                std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity() },
            .axisPosition = {},
        });
        planner.reset(3, {});
        const ngc::ProbeMove probeCommand {
            77, {}, { 0, 0, -1, 0, 0, 0 }, 10.0, true, false };
        const auto move = planner.compileTriggeredMove(probeCommand);
        require(move.has_value(), move ? "" : move.error());
        require(move->moveId == 77, "triggered move should retain the interpreter probe ID");
        requireNear(move->target.z, -1.0, "triggered move should retain its machine target");
        requireNear(std::abs(move->limits.velocity.z), 0.1,
                    "triggered moves should use the limiting physical-axis velocity");
        requireNear(std::abs(move->limits.acceleration.z), 0.5,
                    "triggered moves should use the limiting physical-axis acceleration");
        requireNear(std::abs(move->limits.jerk.z), 1.0,
                    "triggered moves should use the limiting physical-axis jerk");

        ngc::MockMotionBackend backend;
        require(backend.trySubmit(ngc::StartRequest { 1, 3 }) == ngc::SubmitResult::Submitted,
                "triggered-move backend should start");
        require(backend.configureSyntheticInput(move->moveId, { 0, 0, -0.5, 0, 0, 0 }),
                "mock input transition should publish outside the production RT interface");
        require(backend.tryPublish(ngc::ExecutionItem { *move }) == ngc::PublishResult::Published,
                "triggered move should publish through the unified execution transport");
        ngc::ExecutionSnapshot previous;
        bool havePrevious = false;
        double maximumAcceleration = 0.0;
        double maximumJerk = 0.0;
        for(int tick = 0; tick < 100000; ++tick) {
            backend.advanceTick(0.001, true);
            ngc::ExecutionSnapshot snapshot;
            while(backend.tryTakeSnapshot(snapshot)) {
                const auto norm = [](const ngc::position_t &value) {
                    return std::sqrt(value.x*value.x + value.y*value.y + value.z*value.z
                        + value.a*value.a + value.b*value.b + value.c*value.c);
                };
                maximumAcceleration = std::max(maximumAcceleration, norm(snapshot.commanded.acceleration));
                if(havePrevious)
                    maximumJerk = std::max(maximumJerk,
                        norm(snapshot.commanded.acceleration - previous.commanded.acceleration) / 0.001);
                previous = snapshot;
                havePrevious = true;
            }
            if(havePrevious && previous.state == ngc::BackendState::Held) break;
        }
        bool completed = false;
        ngc::TriggeredMoveCompleted result{};
        ngc::ExecutionEvent event;
        while(backend.tryTakeEvent(event)) if(const auto *value = std::get_if<ngc::TriggeredMoveCompleted>(&event)) {
            completed = true;
            result = *value;
        }
        require(completed && result.status == ngc::TriggeredMoveStatus::Triggered,
                "mock input transition should complete the triggered move");
        require(result.triggerState.position.z <= -0.5 && result.triggerState.position.z > -0.51,
                "trigger state should be latched on the first servo sample after contact");
        require(result.stoppedState.position.z < result.triggerState.position.z,
                "triggered motion should overshoot contact while stopping within constraints");
        require(maximumAcceleration <= ACCELERATION * 1.001,
                "triggered approach and stop should respect the configured acceleration limit");
        require(maximumJerk <= JERK * 1.02,
                std::format("triggered approach and stop should respect the configured jerk limit ({})", maximumJerk));
        const auto diagnostics = backend.trajectorySnapshot();
        require(diagnostics.spans.size() >= 2 && diagnostics.spans.back().stopTail,
                "triggered stop should be retained in the reusable diagnostic position buffer");
    }

    void testDualScrewJointMoveStopsEachMotorOnItsOwnSwitch() {
        ngc::TriggeredJointMove move;
        move.epoch = 9;
        move.id = 1;
        move.branch = 1;
        move.moveId = 400;
        move.joints = (ngc::JointMask{1} << 0) | (ngc::JointMask{1} << 1);
        move.targetMode = ngc::JointTargetMode::Relative;
        move.target[0] = 2.0;
        move.target[1] = 2.0;
        for(const ngc::JointId joint : { ngc::JointId{0}, ngc::JointId{1} }) {
            move.limits.velocity[joint] = 1.0;
            move.limits.acceleration[joint] = 2.0;
            move.limits.jerk[joint] = 10.0;
        }
        require(move.triggers.push({ 0, 10, ngc::InputCondition::Active }),
                "first Y joint trigger should fit");
        require(move.triggers.push({ 1, 11, ngc::InputCondition::Active }),
                "second Y joint trigger should fit");
        move.triggerRequired = true;

        ngc::MockMotionBackend backend;
        require(backend.trySubmit(ngc::EnableRequest { 1 }) == ngc::SubmitResult::Submitted,
                "joint backend should enable into held state");
        backend.advance(0.0);
        ngc::JointVector initial{};
        initial[0] = 5.0;
        initial[1] = 5.0;
        require(backend.trySubmit(ngc::SetJointPositionRequest { 2, move.joints, initial })
                    == ngc::SubmitResult::Submitted,
                "arbitrary pre-home joint coordinates should be accepted while held");
        backend.advance(0.0);
        require(backend.trySubmit(ngc::StartRequest { 3, 9 }) == ngc::SubmitResult::Submitted,
                "joint backend should start");
        require(backend.configureSyntheticJointInput(move.moveId, 0, 5.7),
                "first Y home switch should configure");
        require(backend.configureSyntheticJointInput(move.moveId, 1, 6.0),
                "second Y home switch should configure");
        require(backend.tryPublish(ngc::ExecutionItem { move }) == ngc::PublishResult::Published,
                "joint triggered move should publish");

        bool sawIndependentStop = false;
        ngc::ExecutionSnapshot latest;
        for(int tick = 0; tick < 10000; ++tick) {
            backend.advanceTick(0.001, true);
            ngc::ExecutionSnapshot snapshot;
            while(backend.tryTakeSnapshot(snapshot)) {
                latest = snapshot;
                if(std::abs(snapshot.commandedJoints.velocity[0]) <= 1e-9
                   && snapshot.commandedJoints.position[0] > 5.7
                   && snapshot.commandedJoints.velocity[1] > 1e-6)
                    sawIndependentStop = true;
            }
            if(latest.state == ngc::BackendState::Held) break;
        }

        bool completed = false;
        ngc::TriggeredJointMoveCompleted result{};
        ngc::ExecutionEvent event;
        while(backend.tryTakeEvent(event))
            if(const auto *value = std::get_if<ngc::TriggeredJointMoveCompleted>(&event)) {
                completed = true;
                result = *value;
            }
        require(completed && result.status == ngc::TriggeredMoveStatus::Triggered,
                "both Y joints should complete from their own switch transitions");
        require(result.triggeredJoints == move.joints,
                "joint completion should identify both triggered Y motors");
        require(sawIndependentStop,
                "the first Y motor should remain stopped while the second continues toward its switch");
        require(result.triggerState.position[0] >= 5.7 - 1e-9 && result.triggerState.position[0] < 5.71,
                std::format("first Y motor should latch its own switch position ({})",
                            result.triggerState.position[0]));
        require(result.triggerState.position[1] >= 6.0 - 1e-9 && result.triggerState.position[1] < 6.01,
                std::format("second Y motor should latch its own switch position ({})",
                            result.triggerState.position[1]));
        require(result.stoppedState.position[0] > result.triggerState.position[0]
               && result.stoppedState.position[1] > result.triggerState.position[1],
                "each Y motor should decelerate after its switch transition");
        require(std::abs(result.stoppedState.velocity[0]) <= 1e-12
               && std::abs(result.stoppedState.velocity[1]) <= 1e-12,
                "both Y motors should be stationary when joint completion is reported");

        ngc::JointVector squared{};
        require(backend.trySubmit(ngc::SetJointPositionRequest { 4, move.joints, squared })
                    == ngc::SubmitResult::Submitted,
                "held-state joint position request should publish");
        backend.advance(0.0);
        bool positionSet = false;
        while(backend.tryTakeEvent(event))
            if(const auto *completedRequest = std::get_if<ngc::RequestCompleted>(&event))
                if(completedRequest->request == 4) positionSet = completedRequest->succeeded;
        require(positionSet, "squaring offsets should be established only after both joints are held");
    }

    void testMotionWordSynchronizationPolicy() {
        struct Case {
            std::string_view expression;
            bool shouldSynchronize;
        };
        for(const auto &[expression, shouldSynchronize] : {
                Case { "[1]", false },
                Case { "[1 + 1]", false },
                Case { "[#5400]", true },
                Case { "#5400", true },
            }) {
            ngc::InterpreterSession session(UNIT, ngc::InterpretationMode::Simulation);
            compileSession(session, std::format("G1 F60 X0.5\nG1 X{}\n", expression));

            bool sawFirstMotion = false;
            for(int guard = 0; guard < 20 && !sawFirstMotion; ++guard) {
                const auto event = session.nextWithBlocks([](const auto &callback) { callback(); });
                sawFirstMotion = std::holds_alternative<ngc::MachineCommand>(event);
            }
            require(sawFirstMotion, "bracket synchronization test should emit its preceding motion");

            bool synchronized = false;
            bool emittedSecondMotion = false;
            for(int guard = 0; guard < 20 && !synchronized && !emittedSecondMotion; ++guard) {
                const auto event = session.nextWithBlocks([](const auto &callback) { callback(); });
                synchronized = std::holds_alternative<ngc::InterpreterWaitingForSynchronization>(event);
                emittedSecondMotion = std::holds_alternative<ngc::MachineCommand>(event);
            }
            require(synchronized == shouldSynchronize,
                    std::format("motion word {} synchronization policy mismatch", expression));
            require(emittedSecondMotion != shouldSynchronize,
                    std::format("motion word {} emitted at the wrong side of synchronization", expression));
        }
    }
}

int main() {
    try {
        testMachineAxisPositionComponentAccess();
        testMemoryStackBounds();
        testNumericParameterAddressesMustBeIntegers();
        testPersistentParameterCodec();
        testPersistentParameterFilesAreAtomicAndIsolated();
        testSessionCommandQueueIsBoundedAndOrdered();
        testMachineSessionOwnsPowerActivityAndExecutionEpoch();
        testMachineSessionOwnsControllerDataPersistence();
        testMachineSessionManagerOwnsStandaloneSimulation();
        testMachineSessionManagerRoutesDualSessionControl();
        testMachineSessionManagerBranchesMachineIntoIsolatedSimulation();
        testMachineSessionCheckpointRequiresAndCopiesHoming();
        testMachineSessionManagerPublishesOwnedParameterSnapshot();
        testPreviewImportsSelectedPersistentWorkOffsets();
        testMachineSessionViewDerivesOperatorControls();
        testProgramControlsRequireFreshAcknowledgement();
        testDelayedSnapshotReaderSeesCompletedMotion();
        testInProcessSimulationRuntimePersistsAcrossTimedEpochs();
        testInProcessSimulationServiceRequestsSerializeEmergencyStop();
#ifdef __linux__
        testHostedExecutorRuntimeOwnsFixedPeriodLifecycle();
        testFrontendLossDisablesRunningExecutorWithoutPlan();
        testIpcBridgeShutdownContinuesForwardedDemandGeneration();
        testHostedExecutorRuntimePublishesBoundedTiming();
        testHostedExecutorRuntimeReportsIoFault();
        testHostedExecutorRuntimeWaitsForIoExecutionReadiness();
        testHostedExecutorRuntimeMakesDirectStopTerminalAndSafe();
        testMachineSessionRejectsUnverifiedSafeShutdown();
        testProductionExecutorTimingBackpressureDoesNotBlockServo();
#endif
        testHomingControllerOwnsBackendNeutralSequence();
        testHomingControllerRejectsSwitchThatRemainsActiveAfterBackoff();
        testJoggingControllerQuiescesAfterControlBackpressure(
            FailingControlBackend::Failure::JogUpdate);
        testJoggingControllerQuiescesAfterControlBackpressure(
            FailingControlBackend::Failure::JogStop);
        testJoggingControllerQuiescesAfterControlBackpressure(
            FailingControlBackend::Failure::JogUpdateAndStopDemand);
        testHomingControllerQuiescesAfterPostStartFailure();
#ifdef __linux__
        testHostedExecutorRuntimeRunsHomingController();
#endif
        testMachineSessionOwnsBackendNeutralServiceOperations();
        testMissingHomingSwitchFaultsSessionAndRejectsRetry();
        testSimulationPersistsCoordinateSystemAtCompletion();
        testToolTableLoadsFinalLineWithoutNewline();
        testToolTableRejectsDuplicateToolNumbers();
        testToolTableMigrationCreatesIsolatedStores();
        testSimulationG10L11PersistsOnlySimulationToolTable();
        testNumericParsingRejectsTrailingGarbage();
        testLexerRejectsIncompleteOperators();
        testFileHelpersHandleEmptyAndFailedIo();
        testRapidAndFeedMove();
        testMachineCommandMotionHelpers();
        testG64IsAnInertPathModeFlag();
        testG64BlendScaleGeometryProgramIsValid();
        testFeedMotionRequiresFeedrate();
        testUnsupportedCodesProduceInterpreterErrors();
        testProgramEndAndDeletedBlocks();
        testModalSpindleSpeedChanges();
        testIntegerValuedWordsRejectInvalidValues();
        testM6UsesModalToolSelectionAndRejectsInvalidSelection();
        testFailedBlockRollsBackMachineState();
        testMachineCheckpointRestoresCanonicalState();
        testInterpreterCancellationInterruptsEvaluation();
        testPresentationTrackerActivatesMarkersInExecutionOrder();
        testPresentationTrackerDefersBlockCompletionAndResetsState();
        testMachineSessionManagerStartsSimulationPlayback();
        testSimulationPresentationFollowsNestedToolChangeExecution();
        testSimulationToolPoseFollowsMotionAfterCalibratingToolChange();
        testAdaptivePocketsStartsSimulation();
        testTimedSimulationRefillsMultiPacketContinuousBatch();
        testDenseRollingRefill();
        testTimedSimulationPublishesSnapshotsDuringPlanning();
        testImmediatePreviewBuildsGeometryWithoutTrajectoryExecution();
        testGeometryProducerBlendsAcrossMotionModeChanges();
        testGeometryProducerPreparesExactStopPreviewSlices();
        testModalG64RapidsRemainExactPreparedMotion();
        testZeroLengthFeedBetweenPreparedMotionChains();
        testGeometryPreviewResolvesProbeAtCanonicalTarget();
        testAdaptivePocketsGeometryPreviewAvoidsTrajectoryExecution();
        testShortClusterSharedBoundary();
        testIncrementalGeometryDefersAndDoesNotRebuildAnchorSection();
        testSimulationDriverFailureAppearsInGuiStatusStream();
        testMockBackendFeedHoldBrakesAlongActiveTrajectory();
        testMockBackendControlledStopBrakesAndCannotResume();
        testDriverFailureStopsAndAbortsBeforeBecomingTerminal();
        testMockBackendFeedHoldPausesAndResumesProbeApproach();
        testMockBackendProbeContactDuringFeedHoldStopIsDetected();
        testMachineSessionManagerFeedHoldReachesPausedAtRest();
        testMachineSessionManagerStopBrakesAndAbandonsProgram();
        testMachineSessionManagerFeedHoldResumesProbeApproach();
        testMachineSessionManagerReconcilesEarlyProbeBeforeG64Motion();
        testMachineSessionManagerProbeContactSupersedesFeedHold();
        test1001PreviewCompletesBoundedly();
        testSingleShortEntityClusterRetainsMidpointControl();
        test1002PreparedSliceBoundaries();
        testMdiToolChangeUsesAutoloadPrograms();
        testMachineSessionManagerPersistsSimulationAcrossPowerCycle();
        testNormalProgramStartsAtRetainedBackendPosition();
        testSharedWindowPlayback();
        testSharedWindowPlayback(true);
        testSimulationProgramElapsedTimeIsPlaybackSpeedIndependent();
        testInterpreterStatusMessagesPreserveOrder();
        testAlertAndM0RequireExplicitProgramResume();
        testSimulationM0PublishesAlertAndResumes();
        testM6RejectsMissingToolBeforeCallingRoutine();
        testM6TreatsZeroRoutineReturnAsFatal();
        testM6RoutineInterpreterErrorRemainsFatal();
        testM6RestoresModalCheckpointAndPreservesCalibration();
        testArcUsesModalFeedrate();
        testArcCenterDistanceModes();
        testIncrementalMove();
        testBeginProgramRunResetsRuntimeState();
        testProgramAbortResetPreservesPhysicalTool();
        testLinearUnitConversion();
        testToolLengthCompensation();
        testG10L11CalibratesToolAgainstG593();
        testG10L11RequiresSynchronization();
        testToolLengthCompensationUsesActiveTool();
        testToolLengthCompensationWithWorkOffset();
        testG53BypassesWorkOffsetButRetainsToolOffset();
        testG53RequiresLinearMotion();
        testArcAllowsOmittedZeroCenterOffsets();
        testArcGeometryValidation();
        testArcRadiusMismatchIsRecoverableInterpreterError();
        testInterpreterSessionOwnsCompilationAndExecution();
        testInterpreterTaskVariable();
        testIncrementalSessionControlFlow();
        testProbeCommandAndBarrier();
        testAutomaticToolChangeReachesProbeBarrier();
        testSpscChannelIsBoundedAndOrdered();
        testOwningSpscChannelTransfersMoveOnlyValues();
        testMockMotionBackendUsesProductionTransportContract();
        testImmediateDrainFaultsWithStaleDescendants();
        testMockBackendEmitsOrderedInSpanExecutionMarkers();
        testContinuousMarkerBoundPacketsExecuteWithoutIntermediateStops();
        testJogControlUsesBoundedBackendTransport();
        testMockBackendAdvancesOneFixedServoTick();
        testInProcessBackendConformance();
#ifdef __linux__
        testProductionExecutorBackendConformance();
#endif
        testExactStopPlannerCompilesLinesAndArcs();
        testTrajectoryCompilerRejectsAxisPositionLimitViolations();
        testIndependentTailRejectsFeasibleOnPathStop();
        testInfiniteJerkTrajectoryTimeMatchesAnalyticLine();
        testExactStopPlannerEnforcesIndependentAxisLimits();
        testPreparedArcJunctionMatchesSourceCurvature();
        testPreparedLineJunctionRetainsExactEndpointCurvature();
        testNoneSplineSmoothingPreservesCubicControls();
        using Mode = ngc::ContinuousBoundaryAccelerationMode;
        for (const auto mode : {Mode::Zero, Mode::Optimized, Mode::Spatial}) {
            require(ngc::parseBoundaryAccelerationMode(name(mode)) == mode,
                    "boundary acceleration mode names should round-trip");
        }
        require(!ngc::parseBoundaryAccelerationMode("unknown"), "unknown modes should fail");
        testClusterSplinePreparesKnotIntervalSamplesAndFeeds(Mode::Optimized);
        testClusterSplinePreparesKnotIntervalSamplesAndFeeds(Mode::Spatial);
        testExecutionPolynomialEvaluation();
        testSpatialSuffixStopProof();
        testRollingPrefixFailureReuse();
        testOwnedRollingWindows();
        testReducedSpeedStopProofSize();
        testCollinearJunctionBlendUsesLinearTiming();
        testShortLineMidpointCurvatureInference();
        testVerifiedCubicArcSpanCounts();
        testPlannedArcsPreserveCanonicalEndpointContinuity();
        testRoundedRadiusArcPreservesDynamicLimits();
        testEndpointExactArcReferenceGeometryVariants();
        testMockDiagnosticPositionsFollowServoPeriod();
        testMachineConfigurationLoadsTrajectoryLimits();
        testConfiguredSimulationStartsAtZeroAndHomes();
        testMachineSessionRequiresHomingBeforeProgramAndMdi();
        testMachineSessionManagerStopBrakesHomingAtRest();
        testMachineSessionManagerJogsCoupledJointsBeforeHoming();
        testMachineSessionManagerStopBrakesJogAtRest();
        testProbeCompilesAsBackendOwnedTriggeredMove();
        testDualScrewJointMoveStopsEachMotorOnItsOwnSwitch();
        testMotionWordSynchronizationPolicy();
    } catch(const std::exception &error) {
        std::cerr << "ngc_tests failed: " << error.what() << '\n';
        return 1;
    }

    std::cout << "ngc_tests passed\n";
    return 0;
}
