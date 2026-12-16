#include "Application.h"

#include <filesystem>
#include <fstream>
#include <format>
#include <algorithm>
#include <array>
#include <atomic>
#include <print>
#include <string>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <ranges>
#include <numbers>
#include <numeric>
#include <limits>
#include <optional>
#include <utility>
#include <iterator>
#include <sstream>
#include <unordered_set>
#include <thread>

#include <expected>

#ifdef _WIN32
#include <windows.h>
#endif

#include <GL/gl.h>
#include <GL/glu.h>
#include <GLFW/glfw3.h>

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/glm.hpp>
#include <glm/vec3.hpp>
#include <glm/mat4x4.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtx/vector_angle.hpp>
#include <glm/gtx/projection.hpp>
#include <glm/gtx/norm.hpp>
#include <glm/ext/quaternion_trigonometric.hpp>
#include <glm/ext/vector_double3.hpp>
#include <glm/ext/vector_float3.hpp>
#include <glm/geometric.hpp>
#include <glm/gtx/compatibility.hpp>
#include <glm/ext/quaternion_common.hpp>

#include "imgui.h"
#include "imgui_internal.h"
#include "imgui_stdlib.h"
#include "gui/imgui_custom.h"
#include "gui/MachineSessionView.h"

#include "utils.h"
#include "machine/MachineSessionManager.h"
#include "Worker.h"

#include "machine/ToolTable.h"
#include "machine/MachineCommand.h"
#include "machine/MachineAxis.h"
#include "operator/OperatorJogController.h"
#include "operator/PendantTouchOffController.h"
#include "pendant/VistaCncP2sDisplay.h"
#include "pendant/VistaCncP2sManager.h"
#include "pendant/VistaCncP2sProfile.h"

#include "gui/tool_table_strings_t.h"

class ApplicationImpl final {
    static ngc::GeometryStreamPolicy geometryPolicy(
            const ngc::TrajectoryLimits &limits,
            const ngc::spline_detail::SplineFitSolver splineFitSolver) {
        ngc::GeometryStreamPolicy result;
        result.splineFitSolver=splineFitSolver;
        result.splineVelocityLimits={
            .pathAcceleration=limits.pathAcceleration,
            .pathJerk=limits.pathJerk,
            .axisVelocity=limits.axisVelocity,
            .axisAcceleration=limits.axisAcceleration,
            .axisJerk=limits.axisJerk,
        };
        return result;
    }

    using GlGenBuffersProc = void (APIENTRY *)(GLsizei, GLuint *);
    using GlDeleteBuffersProc = void (APIENTRY *)(GLsizei, const GLuint *);
    using GlBindBufferProc = void (APIENTRY *)(GLenum, GLuint);
    using GlBufferDataProc = void (APIENTRY *)(GLenum, std::ptrdiff_t, const void *, GLenum);
    static constexpr GLenum GL_ARRAY_BUFFER_VALUE = 0x8892;
    static constexpr GLenum GL_STATIC_DRAW_VALUE = 0x88E4;

    GLFWwindow *m_window;
    std::filesystem::path m_path = std::filesystem::absolute(".").lexically_normal();
    ngc::ToolTable m_tools;
    std::vector<tool_table_strings_t> m_toolStrings;
    std::vector<std::tuple<std::string, std::string>> m_autoloadSource;
    std::vector<std::tuple<std::string, std::string>> m_programSource;
    std::vector<std::string> m_mainProgramLines;
    std::vector<std::string> m_mdiHistory;
    std::string m_mdiInput;
    static constexpr std::string_view MDI_SOURCE_NAME = "<MDI>";

    struct SourceLineExecutionState {
        std::unordered_set<int> activeLines;
        std::optional<int> currentLine;
        const std::vector<std::uint8_t> *completedLines = nullptr;

        bool active(const int line) const { return activeLines.contains(line); }
        bool completed(const int line) const {
            return completedLines && line < static_cast<int>(completedLines->size())
                && (*completedLines)[line] != 0;
        }
        bool current(const int line) const { return currentLine == line; }
        ImVec4 highlight(const int line, const bool previewSelected = false) const {
            if(current(line)) return {0.75f, 0.55f, 0.08f, 0.75f};
            if(active(line)) return {0.65f, 0.38f, 0.08f, 0.55f};
            if(previewSelected) return {0.08f, 0.45f, 0.75f, 0.72f};
            if(completed(line)) return {0.15f, 0.45f, 0.22f, 0.55f};
            return {0, 0, 0, 0};
        }
    };

    static SourceLineExecutionState sourceLineExecutionState(
            const ngc::SimulationSnapshot &simulation, const std::string_view source) {
        SourceLineExecutionState result;
        for(const auto &block : simulation.activePresentation.activeBlocks) {
            if(block.source == source) {
                result.activeLines.insert(block.line);
            }
        }
        if(!simulation.activePresentation.activeBlocks.empty()
           && simulation.activePresentation.activeBlocks.back().source == source) {
            result.currentLine =
                simulation.activePresentation.activeBlocks.back().line;
        }
        if(const auto completed = simulation.completedLineFlags.find(std::string(source));
           completed != simulation.completedLineFlags.end()) {
            result.completedLines = &completed->second;
        }
        return result;
    }

    static void unavailableTooltip(const bool unavailable, const std::string_view reason) {
        if (unavailable && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("%s", std::string(reason).c_str());
        }
    }

    void reportRejectedSessionAction(const std::string_view action,
                                     const ngc::SessionCommandResult result) {
        m_errorMessage = std::format("{} was rejected because {}.", action,
            ngc::gui::sessionCommandRejectionReason(result.rejection));
    }

    void publishOperatorError() {
        if (m_errorMessage.empty()) {
            m_printedErrorMessage.clear();
            return;
        }
        if (m_errorMessage == m_printedErrorMessage) {
            return;
        }

        std::println(stderr, "ERROR: {}", m_errorMessage);
        m_printedErrorMessage = m_errorMessage;
    }

    bool requestContinuousJogStop(const std::string_view action,
                                  const ngc::SimulationSnapshot &simulation) {
        if (!m_uiContinuousJog) {
            return true;
        }

        if (m_simulation.stopJog(
                m_controlAuthority, m_nextJogRequest++, *m_uiContinuousJog)) {
            m_uiContinuousJog.reset();
            return true;
        }
        if (!simulation.jogging) {
            m_uiContinuousJog.reset();
            return true;
        }

        m_errorMessage = std::format(
            "{} was rejected because the jog stop request could not be queued.", action);
        return false;
    }

    enum class ProgramPaneMode { Edit, Compiled };
    ProgramPaneMode m_programPaneMode = ProgramPaneMode::Edit;
    bool m_programDirty = false;
    bool m_previewAfterCompile = false;
    float m_programPaneWidth = 440.0f;
    float m_statusBarHeight = 170.0f;
    float m_toolbarHeight = 42.0f;
    float m_jogPaneWidth = 270.0f;
    ImVec4 m_viewportRect { 0, 0, 0, 0 };
    double m_lastFrameRenderSeconds = 0.0;
    bool m_showJogPane = false;
    int m_jogTargetMode = 0;
    bool m_continuousJog = true;
    bool m_individualJogEnabled = false;
    double m_jogSpeedPercent = 25.0;
    int m_jogStepIndex = 2;
    ngc::RequestId m_nextJogRequest = 1000;
    ngc::JogId m_nextJogId = 1;
    std::optional<ngc::JogId> m_uiContinuousJog;
    double m_lastJogRenewal = 0.0;

    // windows
    bool m_enableOpenDialog = false;
    bool m_enableMemoryWindow = false;
    bool m_enableToolWindow = false;
    bool m_enableSimulationDiagnostics = false;
    bool m_showClusterGeometricJerkComb = false;
    bool m_showExecutedJerkComb = true;

    std::string m_errorMessage;
    std::string m_printedErrorMessage;

    ngc::SimulationTiming m_simulationTiming;
    ngc::JoggingConfiguration m_joggingConfiguration;
    ngc::PendantConfiguration m_pendantConfiguration;
    ngc::Machine::Unit m_machineUnit;
    struct PersistenceStores {
        ngc::MachineControlTarget target;
        std::filesystem::path parameterPath;
        std::filesystem::path toolTablePath;
        bool parametersReady = false;
        bool toolTableReady = false;
    };
    std::filesystem::path m_legacyToolTablePath;
    PersistenceStores m_simulationStores;
    PersistenceStores m_machineStores;
    std::uint64_t m_simulationToolTableRevision = 0;
    ngc::MachineControlTarget m_toolTableRevisionTarget =
        ngc::MachineControlTarget::Simulation;
    std::vector<ngc::AxisConfiguration> m_axes;
    std::vector<ngc::JointConfiguration> m_joints;
    Worker m_worker;
    ngc::MachineSessionManager m_simulation;
    ngc::MachineControlAuthority m_controlAuthority;
    ngc::operator_control::JogController m_operatorJogController;
    ngc::operator_control::TouchOffController m_pendantTouchOffController;
    std::unique_ptr<ngc::pendant::vista_cnc_p2s::Manager> m_pendantManager;
    ngc::pendant::vista_cnc_p2s::Profile m_pendantProfile;
    int m_simulationTickMultiplier = 1;
    double m_simulatedRapidSpeed;
    double m_pathJerk;

    double m_time = 0.0;
    double m_mouseX = 0.0;
    double m_mouseY = 0.0;
    double m_mouseDX = 0.0;
    double m_mouseDY = 0.0;
    double m_scrollDelta = 0.0;
    bool m_rotationDragHasPivot = false;

    glm::dquat m_modelOrientation { 1.0, 0.0, 0.0, 0.0 };
    glm::dvec2 m_viewPan { 0.0, 0.0 };
    double m_viewHalfHeight = 6.0;

    enum class PreviewBatch : std::size_t {
        Feed, Rapid, G53Feed, G53Rapid, Arc, Probe, G64Spline, G64Cluster,
        G64SourceLine, G64SourceArc, G64ControlPolygon, G64ControlPoints,
        DarkPoints, LightPoints, Count,
    };

    struct BufferedRange {
        std::size_t first = 0;
        std::size_t count = 0;
    };

    struct GeometricJerkCombSample {
        glm::dvec3 position{};
        glm::dvec3 normalDirection{};
        double magnitude = 0.0;
        double normalMagnitude = 0.0;
        double tangentialMagnitude = 0.0;
        double geometricSpeedLimit = std::numeric_limits<double>::infinity();
        double programmedSpeed = 0.0;
    };

    struct PreviewSourceLine {
        std::string source;
        int line = 0;

        bool operator==(const PreviewSourceLine &) const = default;
    };

    struct PreviewSelectionTarget {
        std::vector<PreviewSourceLine> sourceLines;
    };

    struct PreviewSelectableSegment {
        glm::dvec3 from{};
        glm::dvec3 to{};
        std::size_t target = 0;
    };

    struct PreviewRenderCache {
        std::optional<std::uint64_t> revision;
        std::vector<glm::dvec3> feedLines;
        std::vector<glm::dvec3> rapidLines;
        std::vector<glm::dvec3> g53FeedLines;
        std::vector<glm::dvec3> g53RapidLines;
        std::vector<glm::dvec3> arcLines;
        std::vector<glm::dvec3> probeLines;
        std::vector<glm::dvec3> g64SplineLines;
        std::vector<glm::dvec3> g64ClusterSplineLines;
        std::vector<glm::dvec3> g64SourceLineLines;
        std::vector<glm::dvec3> g64SourceArcLines;
        std::vector<glm::dvec3> g64ControlPolygon;
        std::vector<glm::dvec3> g64ControlPoints;
        std::vector<GeometricJerkCombSample> clusterGeometricJerkComb;
        double maximumClusterGeometricJerk = 0.0;
        std::vector<glm::dvec3> darkPoints;
        std::vector<glm::dvec3> lightPoints;
        std::vector<PreviewSelectionTarget> selectionTargets;
        std::vector<PreviewSelectableSegment> selectableSegments;
        std::optional<glm::dvec3> visibleCentroid;
        glm::dvec3 sceneMinimum{};
        glm::dvec3 sceneMaximum{};
        bool hasSceneGeometry = false;
        std::array<BufferedRange, static_cast<std::size_t>(PreviewBatch::Count)> bufferedRanges{};
    } m_previewRenderCache;
    std::vector<PreviewSourceLine> m_previewSelectedSourceLines;
    std::optional<PreviewSourceLine> m_previewSelectionScrollLine;
    std::optional<PreviewSourceLine> m_compiledSelectedSourceLine;
    struct PreviewViewSnapshot {
        glm::dquat orientation { 1.0, 0.0, 0.0, 0.0 };
        glm::dvec3 pivot{};
        glm::dvec2 pan{};
        double halfHeight = 1.0;
        double aspect = 1.0;
        int viewportWidth = 1;
        int viewportHeight = 1;
        std::uint64_t previewRevision = 0;
        std::uint64_t generation = 0;
    };
    std::mutex m_previewVisibilityMutex;
    std::condition_variable m_previewVisibilityCv;
    std::thread m_previewVisibilityThread;
    std::atomic<std::uint64_t> m_latestPreviewGeneration{0};
    std::atomic_bool m_stopPreviewVisibilityRequested{false};
    PreviewViewSnapshot m_requestedPreviewView;
    bool m_hasRequestedPreviewView = false;
    bool m_stopPreviewVisibility = false;
    std::optional<PreviewRenderCache> m_readyPreviewRenderCache;
    std::uint64_t m_readyPreviewGeneration = 0;
    struct ExecutedJerkTooth {
        glm::dvec3 position{};
        glm::dvec3 normal{};
        double utilization = 0.0;
    };
    struct PendingJerkObservation {
        glm::dvec3 position{};
        double utilization = 0.0;
    };
    std::vector<ExecutedJerkTooth> m_executedJerkComb;
    std::optional<PendingJerkObservation> m_pendingJerkObservation;
    std::uint32_t m_executedJerkServoPeriodsSinceTooth = 0;
    ngc::SimulationStatus m_lastJerkCombStatus = ngc::SimulationStatus::Stopped;
    std::uint64_t m_lastJerkCombServoTicks = 0;
    GlGenBuffersProc m_glGenBuffers = nullptr;
    GlDeleteBuffersProc m_glDeleteBuffers = nullptr;
    GlBindBufferProc m_glBindBuffer = nullptr;
    GlBufferDataProc m_glBufferData = nullptr;
    GLuint m_previewGeometryBuffer = 0;
    double m_sceneScale = 1.0;
    glm::dvec3 m_modelPivot = { 0.0, 0.0, 0.0 };

    static constexpr double MACHINE_TRIAD_LENGTH = 2.0;
    static constexpr double WORK_TRIAD_LENGTH = 1.0;
    static constexpr auto PREVIEW_VISIBILITY_PERIOD = std::chrono::milliseconds(100);
    static constexpr double PREVIEW_VISIBILITY_MARGIN = 0.12;
    static constexpr double PREVIEW_CURVE_ERROR_PIXELS = 0.5;
    static constexpr std::size_t PREVIEW_CURVE_MAXIMUM_SUBDIVISION_NODES = 1U << 20;

    static glm::dvec3 displayOffset(const glm::dvec3 &offset) {
        return { offset.x, -offset.y, offset.z };
    }

    static std::expected<std::vector<std::tuple<std::string, std::string>>, std::string> readAutoloadSources() {
        std::vector<std::tuple<std::string, std::string>> programs;
        std::error_code error;
        std::filesystem::directory_iterator iterator("autoload", error);
        for(; !error && iterator != std::filesystem::directory_iterator(); iterator.increment(error)) {
            const auto &entry = *iterator;
            std::error_code typeError;
            if(!entry.is_regular_file(typeError)) {
                if(typeError) error = typeError;
                continue;
            }

            const auto result = ngc::readFile(entry.path());
            if(!result) return std::unexpected(std::string(result.error().what()));
            programs.emplace_back(*result, entry.path().string());
        }

        if(error) return std::unexpected(std::format("failed to read autoload directory: {}", error.message()));
        return programs;
    }

    void drawToolWireframe(const ngc::ToolPose &tool) const {
        const glm::dvec3 top {
            tool.spindlePosition.x,
            tool.spindlePosition.y,
            tool.spindlePosition.z,
        };
        const glm::dvec3 tip {
            tool.tipPosition.x,
            tool.tipPosition.y,
            tool.tipPosition.z,
        };
        const auto axis = tip - top;
        if(tool.geometry.number == 0 || glm::length2(axis) < 1e-18) return;

        const auto axisUnit = glm::normalize(axis);
        const auto cameraDirection = displayOffset(glm::inverse(m_modelOrientation) * glm::dvec3(0.0, 1.0, 0.0));
        auto radial = glm::cross(axisUnit, cameraDirection);
        if(glm::length2(radial) < 1e-18) {
            radial = glm::cross(axisUnit, glm::dvec3(1.0, 0.0, 0.0));
        }
        radial = glm::normalize(radial);
        const auto radius = std::max(tool.geometry.diameter * 0.5, 0.001);
        const auto edge0 = top + radial * radius;
        const auto edge1 = top - radial * radius;

        auto circleBasis0 = glm::cross(axisUnit, glm::dvec3(0.0, 0.0, 1.0));
        if(glm::length2(circleBasis0) < 1e-18) {
            circleBasis0 = glm::cross(axisUnit, glm::dvec3(0.0, 1.0, 0.0));
        }
        circleBasis0 = glm::normalize(circleBasis0);
        const auto circleBasis1 = glm::normalize(glm::cross(axisUnit, circleBasis0));

        glDisable(GL_DEPTH_TEST);
        glLineWidth(2.0f);
        glColor3d(1.0, 0.85, 0.05);
        glBegin(GL_LINES);
        glVertex3dv(glm::value_ptr(edge0));
        glVertex3dv(glm::value_ptr(tip));
        glVertex3dv(glm::value_ptr(edge1));
        glVertex3dv(glm::value_ptr(tip));
        glEnd();

        constexpr int CIRCLE_SEGMENTS = 48;
        glBegin(GL_LINE_LOOP);
        for(int segment = 0; segment < CIRCLE_SEGMENTS; segment++) {
            const auto angle = 2.0 * std::numbers::pi * static_cast<double>(segment) / CIRCLE_SEGMENTS;
            const auto point = top + radius * (std::cos(angle) * circleBasis0 + std::sin(angle) * circleBasis1);
            glVertex3dv(glm::value_ptr(point));
        }
        glEnd();

        glEnable(GL_POINT_SMOOTH);
        glPointSize(5.0f);
        glBegin(GL_POINTS);
        glVertex3dv(glm::value_ptr(top));
        glEnd();
        glPointSize(1.0f);
        glLineWidth(1.0f);
    }

    void drawNoToolCrosshair(const ngc::position_t &position) const {
        const glm::dvec3 center { position.x, position.y, position.z };
        // World-space size is intentional: the marker grows when the user zooms in.
        const auto halfSize = m_machineUnit == ngc::Machine::Unit::Inch ? 0.5 : 12.5;
        // Keep a true three-dimensional orthogonal crosshair, but rotate the
        // complete basis 45 degrees about every machine axis so it cannot lie
        // directly over the MCS or WCS triads.
        const auto quarterTurn = std::numbers::pi / 4.0;
        const auto rotation = glm::angleAxis(quarterTurn, glm::dvec3(0.0, 0.0, 1.0))
            * glm::angleAxis(quarterTurn, glm::dvec3(0.0, 1.0, 0.0))
            * glm::angleAxis(quarterTurn, glm::dvec3(1.0, 0.0, 0.0));
        const auto x = rotation * glm::dvec3(halfSize, 0.0, 0.0);
        const auto y = rotation * glm::dvec3(0.0, halfSize, 0.0);
        const auto z = rotation * glm::dvec3(0.0, 0.0, halfSize);

        glDisable(GL_DEPTH_TEST);
        glLineWidth(2.0f);
        glColor3d(1.0, 0.85, 0.05);
        glBegin(GL_LINES);
        glVertex3dv(glm::value_ptr(center - x));
        glVertex3dv(glm::value_ptr(center + x));
        glVertex3dv(glm::value_ptr(center - y));
        glVertex3dv(glm::value_ptr(center + y));
        glVertex3dv(glm::value_ptr(center - z));
        glVertex3dv(glm::value_ptr(center + z));
        glEnd();
        glLineWidth(1.0f);
    }

public:
    ApplicationImpl() = delete;
    ApplicationImpl(GLFWwindow *window, const ngc::MachineConfiguration &configuration,
                    const ngc::spline_detail::SplineFitSolver splineFitSolver,
                    const ngc::ContinuousBoundaryAccelerationMode boundaryAccelerationMode)
        : m_window(window), m_simulationTiming(configuration.simulation),
          m_joggingConfiguration(configuration.jogging),
          m_pendantConfiguration(configuration.pendant), m_machineUnit(configuration.unit),
          m_legacyToolTablePath(configuration.toolTableStores.legacy),
          m_simulationStores { ngc::MachineControlTarget::Simulation,
              configuration.parameterStores.simulation,
              configuration.toolTableStores.simulation },
          m_machineStores { ngc::MachineControlTarget::Machine, configuration.parameterStores.machine,
              configuration.toolTableStores.machine },
          m_axes(configuration.axes), m_joints(configuration.joints),
          m_worker(configuration.unit,geometryPolicy(configuration.trajectory,splineFitSolver)),
          m_simulation(configuration),
          m_operatorJogController(configuration),
          m_pendantTouchOffController(configuration),
          m_simulatedRapidSpeed(configuration.trajectory.rapidSpeed),
          m_pathJerk(configuration.trajectory.pathJerk) {
        m_controlAuthority = m_simulation.state().authority;
        if (!m_simulation.setSplineFitSolver(splineFitSolver)) {
            PANIC("new simulation worker rejected its spline smoothing mode");
        }

        auto planningEffort = ngc::ContinuousPlanningEffort{};
        planningEffort.boundaryAccelerationMode = boundaryAccelerationMode;
        if (!m_simulation.setContinuousPlanningEffort(planningEffort)) {
            PANIC("new simulation worker rejected its continuous planning mode");
        }
    }

    template <typename ApplyToolTable>
    void initializeToolTableStore(const ngc::MachineControlAuthority authority, PersistenceStores &stores,
                                  ngc::ToolTable &tools, ApplyToolTable &&applyToolTable) {
        if (auto loaded = tools.load(stores.toolTablePath); !loaded) {
            m_errorMessage = loaded.error();
            return;
        }
        if (!std::forward<ApplyToolTable>(applyToolTable)(tools)) {
            m_errorMessage = std::format(
                "{} tool table was loaded, but could not be applied",
                ngc::gui::controlTargetName(stores.target));
            return;
        }

        if (auto configured = m_simulation.setToolTableStorePath(authority, stores.toolTablePath);
            !configured) {
            m_errorMessage = configured.error();
            return;
        }

        stores.toolTableReady = true;
    }

    void initializeParameterStore(const ngc::MachineControlAuthority authority,
                                  PersistenceStores &stores) {
        std::error_code parameterStoreError;
        const auto parameterStoreExists = std::filesystem::exists(stores.parameterPath, parameterStoreError);
        if (parameterStoreError) {
            m_errorMessage = std::format(
                "failed to inspect {} parameter store '{}': {}",
                ngc::gui::controlTargetName(stores.target),
                stores.parameterPath.string(), parameterStoreError.message());
            return;
        }

        const auto initialized = parameterStoreExists
            ? m_simulation.loadPersistentParameters(authority, stores.parameterPath)
            : m_simulation.setPersistentParameterStorePath(authority, stores.parameterPath);
        if (!initialized) {
            m_errorMessage = initialized.error();
        } else {
            stores.parametersReady = true;
        }
    }

    void init() {
        m_glGenBuffers = reinterpret_cast<GlGenBuffersProc>(glfwGetProcAddress("glGenBuffers"));
        m_glDeleteBuffers = reinterpret_cast<GlDeleteBuffersProc>(glfwGetProcAddress("glDeleteBuffers"));
        m_glBindBuffer = reinterpret_cast<GlBindBufferProc>(glfwGetProcAddress("glBindBuffer"));
        m_glBufferData = reinterpret_cast<GlBufferDataProc>(glfwGetProcAddress("glBufferData"));
        if(m_glGenBuffers && m_glDeleteBuffers && m_glBindBuffer && m_glBufferData) {
            m_glGenBuffers(1, &m_previewGeometryBuffer);
        }
        m_previewVisibilityThread = std::thread(&ApplicationImpl::previewVisibilityWork, this);
        const auto migratedTools = ngc::migrateLegacyToolTables({
            m_legacyToolTablePath,
            m_machineStores.toolTablePath,
            m_simulationStores.toolTablePath });
        if (!migratedTools) {
            m_errorMessage = migratedTools.error();
        } else {
            initializeToolTableStore(m_controlAuthority, m_simulationStores, m_tools,
                [&](const ngc::ToolTable &tools) {
                    return m_worker.setToolTable(tools)
                        && m_simulation.setToolTable(m_controlAuthority, tools);
                });
        }
        initializeParameterStore(m_controlAuthority, m_simulationStores);

        if (m_simulation.state().machineAvailable) {
            const auto machineAuthority =
                m_simulation.selectControlTarget(
                    ngc::MachineControlTarget::Machine);
            if (!machineAuthority) {
                m_errorMessage = machineAuthority.error();
            } else {
                m_controlAuthority = *machineAuthority;
                ngc::ToolTable machineTools;
                initializeToolTableStore(m_controlAuthority, m_machineStores, machineTools,
                    [&](const ngc::ToolTable &tools) {
                        return m_simulation.setToolTable(m_controlAuthority, tools);
                    });
                initializeParameterStore(m_controlAuthority, m_machineStores);

                const auto simulationAuthority =
                    m_simulation.selectControlTarget(
                        ngc::MachineControlTarget::Simulation);
                if (!simulationAuthority) {
                    m_errorMessage = simulationAuthority.error();
                } else {
                    m_controlAuthority = *simulationAuthority;
                }
            }
        }

        if(m_pendantConfiguration.enabled) {
            switch(m_pendantConfiguration.driver) {
                case ngc::PendantDriver::VistaCncP2s: {
                    auto manager = ngc::pendant::vista_cnc_p2s::Manager::open();
                    if(manager) m_pendantManager = std::move(*manager);
                    else m_errorMessage = std::format(
                        "failed to open VistaCNC P2-S pendant: {}", manager.error().message);
                    break;
                }
            }
        }

        auto autoload = readAutoloadSources();
        if(!autoload) {
            m_errorMessage = autoload.error();
        } else {
            m_autoloadSource = std::move(*autoload);
        }
    }

    void preRender() {
        m_time = ImGui::GetTime();
        auto pos = ImGui::GetMousePos();
        m_mouseDX = pos.x - m_mouseX;
        m_mouseDY = pos.y - m_mouseY;
        m_mouseX = pos.x;
        m_mouseY = pos.y;
    }

    void setLastFrameRenderSeconds(const double seconds) {
        m_lastFrameRenderSeconds=std::max(seconds,0.0);
    }

    void addScroll(const double delta) {
        m_scrollDelta += delta;
    }

    [[nodiscard]] const PersistenceStores &activeStores() const noexcept {
        return m_controlAuthority.target == ngc::MachineControlTarget::Machine
            ? m_machineStores : m_simulationStores;
    }

    [[nodiscard]] std::filesystem::path activeParameterStore() const { return activeStores().parameterPath; }
    [[nodiscard]] std::filesystem::path activeToolTableStore() const { return activeStores().toolTablePath; }
    [[nodiscard]] bool activeParameterStoreReady() const noexcept { return activeStores().parametersReady; }
    [[nodiscard]] bool activeToolTableStoreReady() const noexcept { return activeStores().toolTableReady; }
    [[nodiscard]] std::string_view activeTargetName() const noexcept {
        return ngc::gui::controlTargetName(activeStores().target);
    }

    void terminate() {
        if(m_pendantManager) m_pendantManager->stop();
        m_stopPreviewVisibilityRequested.store(true, std::memory_order_release);
        {
            std::scoped_lock lock(m_previewVisibilityMutex);
            m_stopPreviewVisibility = true;
        }
        m_previewVisibilityCv.notify_one();
        if(m_previewVisibilityThread.joinable()) m_previewVisibilityThread.join();
        m_simulation.join();
        const auto saveStores = [&](const PersistenceStores &stores) {
            const auto authority = m_simulation.selectControlTarget(stores.target);
            if (!authority) {
                m_errorMessage = authority.error();
                std::println(
                    stderr, "Failed to select {} while saving stores: {}",
                    ngc::gui::controlTargetName(stores.target), authority.error());
                return;
            }
            m_controlAuthority = *authority;
            if (stores.parametersReady) {
                const auto saved = m_simulation.savePersistentParameters(
                    m_controlAuthority, stores.parameterPath);
                if (!saved) {
                    m_errorMessage = saved.error();
                    std::println(
                        stderr, "Failed to save {} parameters: {}",
                        ngc::gui::controlTargetName(stores.target), saved.error());
                }
            }
            if (stores.toolTableReady) {
                const auto saved = m_simulation.saveToolTable(
                    m_controlAuthority, stores.toolTablePath);
                if (!saved) {
                    m_errorMessage = saved.error();
                    std::println(
                        stderr, "Failed to save {} tool table: {}",
                        ngc::gui::controlTargetName(stores.target), saved.error());
                }
            }
        };
        saveStores(m_simulationStores);
        if (m_simulation.state().machineAvailable) {
            saveStores(m_machineStores);
        }
        m_worker.join();
        if(m_glDeleteBuffers) {
            m_glDeleteBuffers(1, &m_previewGeometryBuffer);
            m_previewGeometryBuffer = 0;
        }
    }

    void initToolTableStrings() {
        m_toolStrings.clear();

        for(const auto &[num, tool] : m_tools) {
            m_toolStrings.emplace_back(tool_table_strings_t::from(tool));
        }
    }

    void saveToolTableStrings() {
        ngc::ToolTable tools;

        for(const auto &toolStrings : m_toolStrings) {
            auto tool = toolStrings.to();

            if(!tool) {
                m_errorMessage = std::format("tool #{}: {}", toolStrings.number, tool.error());
                return;
            }

            if(tools.get(tool->number)) {
                m_errorMessage = std::format("duplicate tool number {}", tool->number);
                return;
            }

            tools.set(tool->number, *tool);
        }

        const auto previousTools = m_simulation.toolTable();
        if (!m_simulation.setToolTable(m_controlAuthority, tools)) {
            m_errorMessage = "tool table cannot be saved while the controlled session is busy";
            return;
        }

        auto result = m_simulation.saveToolTable(
            m_controlAuthority, activeToolTableStore());

        if(!result) {
            if (m_simulation.setToolTable(m_controlAuthority, previousTools)) {
                m_errorMessage = result.error();
            } else {
                m_errorMessage = std::format(
                    "{}; restoring the prior tool table was also rejected",
                    result.error());
            }
            return;
        }

        if(!m_worker.setToolTable(tools)) {
            m_errorMessage = "tool table was saved, but cannot be applied while the worker is busy";
            return;
        }
        m_tools = std::move(tools);
        initToolTableStrings();
    }

    void reloadToolTable() {
        ngc::ToolTable tools;
        const auto result = tools.load(activeToolTableStore());

        if(!result) {
            m_errorMessage = result.error();
            return;
        }

        if (!m_simulation.setToolTable(m_controlAuthority, tools)) {
            m_errorMessage = "tool table cannot be reloaded while the controlled session is busy";
            return;
        }
        if (!m_worker.setToolTable(tools)) {
            m_errorMessage = "tool table cannot be reloaded while the worker is busy";
            return;
        }

        m_tools = std::move(tools);
        initToolTableStrings();
    }

    void fitToolpathToView(const int width, const int height) {
        auto minimum = m_previewRenderCache.hasSceneGeometry
            ? m_previewRenderCache.sceneMinimum : glm::dvec3(-1.0);
        auto maximum = m_previewRenderCache.hasSceneGeometry
            ? m_previewRenderCache.sceneMaximum : glm::dvec3(1.0);

        m_modelPivot = (minimum + maximum) * 0.5;
        m_viewPan = { 0.0, 0.0 };
        const auto radius = std::max(glm::length(maximum - minimum) * 0.5, 0.1);
        m_sceneScale = radius;
        const auto aspect = static_cast<double>(std::max(width, 1)) / std::max(height, 1);
        m_viewHalfHeight = radius * 1.1 / std::min(aspect, 1.0);
    }

    bool pickToolpathRotationPivot(const int width, const int height,
                                   const int viewportLeft, const int viewportTop) {
        constexpr double PICK_RADIUS_PIXELS=30.0;
        const auto aspect=static_cast<double>(width)/height;
        const glm::dvec2 mouse{m_mouseX-viewportLeft,m_mouseY-viewportTop};
        auto bestDistanceSquared=PICK_RADIUS_PIXELS*PICK_RADIUS_PIXELS;
        std::optional<glm::dvec3> bestPoint;
        const auto project=[&](const glm::dvec3 &point) {
            const auto transformed=m_modelOrientation*displayOffset(point-m_modelPivot);
            const auto ndcX=(transformed.x+m_viewPan.x)/(m_viewHalfHeight*aspect);
            const auto ndcY=(transformed.z+m_viewPan.y)/m_viewHalfHeight;
            return glm::dvec2((ndcX+1.0)*width*0.5,(1.0-ndcY)*height*0.5);
        };
        const auto consider=[&](const glm::dvec3 &from,const glm::dvec3 &to) {
            const auto screenFrom=project(from);
            const auto screenTo=project(to);
            const auto screenSegment=screenTo-screenFrom;
            const auto lengthSquared=glm::dot(screenSegment,screenSegment);
            const auto parameter=lengthSquared>0.0
                ?std::clamp(glm::dot(mouse-screenFrom,screenSegment)/lengthSquared,0.0,1.0)
                :0.0;
            const auto difference=mouse-glm::mix(screenFrom,screenTo,parameter);
            const auto distanceSquared=glm::dot(difference,difference);
            if(distanceSquared>=bestDistanceSquared) return;
            bestDistanceSquared=distanceSquared;
            bestPoint=glm::mix(from,to,parameter);
        };
        const std::array toolpathLines{
            &m_previewRenderCache.feedLines,&m_previewRenderCache.rapidLines,
            &m_previewRenderCache.g53FeedLines,&m_previewRenderCache.g53RapidLines,
            &m_previewRenderCache.arcLines,&m_previewRenderCache.probeLines,
            &m_previewRenderCache.g64SplineLines,
            &m_previewRenderCache.g64ClusterSplineLines,
        };
        for(const auto *lines:toolpathLines)
            for(std::size_t index=1;index<lines->size();index+=2)
                consider((*lines)[index-1],(*lines)[index]);
        if(!bestPoint) {
            auto activeWorkOrigin = m_worker.lock([&] {
                return m_worker.machine().workOffset();
            });
            const auto simulation = m_simulation.snapshot();
            if(simulation.activePresentation.workCoordinateSystem) {
                activeWorkOrigin =
                    simulation.activePresentation.workCoordinateSystem->offset;
            }

            const glm::dvec3 machineOrigin { 0.0, 0.0, 0.0 };
            const glm::dvec3 workOrigin {
                activeWorkOrigin.x, activeWorkOrigin.y, activeWorkOrigin.z,
            };
            const auto machineDifference = mouse - project(machineOrigin);
            const auto workDifference = mouse - project(workOrigin);
            bestPoint = glm::dot(machineDifference, machineDifference)
                    <= glm::dot(workDifference, workDifference)
                ? machineOrigin : workOrigin;
        }

        // Preserve the current screen transform while making the selected
        // toolpath point or coordinate-system origin the sole pivot for this drag.
        const auto compensation=m_modelOrientation*displayOffset(*bestPoint-m_modelPivot);
        m_viewPan.x+=compensation.x;
        m_viewPan.y+=compensation.z;
        m_modelPivot=*bestPoint;
        return true;
    }

    void clearPreviewSelection() {
        m_previewSelectedSourceLines.clear();
        m_previewSelectionScrollLine.reset();
    }

    void selectPreviewGeometry(const int width, const int height,
                               const int viewportLeft, const int viewportTop) {
        constexpr double PICK_RADIUS_PIXELS = 9.0;
        const auto aspect = static_cast<double>(width) / height;
        const auto mouse = glm::dvec2(m_mouseX, m_mouseY);
        const auto project = [&](const glm::dvec3 &point) {
            const auto transformed = m_modelOrientation * displayOffset(point - m_modelPivot);
            const auto ndcX = (transformed.x + m_viewPan.x) / (m_viewHalfHeight * aspect);
            const auto ndcY = (transformed.z + m_viewPan.y) / m_viewHalfHeight;
            return glm::dvec2(
                viewportLeft + (ndcX + 1.0) * width * 0.5,
                viewportTop + (1.0 - ndcY) * height * 0.5);
        };

        auto bestDistanceSquared = PICK_RADIUS_PIXELS * PICK_RADIUS_PIXELS;
        std::optional<std::size_t> bestTarget;
        for(const auto &segment : m_previewRenderCache.selectableSegments) {
            if(segment.target >= m_previewRenderCache.selectionTargets.size()) continue;
            const auto from = project(segment.from);
            const auto to = project(segment.to);
            const auto direction = to - from;
            const auto lengthSquared = glm::dot(direction, direction);
            const auto parameter = lengthSquared > 0.0
                ? std::clamp(glm::dot(mouse - from, direction) / lengthSquared, 0.0, 1.0)
                : 0.0;
            const auto difference = mouse - glm::mix(from, to, parameter);
            const auto distanceSquared = glm::dot(difference, difference);
            if(distanceSquared >= bestDistanceSquared) continue;
            bestDistanceSquared = distanceSquared;
            bestTarget = segment.target;
        }

        clearPreviewSelection();
        m_compiledSelectedSourceLine.reset();
        if(!bestTarget) return;
        m_previewSelectedSourceLines =
            m_previewRenderCache.selectionTargets[*bestTarget].sourceLines;
        if(!m_previewSelectedSourceLines.empty()) {
            const auto mainSource = m_programSource.empty()
                ? std::string_view{} : std::string_view(std::get<1>(m_programSource.back()));
            const auto mainLine = std::ranges::find_if(m_previewSelectedSourceLines,
                [&](const auto &line) { return line.source == mainSource; });
            m_previewSelectionScrollLine = mainLine == m_previewSelectedSourceLines.end()
                ? m_previewSelectedSourceLines.front() : *mainLine;
        }
    }

    std::expected<PreviewRenderCache, std::string> buildPreviewGeometry(
            const ngc::PreparedPreviewScene &preparedScene,
            const PreviewViewSnapshot &view,
            const bool rejectOutsideView) const {
            PreviewRenderCache cache;
            std::size_t subdivisionNodes = 0;

            const auto cancelled = [&] {
                return m_stopPreviewVisibilityRequested.load(std::memory_order_acquire)
                    || m_latestPreviewGeneration.load(std::memory_order_acquire)
                        != view.generation;
            };

            const auto segment = [](auto &vertices, const glm::dvec3 &from, const glm::dvec3 &to) {
                vertices.push_back(from);
                vertices.push_back(to);
            };

            const auto offsetPoint = [](const ngc::position_t &value,
                                        const ngc::position_t &offset) {
                return glm::dvec3(value.x - offset.x, value.y - offset.y,
                                  value.z - offset.z);
            };
            const auto positionDot = [](const ngc::position_t &left,
                                        const ngc::position_t &right) {
                return left.x * right.x + left.y * right.y + left.z * right.z
                    + left.a * right.a + left.b * right.b + left.c * right.c;
            };
            const auto commandOffset = [](const ngc::PreparedGeometrySlice &slice,
                                          const ngc::PreparedCommandId id) {
                const auto found = std::ranges::find_if(slice.commands,
                    [id](const auto &command) { return command.id == id; });
                return found == slice.commands.end()
                    ? ngc::position_t{} : found->presentation.activeToolOffset;
            };
            const auto appendSourceLine = [](std::vector<PreviewSourceLine> &lines,
                                             const ngc::PreparedCommandRecord &record) {
                if(record.presentation.activeBlocks.empty()) return;
                const auto &block = record.presentation.activeBlocks.back();
                const PreviewSourceLine candidate{block.source, block.line};
                if(candidate.line > 0 && !std::ranges::contains(lines, candidate))
                    lines.push_back(candidate);
            };
            const auto storeSelectionTarget = [&](std::vector<PreviewSourceLine> lines)
                    -> std::optional<std::size_t> {
                if(lines.empty()) return std::nullopt;
                cache.selectionTargets.push_back({std::move(lines)});
                return cache.selectionTargets.size() - 1;
            };
            const auto continuousSelectionTarget = [&](const ngc::PreparedGeometrySlice &slice,
                                                        const ngc::PreparedPathPiece &piece) {
                std::vector<PreviewSourceLine> lines;
                const auto appendCommand = [&](const ngc::PreparedCommandId id) {
                    const auto found = std::ranges::find_if(slice.commands,
                        [id](const auto &command) { return command.id == id; });
                    if(found != slice.commands.end()) appendSourceLine(lines, *found);
                };
                if(piece.sourceCommands.empty()) appendCommand(piece.primaryCommand);
                else for(const auto id : piece.sourceCommands) appendCommand(id);
                return storeSelectionTarget(std::move(lines));
            };
            const auto sourceIntervalSelectionTarget = [&](const ngc::PreparedGeometrySlice &slice,
                                                           const ngc::PreparedCommandId id) {
                std::vector<PreviewSourceLine> lines;
                const auto found = std::ranges::find_if(slice.commands,
                    [id](const auto &command) { return command.id == id; });
                if(found != slice.commands.end()) appendSourceLine(lines, *found);
                return storeSelectionTarget(std::move(lines));
            };
            ngc::CurveEvaluationWorkspace curveWorkspace;
            const auto projectToPixels = [&](const glm::dvec3 &point) {
                const auto transformed = view.orientation * displayOffset(point - view.pivot);
                const auto ndcX = (transformed.x + view.pan.x)
                    / (view.halfHeight * view.aspect);
                const auto ndcY = (transformed.z + view.pan.y) / view.halfHeight;
                return glm::dvec2(ndcX * view.viewportWidth * 0.5,
                                  ndcY * view.viewportHeight * 0.5);
            };
            const auto appendCurve = [&](const ngc::PreparedCurve &curve,
                                         const double fromDistance,
                                         const double toDistance,
                                         const ngc::position_t &offset,
                                         std::vector<glm::dvec3> &vertices,
                                         const bool adaptive,
                                         const std::optional<std::size_t> selectionTarget)
                    -> std::expected<std::pair<glm::dvec3, glm::dvec3>, std::string> {
                const auto position = [&](const double distance) {
                    return offsetPoint(ngc::positionAtDistance(
                        curve, distance, curveWorkspace), offset);
                };
                if(cancelled()) return std::unexpected("cancelled");
                const auto beginning = position(fromDistance);
                const auto ending = position(toDistance);
                const auto appendSegment = [&](const glm::dvec3 &from,
                                               const glm::dvec3 &to) {
                    segment(vertices, from, to);
                    if(selectionTarget)
                        cache.selectableSegments.push_back({from, to, *selectionTarget});
                };
                if(!adaptive) {
                    appendSegment(beginning, ending);
                    return std::pair { beginning, ending };
                }
                const auto pixelsPerWorldUnit = std::max(
                    view.viewportWidth / (2.0 * view.halfHeight * view.aspect),
                    view.viewportHeight / (2.0 * view.halfHeight));
                const auto regionOutsideView = [&](const glm::dvec3 &fromPoint,
                                                   const glm::dvec3 &toPoint,
                                                   const double screenError) {
                    if(!rejectOutsideView) return false;
                    const auto screenFrom = projectToPixels(fromPoint);
                    const auto screenTo = projectToPixels(toPoint);
                    const auto horizontalLimit = view.viewportWidth * 0.5
                        * (1.0 + PREVIEW_VISIBILITY_MARGIN);
                    const auto verticalLimit = view.viewportHeight * 0.5
                        * (1.0 + PREVIEW_VISIBILITY_MARGIN);
                    return std::max(screenFrom.x, screenTo.x) + screenError < -horizontalLimit
                        || std::min(screenFrom.x, screenTo.x) - screenError > horizontalLimit
                        || std::max(screenFrom.y, screenTo.y) + screenError < -verticalLimit
                        || std::min(screenFrom.y, screenTo.y) - screenError > verticalLimit;
                };
                const auto emit = [&](auto &&self, const double from,
                                      const glm::dvec3 &fromPoint, const double to,
                                      const glm::dvec3 &toPoint)
                        -> std::expected<void, std::string> {
                    if(cancelled()) return std::unexpected("cancelled");
                    if(++subdivisionNodes > PREVIEW_CURVE_MAXIMUM_SUBDIVISION_NODES)
                        return std::unexpected(std::format(
                            "preview curve tessellation exceeded {} subdivision nodes",
                            PREVIEW_CURVE_MAXIMUM_SUBDIVISION_NODES));
                    const auto worldError = ngc::chordErrorBound(
                        curve, from, to, curveWorkspace);
                    // Orthographic projection cannot amplify a spatial error by more than
                    // the largest pixels-per-world-unit scale. This makes the prepared
                    // curve's conservative chord bound the screen-space acceptance proof.
                    const auto screenError = worldError * pixelsPerWorldUnit;
                    if(!std::isfinite(screenError) || screenError < 0.0)
                        return std::unexpected(
                            "preview curve tessellation produced a non-finite error bound");
                    if(regionOutsideView(fromPoint, toPoint, screenError)) return {};
                    if(screenError <= PREVIEW_CURVE_ERROR_PIXELS) {
                        appendSegment(fromPoint, toPoint);
                        return {};
                    }
                    const auto middleDistance = std::midpoint(from, to);
                    if(!(middleDistance > from && middleDistance < to))
                        return std::unexpected(
                            "preview curve tessellation exhausted floating-point distance resolution");
                    const auto middlePoint = position(middleDistance);
                    if(auto left = self(self, from, fromPoint, middleDistance, middlePoint); !left)
                        return left;
                    return self(self, middleDistance, middlePoint, to, toPoint);
                };
                if(auto emitted = emit(emit, fromDistance, beginning, toDistance, ending); !emitted)
                    return std::unexpected(emitted.error());
                return std::pair { beginning, ending };
            };
            for(const auto &slice : preparedScene.continuousSlices) {
                for(const auto &piece : slice.pieces) {
                    if(cancelled()) return std::unexpected("cancelled");
                    if(!piece.curve) continue;
                    const auto offset = commandOffset(slice, piece.primaryCommand);
                    const auto selectionTarget = continuousSelectionTarget(slice, piece);
                    auto *vertices = piece.kind == ngc::PreparedPieceKind::ClusterSpline
                        ? &cache.g64ClusterSplineLines
                        : piece.kind == ngc::PreparedPieceKind::JunctionBlend
                            ? &cache.g64SplineLines
                            : piece.kind == ngc::PreparedPieceKind::RetainedArcSection
                                ? &cache.arcLines : &cache.feedLines;
                    const auto appended = appendCurve(
                        *piece.curve, piece.curveFrom, piece.curveTo, offset, *vertices,
                        piece.kind != ngc::PreparedPieceKind::RetainedLineSection,
                        selectionTarget);
                    if(!appended) return std::unexpected(appended.error());
                    const auto &[beginning, ending] = *appended;
                    cache.darkPoints.push_back(beginning);
                    cache.lightPoints.push_back(ending);

                    for(const auto &sourceInterval : piece.replacedSourceIntervals) {
                        if(!sourceInterval.curve) continue;
                        const auto sourceRecord = std::ranges::find_if(slice.commands,
                            [&](const auto &record) {
                                return record.id == sourceInterval.command;
                            });
                        if(sourceRecord == slice.commands.end()) continue;
                        const auto sourceOffset = sourceRecord->presentation.activeToolOffset;
                        const auto sourceIsLine = std::holds_alternative<ngc::PreparedLineCurve>(
                            sourceInterval.curve->value);
                        auto &sourceVertices = sourceIsLine
                            ? cache.g64SourceLineLines : cache.g64SourceArcLines;
                        const auto sourceAppended = appendCurve(*sourceInterval.curve,
                            sourceInterval.curveFrom, sourceInterval.curveTo, sourceOffset,
                            sourceVertices, !sourceIsLine,
                            sourceIntervalSelectionTarget(slice, sourceInterval.command));
                        if(!sourceAppended) return std::unexpected(sourceAppended.error());
                    }

                    if(const auto *spline = std::get_if<ngc::PreparedSplineCurve>(
                            &piece.curve->value)) {
                        for(const auto &control : spline->controls)
                            cache.g64ControlPoints.push_back(offsetPoint(control, offset));
                        for(std::size_t control = 1; control < spline->controls.size(); ++control)
                            segment(cache.g64ControlPolygon,
                                offsetPoint(spline->controls[control - 1], offset),
                                offsetPoint(spline->controls[control], offset));
                    }
                    if(piece.kind != ngc::PreparedPieceKind::ClusterSpline) continue;
                    for(const auto &sample : piece.geometricSamples) {
                        const auto curvature = glm::dvec3(sample.curvature.x,
                            sample.curvature.y, sample.curvature.z);
                        const auto curvatureLength = glm::length(curvature);
                        const auto tangential = positionDot(
                            sample.tangent, sample.curvatureDerivative);
                        const ngc::position_t normal {
                            sample.curvatureDerivative.x - sample.tangent.x * tangential,
                            sample.curvatureDerivative.y - sample.tangent.y * tangential,
                            sample.curvatureDerivative.z - sample.tangent.z * tangential,
                            sample.curvatureDerivative.a - sample.tangent.a * tangential,
                            sample.curvatureDerivative.b - sample.tangent.b * tangential,
                            sample.curvatureDerivative.c - sample.tangent.c * tangential };
                        GeometricJerkCombSample displaySample;
                        displaySample.position = offsetPoint(ngc::positionAtDistance(
                            *piece.curve, piece.curveFrom + sample.distance, curveWorkspace),
                            offset);
                        if(curvatureLength > 1e-15)
                            displaySample.normalDirection = curvature / curvatureLength;
                        displaySample.magnitude = sample.curvatureDerivative.length();
                        displaySample.normalMagnitude = normal.length();
                        displaySample.tangentialMagnitude = curvatureLength * curvatureLength;
                        displaySample.programmedSpeed = piece.programmedFeed;
                        if(m_pathJerk > 0.0 && displaySample.magnitude > 1e-15)
                            displaySample.geometricSpeedLimit = std::cbrt(
                                m_pathJerk / displaySample.magnitude);
                        cache.maximumClusterGeometricJerk = std::max(
                            cache.maximumClusterGeometricJerk, displaySample.magnitude);
                        cache.clusterGeometricJerkComb.push_back(displaySample);
                    }
                }
            }

            for(const auto &standalone : preparedScene.standaloneCommands) {
                if(cancelled()) return std::unexpected("cancelled");
                if(!standalone.displayGeometry) continue;
                const auto &command = standalone.command.command;
                auto *vertices = &cache.feedLines;
                auto showEndpoints = true;
                if(const auto *line = std::get_if<ngc::MoveLine>(&command)) {
                    const auto rapid = line->speed() == -1.0;
                    if(line->machineCoordinates())
                        vertices = rapid ? &cache.g53RapidLines : &cache.g53FeedLines;
                    else if(rapid) vertices = &cache.rapidLines;
                } else if(std::holds_alternative<ngc::MoveArc>(command)) {
                    vertices = &cache.arcLines;
                } else if(std::holds_alternative<ngc::ProbeMove>(command)) {
                    vertices = &cache.probeLines;
                    showEndpoints = false;
                } else continue;

                const auto &curve = *standalone.displayGeometry;
                const auto offset = standalone.command.presentation.activeToolOffset;
                std::vector<PreviewSourceLine> sourceLines;
                appendSourceLine(sourceLines, standalone.command);
                const auto selectionTarget = std::holds_alternative<ngc::MoveLine>(command)
                    || std::holds_alternative<ngc::MoveArc>(command)
                    ? storeSelectionTarget(std::move(sourceLines)) : std::nullopt;
                const auto appended = appendCurve(
                    curve, 0.0, curve.length, offset, *vertices,
                    std::holds_alternative<ngc::MoveArc>(command), selectionTarget);
                if(!appended) return std::unexpected(appended.error());
                const auto &[beginning, ending] = *appended;
                if(showEndpoints) {
                    cache.darkPoints.push_back(beginning);
                    cache.lightPoints.push_back(ending);
                }
            }

            cache.revision = preparedScene.revision;
            const std::array geometry {
                &cache.feedLines, &cache.rapidLines, &cache.g53FeedLines,
                &cache.g53RapidLines, &cache.arcLines, &cache.probeLines,
                &cache.g64SplineLines, &cache.g64ClusterSplineLines,
                &cache.g64SourceLineLines, &cache.g64SourceArcLines,
            };
            for(const auto *vertices : geometry) {
                for(const auto &vertex : *vertices) {
                    if(!cache.hasSceneGeometry) {
                        cache.sceneMinimum = vertex;
                        cache.sceneMaximum = vertex;
                        cache.hasSceneGeometry = true;
                    } else {
                        cache.sceneMinimum = glm::min(cache.sceneMinimum, vertex);
                        cache.sceneMaximum = glm::max(cache.sceneMaximum, vertex);
                    }
                }
            }
            if(cancelled()) return std::unexpected("cancelled");
            return cache;
    }

    static std::optional<std::pair<double, double>> clipPreviewSegment(
        const glm::dvec2 &from, const glm::dvec2 &to, const double limit) {
        auto first = 0.0;
        auto last = 1.0;
        const auto delta = to - from;
        const auto clip = [&](const double direction, const double distance) {
            if(std::abs(direction) < 1e-15) return distance >= 0.0;
            const auto parameter = distance / direction;
            if(direction < 0.0) {
                if(parameter > last) return false;
                first = std::max(first, parameter);
            } else {
                if(parameter < first) return false;
                last = std::min(last, parameter);
            }
            return true;
        };
        if(!clip(-delta.x, from.x + limit)
           || !clip(delta.x, limit - from.x)
           || !clip(-delta.y, from.y + limit)
           || !clip(delta.y, limit - from.y)) return std::nullopt;
        return std::pair { first, last };
    }

    std::optional<PreviewRenderCache> cullPreviewGeometry(
            const PreviewRenderCache &source,
            const PreviewViewSnapshot &view) const {
        PreviewRenderCache visible;
        const auto cancelled = [&] {
            return m_stopPreviewVisibilityRequested.load(std::memory_order_acquire)
                || m_latestPreviewGeneration.load(std::memory_order_acquire)
                    != view.generation;
        };
        visible.revision = source.revision;
        visible.sceneMinimum = source.sceneMinimum;
        visible.sceneMaximum = source.sceneMaximum;
        visible.hasSceneGeometry = source.hasSceneGeometry;
        visible.selectionTargets = source.selectionTargets;
        const auto project = [&](const glm::dvec3 &point) {
            const auto transformed = view.orientation * displayOffset(point - view.pivot);
            return glm::dvec2(
                (transformed.x + view.pan.x) / (view.halfHeight * view.aspect),
                (transformed.z + view.pan.y) / view.halfHeight);
        };

        glm::dvec3 weightedCentroid{};
        auto centroidWeight = 0.0;
        const auto cullLines = [&](const std::vector<glm::dvec3> &input,
                                   std::vector<glm::dvec3> &output,
                                   const bool includeInCentroid) {
            output.reserve(input.size());
            for(std::size_t index = 1; index < input.size(); index += 2) {
                if(cancelled()) return false;
                const auto &from = input[index - 1];
                const auto &to = input[index];
                const auto projectedFrom = project(from);
                const auto projectedTo = project(to);
                if(!clipPreviewSegment(projectedFrom, projectedTo,
                        1.0 + PREVIEW_VISIBILITY_MARGIN)) continue;
                output.push_back(from);
                output.push_back(to);
                if(!includeInCentroid) continue;
                const auto clipped = clipPreviewSegment(projectedFrom, projectedTo, 1.0);
                if(!clipped) continue;
                const auto [first, last] = *clipped;
                const auto clippedFrom = glm::mix(projectedFrom, projectedTo, first);
                const auto clippedTo = glm::mix(projectedFrom, projectedTo, last);
                const auto weight = glm::length(clippedTo - clippedFrom);
                if(weight <= 1e-15) continue;
                weightedCentroid += glm::mix(from, to, (first + last) * 0.5) * weight;
                centroidWeight += weight;
            }
            return true;
        };
        const auto cullPoints = [&](const std::vector<glm::dvec3> &input,
                                    std::vector<glm::dvec3> &output) {
            output.reserve(input.size());
            for(const auto &point : input) {
                if(cancelled()) return false;
                const auto projected = project(point);
                if(std::abs(projected.x) <= 1.0 + PREVIEW_VISIBILITY_MARGIN
                   && std::abs(projected.y) <= 1.0 + PREVIEW_VISIBILITY_MARGIN)
                    output.push_back(point);
            }
            return true;
        };

        if(!cullLines(source.feedLines, visible.feedLines, true)
           ||!cullLines(source.rapidLines, visible.rapidLines, true)
           ||!cullLines(source.g53FeedLines, visible.g53FeedLines, true)
           ||!cullLines(source.g53RapidLines, visible.g53RapidLines, true)
           ||!cullLines(source.arcLines, visible.arcLines, true)
           ||!cullLines(source.probeLines, visible.probeLines, true)
           ||!cullLines(source.g64SplineLines, visible.g64SplineLines, true)
           ||!cullLines(source.g64ClusterSplineLines, visible.g64ClusterSplineLines, true)
           ||!cullLines(source.g64SourceLineLines, visible.g64SourceLineLines, false)
           ||!cullLines(source.g64SourceArcLines, visible.g64SourceArcLines, false)
           ||!cullLines(source.g64ControlPolygon, visible.g64ControlPolygon, false)
           ||!cullPoints(source.g64ControlPoints, visible.g64ControlPoints)
           ||!cullPoints(source.darkPoints, visible.darkPoints)
           ||!cullPoints(source.lightPoints, visible.lightPoints)) return std::nullopt;
        visible.selectableSegments.reserve(source.selectableSegments.size());
        for(const auto &segment : source.selectableSegments) {
            if(cancelled()) return std::nullopt;
            if(clipPreviewSegment(project(segment.from), project(segment.to),
                                  1.0 + PREVIEW_VISIBILITY_MARGIN))
                visible.selectableSegments.push_back(segment);
        }
        if(centroidWeight > 0.0) visible.visibleCentroid = weightedCentroid / centroidWeight;

        visible.clusterGeometricJerkComb.reserve(source.clusterGeometricJerkComb.size());
        for(const auto &sample : source.clusterGeometricJerkComb) {
            if(cancelled()) return std::nullopt;
            const auto projected = project(sample.position);
            if(std::abs(projected.x) > 1.0 + PREVIEW_VISIBILITY_MARGIN
               || std::abs(projected.y) > 1.0 + PREVIEW_VISIBILITY_MARGIN) continue;
            visible.maximumClusterGeometricJerk = std::max(
                visible.maximumClusterGeometricJerk, sample.magnitude);
            visible.clusterGeometricJerkComb.push_back(sample);
        }
        return visible;
    }

    void previewVisibilityWork() {
        ngc::PreparedPreviewScene scene;
        bool hasScene = false;
        bool hasCompleteSceneBounds = false;
        glm::dvec3 completeSceneMinimum{};
        glm::dvec3 completeSceneMaximum{};
        std::uint64_t processedGeneration = 0;
        auto nextBuild = std::chrono::steady_clock::now();
        for(;;) {
            PreviewViewSnapshot view;
            {
                std::unique_lock lock(m_previewVisibilityMutex);
                m_previewVisibilityCv.wait(lock, [&] {
                    return m_stopPreviewVisibility
                        || (m_hasRequestedPreviewView
                            && m_requestedPreviewView.generation != processedGeneration);
                });
                if(m_stopPreviewVisibility) return;
                const auto now = std::chrono::steady_clock::now();
                if(now < nextBuild) {
                    m_previewVisibilityCv.wait_until(lock, nextBuild,
                        [&] { return m_stopPreviewVisibility; });
                    if(m_stopPreviewVisibility) return;
                }
                view = m_requestedPreviewView;
            }

            if(!hasScene || scene.revision != view.previewRevision) {
                scene = m_worker.lock([&] { return m_worker.preparedPreview(); });
                hasScene = true;
                hasCompleteSceneBounds = false;
                view.previewRevision = scene.revision;
            }
            auto source = buildPreviewGeometry(
                scene, view, hasCompleteSceneBounds);
            if(!source) {
                if(source.error() != "cancelled")
                    std::println(stderr, "Preview geometry rebuild failed: {}", source.error());
                std::scoped_lock lock(m_previewVisibilityMutex);
                processedGeneration = view.generation;
                continue;
            }
            if(!hasCompleteSceneBounds && source->hasSceneGeometry) {
                completeSceneMinimum = source->sceneMinimum;
                completeSceneMaximum = source->sceneMaximum;
                hasCompleteSceneBounds = true;
            } else if(hasCompleteSceneBounds) {
                source->sceneMinimum = completeSceneMinimum;
                source->sceneMaximum = completeSceneMaximum;
                source->hasSceneGeometry = true;
            }
            auto visible = cullPreviewGeometry(*source, view);
            if(!visible) {
                std::scoped_lock lock(m_previewVisibilityMutex);
                processedGeneration = view.generation;
                continue;
            }
            {
                std::scoped_lock lock(m_previewVisibilityMutex);
                if(m_stopPreviewVisibility) return;
                if(view.generation >= m_readyPreviewGeneration) {
                    m_readyPreviewGeneration = view.generation;
                    m_readyPreviewRenderCache = std::move(*visible);
                }
                processedGeneration = view.generation;
            }
            nextBuild = std::chrono::steady_clock::now() + PREVIEW_VISIBILITY_PERIOD;
        }
    }

    void requestPreviewVisibility(const double aspect, const int width, const int height) {
        const auto revision = m_worker.lock([&] { return m_worker.preparedPreview().revision; });
        std::scoped_lock lock(m_previewVisibilityMutex);
        const auto changed = !m_hasRequestedPreviewView
            || m_requestedPreviewView.orientation != m_modelOrientation
            || m_requestedPreviewView.pivot != m_modelPivot
            || m_requestedPreviewView.pan != m_viewPan
            || m_requestedPreviewView.halfHeight != m_viewHalfHeight
            || m_requestedPreviewView.aspect != aspect
            || m_requestedPreviewView.viewportWidth != width
            || m_requestedPreviewView.viewportHeight != height
            || m_requestedPreviewView.previewRevision != revision;
        if(!changed) return;
        m_requestedPreviewView.orientation = m_modelOrientation;
        m_requestedPreviewView.pivot = m_modelPivot;
        m_requestedPreviewView.pan = m_viewPan;
        m_requestedPreviewView.halfHeight = m_viewHalfHeight;
        m_requestedPreviewView.aspect = aspect;
        m_requestedPreviewView.viewportWidth = width;
        m_requestedPreviewView.viewportHeight = height;
        m_requestedPreviewView.previewRevision = revision;
        ++m_requestedPreviewView.generation;
        m_latestPreviewGeneration.store(
            m_requestedPreviewView.generation, std::memory_order_release);
        m_hasRequestedPreviewView = true;
        m_previewVisibilityCv.notify_one();
    }

    void consumePreviewVisibilityResult() {
        std::optional<PreviewRenderCache> ready;
        {
            std::scoped_lock lock(m_previewVisibilityMutex);
            if(!m_readyPreviewRenderCache) return;
            ready = std::move(m_readyPreviewRenderCache);
            m_readyPreviewRenderCache.reset();
        }
        if(ready->visibleCentroid&&!m_rotationDragHasPivot) {
            const auto compensation = m_modelOrientation
                * displayOffset(*ready->visibleCentroid - m_modelPivot);
            m_viewPan.x += compensation.x;
            m_viewPan.y += compensation.z;
            m_modelPivot = *ready->visibleCentroid;
        }
        if(m_previewRenderCache.revision != ready->revision) clearPreviewSelection();
        m_previewRenderCache = std::move(*ready);
        if(!m_glBindBuffer || !m_glBufferData || m_previewGeometryBuffer == 0) return;

        std::vector<glm::dvec3> previewVertices;
        const std::array previewBatches {
            std::pair {PreviewBatch::Feed, &m_previewRenderCache.feedLines},
            std::pair {PreviewBatch::Rapid, &m_previewRenderCache.rapidLines},
            std::pair {PreviewBatch::G53Feed, &m_previewRenderCache.g53FeedLines},
            std::pair {PreviewBatch::G53Rapid, &m_previewRenderCache.g53RapidLines},
            std::pair {PreviewBatch::Arc, &m_previewRenderCache.arcLines},
            std::pair {PreviewBatch::Probe, &m_previewRenderCache.probeLines},
            std::pair {PreviewBatch::G64Spline, &m_previewRenderCache.g64SplineLines},
            std::pair {PreviewBatch::G64Cluster, &m_previewRenderCache.g64ClusterSplineLines},
            std::pair {PreviewBatch::G64SourceLine, &m_previewRenderCache.g64SourceLineLines},
            std::pair {PreviewBatch::G64SourceArc, &m_previewRenderCache.g64SourceArcLines},
            std::pair {PreviewBatch::G64ControlPolygon, &m_previewRenderCache.g64ControlPolygon},
            std::pair {PreviewBatch::G64ControlPoints, &m_previewRenderCache.g64ControlPoints},
            std::pair {PreviewBatch::DarkPoints, &m_previewRenderCache.darkPoints},
            std::pair {PreviewBatch::LightPoints, &m_previewRenderCache.lightPoints},
        };
        const auto previewVertexCount = std::accumulate(
            previewBatches.begin(), previewBatches.end(), std::size_t{},
            [](const std::size_t count, const auto &batch) { return count + batch.second->size(); });
        previewVertices.reserve(previewVertexCount);
        for(const auto &[batch, vertices] : previewBatches) {
            auto &range = m_previewRenderCache.bufferedRanges[static_cast<std::size_t>(batch)];
            range = { previewVertices.size(), vertices->size() };
            previewVertices.insert(previewVertices.end(), vertices->begin(), vertices->end());
        }
        m_glBindBuffer(GL_ARRAY_BUFFER_VALUE, m_previewGeometryBuffer);
        m_glBufferData(GL_ARRAY_BUFFER_VALUE,
                       static_cast<std::ptrdiff_t>(previewVertices.size() * sizeof(glm::dvec3)),
                       previewVertices.empty() ? nullptr : previewVertices.data(),
                       GL_STATIC_DRAW_VALUE);
        m_glBindBuffer(GL_ARRAY_BUFFER_VALUE, 0);
    }

    void render3D() {
        int windowWidth, windowHeight, framebufferWidth, framebufferHeight;
        glfwGetWindowSize(m_window, &windowWidth, &windowHeight);
        glfwGetFramebufferSize(m_window, &framebufferWidth, &framebufferHeight);
        const auto viewportLeft = static_cast<int>(std::round(m_viewportRect.x));
        const auto viewportTop = static_cast<int>(std::round(m_viewportRect.y));
        const auto width = std::max(static_cast<int>(std::round(m_viewportRect.z - m_viewportRect.x)), 1);
        const auto height = std::max(static_cast<int>(std::round(m_viewportRect.w - m_viewportRect.y)), 1);
        const auto scaleX = static_cast<double>(framebufferWidth) / std::max(windowWidth, 1);
        const auto scaleY = static_cast<double>(framebufferHeight) / std::max(windowHeight, 1);
        glViewport(static_cast<int>(std::round(viewportLeft * scaleX)),
                   framebufferHeight - static_cast<int>(std::round((viewportTop + height) * scaleY)),
                   std::max(static_cast<int>(std::round(width * scaleX)), 1),
                   std::max(static_cast<int>(std::round(height * scaleY)), 1));

        const auto navigationActive = m_mouseX >= m_viewportRect.x && m_mouseX <= m_viewportRect.z
            && m_mouseY >= m_viewportRect.y && m_mouseY <= m_viewportRect.w
            && !ImGui::GetIO().WantCaptureMouse;
        const auto middleDown = ImGui::IsMouseDown(ImGuiMouseButton_Middle);
        const auto ctrl = ImGui::IsKeyDown(ImGuiKey_LeftCtrl) || ImGui::IsKeyDown(ImGuiKey_RightCtrl);
        const auto shift = ImGui::IsKeyDown(ImGuiKey_LeftShift) || ImGui::IsKeyDown(ImGuiKey_RightShift);

        if(navigationActive && ImGui::IsKeyPressed(ImGuiKey_F, false)) {
            fitToolpathToView(width, height);
        }

        if(navigationActive && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
            selectPreviewGeometry(width, height, viewportLeft, viewportTop);

        if(ImGui::IsMouseClicked(ImGuiMouseButton_Middle)) {
            m_rotationDragHasPivot=navigationActive&&!ctrl&&!shift
                &&pickToolpathRotationPivot(width,height,viewportLeft,viewportTop);
        }
        if(!middleDown) m_rotationDragHasPivot=false;

        if(navigationActive&&middleDown&&!ctrl&&!shift&&m_rotationDragHasPivot) {
            const auto horizontal = glm::angleAxis(-m_mouseDX * 0.01, glm::dvec3(0.0, 0.0, 1.0));
            const auto vertical = glm::angleAxis(-m_mouseDY * 0.01, glm::dvec3(1.0, 0.0, 0.0));
            m_modelOrientation = glm::normalize(vertical * horizontal * m_modelOrientation);
        }

        if(navigationActive && middleDown && ctrl) {
            const auto worldUnitsPerPixel = 2.0 * m_viewHalfHeight / height;
            m_viewPan.x += m_mouseDX * worldUnitsPerPixel;
            m_viewPan.y -= m_mouseDY * worldUnitsPerPixel;
        }

        const auto scrollDelta = std::exchange(m_scrollDelta, 0.0);
        auto scaleFactor = 1.0;
        if(navigationActive && middleDown && shift) {
            scaleFactor *= std::exp(-m_mouseDY * 0.01);
        }
        if(navigationActive && scrollDelta != 0.0) {
            scaleFactor *= std::exp(scrollDelta * 0.15);
        }

        const auto aspect = static_cast<double>(width) / height;
        if(scaleFactor != 1.0) {
            const auto oldHalfHeight = m_viewHalfHeight;
            const auto newHalfHeight = std::clamp(oldHalfHeight * scaleFactor, m_sceneScale * 1e-9, m_sceneScale * 1e9);
            const auto mouseNdcX = 2.0 * (m_mouseX - viewportLeft) / width - 1.0;
            const auto mouseNdcY = 1.0 - 2.0 * (m_mouseY - viewportTop) / height;

            // Changing an orthographic projection normally zooms around the
            // screen center. Shift the view so the point under the cursor
            // remains under the cursor as the projection scale changes.
            m_viewPan.x += mouseNdcX * aspect * (newHalfHeight - oldHalfHeight);
            m_viewPan.y += mouseNdcY * (newHalfHeight - oldHalfHeight);
            m_viewHalfHeight = newHalfHeight;
        }

        requestPreviewVisibility(aspect, width, height);
        consumePreviewVisibilityResult();

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glOrtho(-m_viewHalfHeight * aspect, m_viewHalfHeight * aspect,
                -m_viewHalfHeight, m_viewHalfHeight, -m_sceneScale * 1e6, m_sceneScale * 1e6);

        const auto view = glm::lookAt(glm::dvec3(0.0, -1.0, 0.0), glm::dvec3(0.0), glm::dvec3(0.0, 0.0, 1.0));
        auto model = glm::translate(glm::dmat4(1.0), glm::dvec3(m_viewPan.x, 0.0, m_viewPan.y));
        model *= glm::mat4_cast(m_modelOrientation);
        model = glm::scale(model, glm::dvec3(1.0, -1.0, 1.0));
        model = glm::translate(model, -m_modelPivot);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        glLoadMatrixd(glm::value_ptr(view * model));

        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glEnable(GL_LINE_SMOOTH);
        glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);
        glEnable(GL_POINT_SMOOTH);
        glHint(GL_POINT_SMOOTH_HINT, GL_NICEST);

        struct CoordinateDisplay {
            ngc::WorkCoordinateSystem active;
            std::vector<ngc::WorkCoordinateSystem> used;
        };

        auto coordinates = m_worker.lock([&] {
            const auto &machine = m_worker.machine();
            CoordinateDisplay result {
                .active = {
                    .name = std::string(ngc::name(*machine.state().modeCoordSys)),
                    .offset = machine.workOffset(),
                },
                .used = {},
            };
            for(const auto &presentation : m_worker.preparedPreview().presentations) {
                if(!presentation.workCoordinateSystem) continue;
                const auto &candidate = *presentation.workCoordinateSystem;
                const auto found = std::ranges::find_if(result.used, [&](const auto &value) {
                    return value.name == candidate.name;
                });
                if(found == result.used.end()) result.used.push_back(candidate);
                else *found = candidate;
            }
            return result;
        });
        const auto simulationCoordinates = m_simulation.snapshot();
        const auto continuingStatus=m_lastJerkCombStatus==ngc::SimulationStatus::Running
            ||m_lastJerkCombStatus==ngc::SimulationStatus::Holding
            ||m_lastJerkCombStatus==ngc::SimulationStatus::Paused;
        const auto newSimulation=simulationCoordinates.status==ngc::SimulationStatus::Running
            &&(!continuingStatus
               ||simulationCoordinates.servoTicks<m_lastJerkCombServoTicks);
        if(newSimulation) {
            m_executedJerkComb.clear();
            m_pendingJerkObservation.reset();
            m_executedJerkServoPeriodsSinceTooth=0;
        }
        const auto executedJerkSamples=m_simulation.takeExecutedJerkSamples();
        if(m_showExecutedJerkComb&&m_pathJerk>0.0&&std::isfinite(m_pathJerk)) {
            for(const auto &sample:executedJerkSamples) {
                const glm::dvec3 position{
                    sample.position.x,sample.position.y,sample.position.z};
                const auto utilization=sample.magnitude/m_pathJerk;
                ++m_executedJerkServoPeriodsSinceTooth;
                if(!m_pendingJerkObservation) {
                    m_pendingJerkObservation=PendingJerkObservation{position,utilization};
                    continue;
                }
                const auto previous=*m_pendingJerkObservation;
                const auto delta=position-previous.position;
                const auto segmentLength=glm::length(delta);
                if(m_executedJerkServoPeriodsSinceTooth>=10) {
                    m_executedJerkServoPeriodsSinceTooth=0;
                    if(segmentLength<=1e-12) {
                        m_pendingJerkObservation=PendingJerkObservation{position,utilization};
                        continue;
                    }
                    const auto tangent=delta/segmentLength;
                    auto normal=glm::cross(glm::dvec3(0.0,0.0,1.0),tangent);
                    if(glm::length(normal)<=1e-12)
                        normal=glm::cross(glm::dvec3(0.0,1.0,0.0),tangent);
                    normal=glm::normalize(normal);
                    if(m_executedJerkComb.size()<100000)
                        m_executedJerkComb.push_back({position,normal,utilization});
                }
                m_pendingJerkObservation=PendingJerkObservation{position,utilization};
            }
        } else {
            m_pendingJerkObservation.reset();
            m_executedJerkServoPeriodsSinceTooth=0;
        }
        m_lastJerkCombStatus=simulationCoordinates.status;
        m_lastJerkCombServoTicks=simulationCoordinates.servoTicks;
        for(const auto &workCoordinateSystem : simulationCoordinates.usedWorkCoordinateSystems) {
            const auto match = std::ranges::find_if(coordinates.used, [&](const auto &value) {
                return value.name == workCoordinateSystem.name;
            });
            if(match == coordinates.used.end()) coordinates.used.push_back(workCoordinateSystem);
            else *match = workCoordinateSystem;
        }
        if(simulationCoordinates.activePresentation.workCoordinateSystem) {
            coordinates.active =
                *simulationCoordinates.activePresentation.workCoordinateSystem;
        }

        const auto drawTriad = [](const glm::dvec3 &origin, const double length, const bool dashed, const double intensity) {
            if(dashed) {
                glEnable(GL_LINE_STIPPLE);
                glLineStipple(1, 0x3333);
            }

            glBegin(GL_LINES);
            glColor3d(intensity, 0.2 * intensity, 0.2 * intensity);
            glVertex3d(origin.x, origin.y, origin.z);
            glVertex3d(origin.x + length, origin.y, origin.z);
            glColor3d(0.2 * intensity, intensity, 0.2 * intensity);
            glVertex3d(origin.x, origin.y, origin.z);
            glVertex3d(origin.x, origin.y + length, origin.z);
            glColor3d(0.25 * intensity, 0.45 * intensity, intensity);
            glVertex3d(origin.x, origin.y, origin.z);
            glVertex3d(origin.x, origin.y, origin.z + length);
            glEnd();

            if(dashed) {
                glDisable(GL_LINE_STIPPLE);
            }

            glEnable(GL_POINT_SMOOTH);
            glPointSize(dashed ? 7.0f : 9.0f);
            glBegin(GL_POINTS);
            glColor3d(intensity, (dashed ? 0.75 : 0.95) * intensity,
                      (dashed ? 0.15 : 0.95) * intensity);
            glVertex3d(origin.x, origin.y, origin.z);
            glEnd();
        };

        glLineWidth(2.0f);
        drawTriad({ 0.0, 0.0, 0.0 }, MACHINE_TRIAD_LENGTH, false, 0.55);
        for(const auto &workCoordinateSystem : coordinates.used) {
            if(workCoordinateSystem.name == coordinates.active.name) continue;
            const auto &offset = workCoordinateSystem.offset;
            glLineWidth(2.0f);
            drawTriad({ offset.x, offset.y, offset.z }, WORK_TRIAD_LENGTH, true, 0.35);
        }
        glLineWidth(5.0f);
        drawTriad({ coordinates.active.offset.x, coordinates.active.offset.y, coordinates.active.offset.z },
                  WORK_TRIAD_LENGTH, true, 1.0);
        glLineWidth(1.0f);
        glPointSize(1.0f);

        const auto projectPoint = [&](const glm::dvec3 &point) {
            const auto transformed = m_modelOrientation * displayOffset(point - m_modelPivot);
            const auto ndcX = (transformed.x + m_viewPan.x) / (m_viewHalfHeight * aspect);
            const auto ndcY = (transformed.z + m_viewPan.y) / m_viewHalfHeight;
            return ImVec2(
                static_cast<float>(viewportLeft + (ndcX + 1.0) * width * 0.5),
                static_cast<float>(viewportTop + (1.0 - ndcY) * height * 0.5));
        };

        const auto machineOrigin = projectPoint({ 0.0, 0.0, 0.0 });
        const auto workOrigin = projectPoint({ coordinates.active.offset.x, coordinates.active.offset.y, coordinates.active.offset.z });
        const auto screenDifference = ImVec2(workOrigin.x - machineOrigin.x, workOrigin.y - machineOrigin.y);
        const auto originsOverlap = screenDifference.x * screenDifference.x + screenDifference.y * screenDifference.y < 24.0f * 24.0f;
        const auto machineLabelPosition = ImVec2(machineOrigin.x + 8.0f, machineOrigin.y - (originsOverlap ? 28.0f : 18.0f));
        const auto workLabelPosition = ImVec2(workOrigin.x + 8.0f, workOrigin.y + (originsOverlap ? 6.0f : -18.0f));

        auto *drawList = ImGui::GetForegroundDrawList(ImGui::GetMainViewport());
        drawList->AddText(machineLabelPosition, IM_COL32(180, 180, 180, 255), "MCS");
        drawList->AddText(
            workLabelPosition,
            IM_COL32(255, 205, 45, 255),
            std::format("{} WCS", coordinates.active.name).c_str());
        for(const auto &workCoordinateSystem : coordinates.used) {
            if(workCoordinateSystem.name == coordinates.active.name) continue;
            const auto &offset = workCoordinateSystem.offset;
            const auto labelPosition = projectPoint({ offset.x, offset.y, offset.z });
            drawList->AddText({ labelPosition.x + 8.0f, labelPosition.y - 18.0f },
                              IM_COL32(170, 145, 70, 210),
                              std::format("{} WCS", workCoordinateSystem.name).c_str());
        }

        const auto renderTimeText=std::format(
            "Render: {:.2f} ms",m_lastFrameRenderSeconds*1000.0);
        const auto renderTimeSize=ImGui::CalcTextSize(renderTimeText.c_str());
        constexpr float RENDER_TIME_PADDING=8.0f;
        const ImVec2 renderTimePosition {
            m_viewportRect.z-renderTimeSize.x-RENDER_TIME_PADDING,
            m_viewportRect.w-renderTimeSize.y-RENDER_TIME_PADDING,
        };
        drawList->AddText({renderTimePosition.x+1.0f,renderTimePosition.y+1.0f},
                          IM_COL32(0,0,0,210),renderTimeText.c_str());
        drawList->AddText(renderTimePosition,IM_COL32(210,220,225,255),
                          renderTimeText.c_str());

        const auto drawVertices = [](const std::vector<glm::dvec3> &vertices, const GLenum primitive,
                                     const double red, const double green, const double blue,
                                     const int stippleFactor = 0,
                                     const GLushort stipplePattern = 0xFFFF,
                                     const double opacity = 1.0) {
            if(vertices.empty()) return;
            if(stippleFactor > 0) {
                glEnable(GL_LINE_STIPPLE);
                glLineStipple(stippleFactor, stipplePattern);
            }
            glColor4d(red, green, blue, opacity);
            glEnableClientState(GL_VERTEX_ARRAY);
            glVertexPointer(3, GL_DOUBLE, sizeof(glm::dvec3), &vertices.front().x);
            glDrawArrays(primitive, 0, static_cast<GLsizei>(vertices.size()));
            glDisableClientState(GL_VERTEX_ARRAY);
            if(stippleFactor > 0) glDisable(GL_LINE_STIPPLE);
        };
        const auto drawBufferedVertices = [&](const GLuint buffer, const std::size_t first,
                                              const std::size_t count,
                                              const GLenum primitive, const double red,
                                              const double green, const double blue,
                                              const int stippleFactor = 0,
                                              const GLushort stipplePattern = 0xFFFF,
                                              const double opacity = 1.0) {
            if(buffer == 0 || count == 0 || !m_glBindBuffer) return false;
            if(stippleFactor > 0) {
                glEnable(GL_LINE_STIPPLE);
                glLineStipple(stippleFactor, stipplePattern);
            }
            glColor4d(red, green, blue, opacity);
            m_glBindBuffer(GL_ARRAY_BUFFER_VALUE, buffer);
            glEnableClientState(GL_VERTEX_ARRAY);
            glVertexPointer(3, GL_DOUBLE, sizeof(glm::dvec3),
                            reinterpret_cast<const void *>(first * sizeof(glm::dvec3)));
            glDrawArrays(primitive, 0, static_cast<GLsizei>(count));
            glDisableClientState(GL_VERTEX_ARRAY);
            m_glBindBuffer(GL_ARRAY_BUFFER_VALUE, 0);
            if(stippleFactor > 0) glDisable(GL_LINE_STIPPLE);
            return true;
        };
        const auto drawPreview = [&](const PreviewBatch batch,
                                     const std::vector<glm::dvec3> &fallback,
                                     const GLenum primitive, const double red,
                                     const double green, const double blue,
                                     const int stippleFactor = 0,
                                     const GLushort stipplePattern = 0xFFFF,
                                     const double opacity = 1.0) {
            const auto &range = m_previewRenderCache.bufferedRanges[static_cast<std::size_t>(batch)];
            if(!drawBufferedVertices(m_previewGeometryBuffer, range.first, range.count,
                                     primitive, red, green, blue, stippleFactor, stipplePattern,
                                     opacity))
                drawVertices(fallback, primitive, red, green, blue, stippleFactor,
                             stipplePattern, opacity);
        };

        if(m_glBindBuffer) m_glBindBuffer(GL_ARRAY_BUFFER_VALUE, 0);
        glLineWidth(1.5f);
        drawPreview(PreviewBatch::G64SourceLine, m_previewRenderCache.g64SourceLineLines,
                    GL_LINES, 0.4f, 0.4f, 1.0f, 0, 0xFFFF, 0.5);
        drawPreview(PreviewBatch::G64SourceArc, m_previewRenderCache.g64SourceArcLines,
                    GL_LINES, 0.4f, 1.0f, 0.4f, 0, 0xFFFF, 0.5);
        glLineWidth(2.0f);
        drawPreview(PreviewBatch::Feed, m_previewRenderCache.feedLines, GL_LINES, 0.4f, 0.4f, 1.0f);
        drawPreview(PreviewBatch::G53Feed, m_previewRenderCache.g53FeedLines, GL_LINES, 1.0f, 1.0f, 0.4f);
        drawPreview(PreviewBatch::Arc, m_previewRenderCache.arcLines, GL_LINES, 0.4f, 1.0f, 0.4f);
        drawPreview(PreviewBatch::Probe, m_previewRenderCache.probeLines, GL_LINES, 1.0f, 0.4f, 0.2f);
        glLineWidth(1.0f);
        drawPreview(PreviewBatch::G64Spline, m_previewRenderCache.g64SplineLines, GL_LINES, 1.0f, 0.2f, 1.0f);
        drawPreview(PreviewBatch::G64Cluster, m_previewRenderCache.g64ClusterSplineLines, GL_LINES, 0.1f, 1.0f, 1.0f);
        if(m_showClusterGeometricJerkComb
           &&m_previewRenderCache.maximumClusterGeometricJerk>0.0) {
            const auto maximum=m_previewRenderCache.maximumClusterGeometricJerk;
            const auto logarithmicFloor=maximum*1e-6;
            const auto logarithmicMaximum=std::log1p(maximum/logarithmicFloor);
            const auto maximumToothLength=2.0*m_viewHalfHeight/height*55.0;
            glLineWidth(1.5f);
            glBegin(GL_LINES);
            for(const auto &sample:m_previewRenderCache.clusterGeometricJerkComb) {
                if(sample.magnitude<=0.0) continue;
                const auto normalized=std::log1p(sample.magnitude/logarithmicFloor)
                    /logarithmicMaximum;
                const auto toothLength=maximumToothLength*normalized;
                if(sample.geometricSpeedLimit+1e-12<sample.programmedSpeed)
                    glColor3d(1.0,0.12,0.08);
                else glColor3d(0.1,0.95,0.2);
                const auto end=sample.position+sample.normalDirection*toothLength;
                glVertex3d(sample.position.x,sample.position.y,sample.position.z);
                glVertex3d(end.x,end.y,end.z);
            }
            glEnd();
            drawList->AddText(
                {m_viewportRect.x+10.0f,m_viewportRect.y+10.0f},
                IM_COL32(225,225,225,255),
                std::format("Cluster |q'''| samples (log): red below feed, green at feed; peak {:.4g}",
                            maximum).c_str());
        }
        if(m_showExecutedJerkComb&&!m_executedJerkComb.empty()) {
            const auto toothLength=2.0*m_viewHalfHeight/height*20.0;
            glLineWidth(1.25f);
            glBegin(GL_LINES);
            for(const auto &tooth:m_executedJerkComb) {
                const auto used=std::clamp(tooth.utilization,0.0,1.0);
                const auto usedEnd=tooth.position+tooth.normal*(toothLength*used);
                const auto limitEnd=tooth.position+tooth.normal*toothLength;
                if(used>0.0) {
                    glColor4d(0.1,0.95,0.2,0.72);
                    glVertex3dv(glm::value_ptr(tooth.position));
                    glVertex3dv(glm::value_ptr(usedEnd));
                }
                if(used<1.0) {
                    glColor4d(1.0,0.12,0.08,0.65);
                    glVertex3dv(glm::value_ptr(usedEnd));
                    glVertex3dv(glm::value_ptr(limitEnd));
                }
            }
            glEnd();
        }
        glLineWidth(1.0f);
        drawPreview(PreviewBatch::G64ControlPolygon, m_previewRenderCache.g64ControlPolygon,
                    GL_LINES, 0.95f, 0.65f, 1.0f, 2, 0x3333);
        glPointSize(6.0f);
        drawPreview(PreviewBatch::G64ControlPoints, m_previewRenderCache.g64ControlPoints,
                    GL_POINTS, 1.0f, 0.75f, 1.0f);
        glPointSize(3.0f);
        glLineWidth(2.0f);
        drawPreview(PreviewBatch::G53Rapid, m_previewRenderCache.g53RapidLines,
                    GL_LINES, 1.0f, 1.0f, 0.4f, 10, 0x5555);
        drawPreview(PreviewBatch::Rapid, m_previewRenderCache.rapidLines,
                    GL_LINES, 0.4f, 0.4f, 1.0f, 4, 0x5555);
        if(!m_previewSelectedSourceLines.empty()) {
            glLineWidth(5.0f);
            glColor4d(1.0, 0.72, 0.08, 0.95);
            glBegin(GL_LINES);
            for(const auto &segment : m_previewRenderCache.selectableSegments) {
                if(segment.target >= m_previewRenderCache.selectionTargets.size()
                   || m_previewRenderCache.selectionTargets[segment.target].sourceLines
                        != m_previewSelectedSourceLines) continue;
                glVertex3dv(glm::value_ptr(segment.from));
                glVertex3dv(glm::value_ptr(segment.to));
            }
            glEnd();
        }
        glEnable(GL_POINT_SMOOTH);
        glPointSize(3.0f);
        drawPreview(PreviewBatch::DarkPoints, m_previewRenderCache.darkPoints,
                    GL_POINTS, 0.0f, 0.0f, 0.0f);
        drawPreview(PreviewBatch::LightPoints, m_previewRenderCache.lightPoints,
                    GL_POINTS, 0.1f, 0.55f, 0.1f);
        glDisable(GL_LINE_SMOOTH);
        glDisable(GL_POINT_SMOOTH);
        glLineWidth(1.0f);

        const auto simulation = m_simulation.snapshot();
        const auto toolPose = ngc::simulationToolPose(simulation);
        if(toolPose.geometry.number == 0) {
            drawNoToolCrosshair(simulation.machinePosition);
        } else {
            drawToolWireframe(toolPose);
        }
    }

    void saveMainProgram() {
        if(m_programSource.empty()) return;
        const auto &[source, name] = m_programSource.back();
        if(const auto result = ngc::writeFile(name, source); !result) {
            m_errorMessage = result.error().what();
            return;
        }
        m_programDirty = false;
        m_errorMessage.clear();
    }

    void rebuildMainProgramLines() {
        clearPreviewSelection();
        m_compiledSelectedSourceLine.reset();
        m_mainProgramLines.clear();
        if(m_programSource.empty()) return;

        std::istringstream stream(std::get<0>(m_programSource.back()));
        std::string line;
        while(std::getline(stream, line)) {
            if(!line.empty() && line.back() == '\r') line.pop_back();
            m_mainProgramLines.emplace_back(std::move(line));
        }
    }

    void copyCompiledSelectionToClipboard(const std::string_view source) const {
        std::vector<int> selectedLines;
        for(const auto &selected : m_previewSelectedSourceLines)
            if(selected.source == source) selectedLines.push_back(selected.line);
        if(selectedLines.empty() && m_compiledSelectedSourceLine
           && m_compiledSelectedSourceLine->source == source)
            selectedLines.push_back(m_compiledSelectedSourceLine->line);
        if(selectedLines.empty()) return;

        std::ranges::sort(selectedLines);
        const auto uniqueEnd = std::ranges::unique(selectedLines).begin();
        selectedLines.erase(uniqueEnd, selectedLines.end());
        std::string clipboard;
        auto appended = false;
        for(const auto line : selectedLines) {
            if(line <= 0 || line > static_cast<int>(m_mainProgramLines.size())) continue;
            if(appended) clipboard.push_back('\n');
            clipboard += m_mainProgramLines[static_cast<std::size_t>(line - 1)];
            appended = true;
        }
        if(appended) ImGui::SetClipboardText(clipboard.c_str());
    }

    void renderToolbar(const ImGuiViewport &viewport, const ngc::SimulationSnapshot &simulation,
                       const ngc::MachineSessionManagerState &managerState,
                       const ngc::MachineSessionManagerSnapshots &sessions) {
        ImGui::SetNextWindowPos(viewport.Pos);
        ImGui::SetNextWindowSize({ viewport.Size.x, m_toolbarHeight });
        constexpr auto flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove
            | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings;
        ImGui::Begin("##toolbar", nullptr, flags);

        const auto homingAvailable = m_simulation.homingAvailable();
        const auto controls = ngc::gui::machineSessionControls(simulation, homingAvailable);
        const auto target = ngc::gui::controlTargetName(managerState.authority.target);

        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("Control target:");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(120.0f);
        if (ImGui::BeginCombo("##control_target", target.data())) {
            constexpr std::array targets {
                ngc::MachineControlTarget::Simulation,
                ngc::MachineControlTarget::Machine,
            };
            for (const auto candidate : targets) {
                const auto name = ngc::gui::controlTargetName(candidate);
                const auto available =
                    ngc::gui::controlTargetAvailable(managerState, candidate);
                const auto selected = candidate == managerState.authority.target;
                ImGui::BeginDisabled(!available);
                if (ImGui::Selectable(name.data(), selected)) {
                    const auto result = m_simulation.selectControlTarget(candidate);
                    if (!result) {
                        m_errorMessage = std::format(
                            "{} control selection was rejected because {}.",
                            name, result.error());
                    } else {
                        m_controlAuthority = *result;
                        m_errorMessage.clear();
                    }
                }
                ImGui::EndDisabled();
                unavailableTooltip(!available,
                    ngc::gui::unavailableControlTargetReason(managerState, candidate));
                if (selected) {
                    ImGui::SetItemDefaultFocus();
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        ngc::JointMask configuredJoints = 0;
        for (const auto &joint : m_joints) {
            configuredJoints |= ngc::JointMask { 1 } << joint.id;
        }
        const auto simulateFromMachine = ngc::gui::simulateFromMachineControl(
            managerState, sessions.simulation, sessions.machine, configuredJoints);
        ImGui::BeginDisabled(!simulateFromMachine.available);
        if (ImGui::Button("Simulate from Machine")) {
            const auto result =
                m_simulation.simulateFromMachine(m_controlAuthority);
            if (!result) {
                m_errorMessage = std::format(
                    "Simulate from Machine was rejected because {}.",
                    result.error());
            } else {
                m_controlAuthority = *result;
                m_errorMessage.clear();
            }
        }
        ImGui::EndDisabled();
        unavailableTooltip(
            !simulateFromMachine.available,
            simulateFromMachine.unavailableReason);

        const auto simulationControlled =
            managerState.authority.target == ngc::MachineControlTarget::Simulation;
        const auto sessionRow = [&](const std::string_view name,
                                    const ngc::MachineSessionSnapshot *snapshot,
                                    const bool controlled) {
            if (!snapshot) {
                ImGui::TextDisabled("%s | Unavailable", name.data());
                return;
            }
            const auto sessionHomed = std::ranges::count_if(
                m_joints, [&](const auto &joint) {
                    return (snapshot->homedJoints
                            & (ngc::JointMask { 1 } << joint.id)) != 0;
                });
            ImGui::Text(
                "%s%s | Power: %s | Activity: %s | Operation: %s | Homed: %zu/%zu joints",
                name.data(), controlled ? " [CONTROL]" : "",
                ngc::gui::powerStateName(snapshot->powerState).data(),
                ngc::gui::machineActivityName(snapshot->machineActivity).data(),
                ngc::gui::programOperationName(snapshot->programOperation).data(),
                static_cast<std::size_t>(sessionHomed), m_joints.size());
        };
        const auto *simulationSession = sessions.simulation
            ? static_cast<const ngc::MachineSessionSnapshot *>(
                  &*sessions.simulation)
            : nullptr;
        const auto *machineSession = sessions.machine
            ? &*sessions.machine : nullptr;
        sessionRow("SIMULATION", simulationSession, simulationControlled);
        ImGui::SameLine();
        ImGui::SeparatorEx(ImGuiSeparatorFlags_Vertical);
        ImGui::SameLine();
        sessionRow(
            "MACHINE", machineSession,
            managerState.authority.target == ngc::MachineControlTarget::Machine);
        if (!managerState.machineAvailable) {
            unavailableTooltip(true,
                ngc::gui::unavailableControlTargetReason(
                    managerState, ngc::MachineControlTarget::Machine));
        }

        if(ImGui::Button("Open G-code")) m_enableOpenDialog = true;
        ImGui::SameLine();

        const auto compiledMode = m_programPaneMode == ProgramPaneMode::Compiled;
        const auto canPreview = compiledMode && !m_programSource.empty() && !m_worker.busy() && !m_previewAfterCompile;
        ImGui::BeginDisabled(!canPreview);
        if (ImGui::Button("Preview")) {
            const auto parameters = m_simulation.parameterSnapshot();
            if (!m_worker.setPersistentParameters(parameters)) {
                m_errorMessage = "Preview could not copy the controlled session's persistent parameters";
            } else if (m_worker.compile(m_programSource)) {
                m_previewAfterCompile = true;
            }
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(m_worker.busy());
        if(ImGui::Button("Clear Preview")) {
            m_worker.clearPreview();
            clearPreviewSelection();
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!m_previewRenderCache.hasSceneGeometry);
        if(ImGui::Button("Fit Toolpath to View")) {
            const auto width=std::max(static_cast<int>(std::round(
                m_viewportRect.z-m_viewportRect.x)),1);
            const auto height=std::max(static_cast<int>(std::round(
                m_viewportRect.w-m_viewportRect.y)),1);
            fitToolpathToView(width,height);
        }
        ImGui::EndDisabled();
        if(ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("Fit the complete preview toolpath to the viewport (F).");
        ImGui::SameLine();
        ImGui::SeparatorEx(ImGuiSeparatorFlags_Vertical);
        ImGui::SameLine();
        const auto emergencyStopLatched = managerState.guiEmergencyStopLatched
            || managerState.pendantEmergencyStopLatched
            || (sessions.simulation
                && sessions.simulation->emergencyStopLatchedSources != 0)
            || (sessions.machine
                && sessions.machine->emergencyStopLatchedSources != 0);
        ImGui::PushStyleColor(
            ImGuiCol_Button,
            emergencyStopLatched
                ? ImVec4{0.85f, 0.45f, 0.05f, 1.0f}
                : ImVec4{0.75f, 0.05f, 0.05f, 1.0f});
        ImGui::PushStyleColor(
            ImGuiCol_ButtonHovered,
            emergencyStopLatched
                ? ImVec4{0.95f, 0.55f, 0.10f, 1.0f}
                : ImVec4{0.90f, 0.10f, 0.10f, 1.0f});
        if (ImGui::Button("E-STOP")) {
            static_cast<void>(m_simulation.emergencyStop());
            m_errorMessage.clear();
        }
        ImGui::PopStyleColor(2);
        ImGui::SameLine();
        const auto powerOn = simulation.powerState == ngc::MachinePowerState::Off;
        const auto backendFaulted = simulation.powerState
            == ngc::MachinePowerState::Faulted;
        const auto backendUnavailable = simulation.powerState
            == ngc::MachinePowerState::Unavailable;
        const auto powerAvailable = emergencyStopLatched || backendFaulted
            || controls.canPowerOn || controls.canPowerOff;
        const auto powerLabel = emergencyStopLatched || backendFaulted ? "Reset"
            : backendUnavailable ? "Unavailable"
            : powerOn ? "On"
            : simulation.powerState == ngc::MachinePowerState::Starting ? "Starting..."
            : simulation.powerState == ngc::MachinePowerState::Stopping ? "Stopping..."
            : "Off";
        ImGui::BeginDisabled(!powerAvailable);
        if (ImGui::Button(powerLabel)) {
            if (emergencyStopLatched) {
                const auto reset = m_simulation.resetEmergencyStop();
                if (!reset) {
                    m_errorMessage = std::format(
                        "Emergency-stop reset was rejected because {}.",
                        reset.error());
                } else {
                    m_errorMessage.clear();
                }
            } else if (backendFaulted) {
                const auto reset =
                    m_simulation.resetBackendFault(m_controlAuthority);
                if (!reset) {
                    m_errorMessage = std::format(
                        "Backend fault reset was rejected because {}.",
                        reset.error());
                } else {
                    m_errorMessage.clear();
                }
            } else {
                const auto result = powerOn
                    ? m_simulation.powerOn(m_controlAuthority)
                    : m_simulation.powerOff(m_controlAuthority);
                if (!result) {
                    reportRejectedSessionAction(
                        powerOn ? "Machine power on" : "Machine power off", result);
                } else {
                    m_errorMessage.clear();
                }
            }
        }
        ImGui::EndDisabled();
        if (simulation.powerState == ngc::MachinePowerState::Starting
            || simulation.powerState == ngc::MachinePowerState::Stopping) {
            unavailableTooltip(true, "The controlled machine power transition is in progress.");
        } else if (simulation.powerState == ngc::MachinePowerState::Faulted) {
            unavailableTooltip(
                true, emergencyStopLatched
                    ? "Clear every E-stop source, then press Reset."
                    : "Press Reset to clear the backend fault and return Off.");
        } else if (backendUnavailable) {
            unavailableTooltip(
                true, "The executor process is unavailable. Restart the application before operating the machine.");
        } else {
            unavailableTooltip(!powerAvailable,
                "Stop the active operation before powering off the controlled machine.");
        }
        ImGui::SameLine();
        const auto startUnavailable = !compiledMode || m_programSource.empty() || !controls.canStart;
        ImGui::BeginDisabled(startUnavailable);
        if(ImGui::Button("Start")) {
            m_simulation.setTickMultiplier(m_simulationTickMultiplier);
            m_simulation.setRapidSpeed(m_simulatedRapidSpeed);
            const auto result = m_simulation.start(
                m_controlAuthority, m_programSource, m_tools, true);
            if (result) {
                m_programPaneMode = ProgramPaneMode::Compiled;
                m_errorMessage.clear();
            } else {
                reportRejectedSessionAction("Program start", result);
            }
        }
        ImGui::EndDisabled();
        if (!compiledMode || m_programSource.empty()) {
            unavailableTooltip(startUnavailable, "Compile a non-empty program before starting.");
        } else {
            unavailableTooltip(startUnavailable, ngc::gui::unavailableMotionReason(simulation));
        }
        ImGui::SameLine();
        const auto resume = controls.canResume;
        const auto feedControlAvailable = controls.canFeedHold || resume;
        const auto feedControlLabel = resume ? "Resume"
            : simulation.programOperation == ngc::ProgramOperationPresentation::FeedHoldPending
                ? "Holding..." : "Feed Hold";
        ImGui::BeginDisabled(!feedControlAvailable);
        if(ImGui::Button(feedControlLabel)) {
            const auto result = resume ? m_simulation.resume(m_controlAuthority)
                : m_simulation.feedHold(m_controlAuthority);
            if (!result) {
                reportRejectedSessionAction(resume ? "Resume" : "Feed Hold", result);
            } else {
                m_errorMessage.clear();
            }
        }
        ImGui::EndDisabled();
        unavailableTooltip(!feedControlAvailable,
                           "Feed Hold and Resume require a running or paused program.");
        ImGui::SameLine();
        ImGui::BeginDisabled(!controls.canStop);
        if(ImGui::Button("Stop")) {
            const auto result = m_simulation.stop(m_controlAuthority);
            if (!result) {
                reportRejectedSessionAction("Stop", result);
            } else {
                m_errorMessage.clear();
            }
        }
        ImGui::EndDisabled();
        unavailableTooltip(!controls.canStop, "No Simulation operation currently owns motion.");

        ImGui::SameLine();
        ImGui::BeginDisabled(!controls.canHome);
        if(ImGui::Button("Home")) {
            m_simulation.setTickMultiplier(m_simulationTickMultiplier);
            const auto result = m_simulation.home(m_controlAuthority);
            if (!result) {
                reportRejectedSessionAction("Homing", result);
            } else {
                m_errorMessage.clear();
            }
        }
        ImGui::EndDisabled();
        unavailableTooltip(!controls.canHome, homingAvailable
            ? ngc::gui::unavailableMotionReason(simulation)
            : "Homing is not configured for this Simulation session.");

        ImGui::SameLine();
        if(ImGui::Button(m_showJogPane ? "Hide Jog" : "Jog")) m_showJogPane = !m_showJogPane;

        ImGui::SameLine();
        ImGui::BeginDisabled(!simulationControlled);
        ImGui::SetNextItemWidth(90.0f);
        if(ImGui::InputInt("Speed multiplier", &m_simulationTickMultiplier, 1, 10)) {
            m_simulationTickMultiplier = std::clamp(m_simulationTickMultiplier, 1, 1000);
            m_simulation.setTickMultiplier(m_simulationTickMultiplier);
        }
        ImGui::EndDisabled();
        unavailableTooltip(
            !simulationControlled,
            "Accelerated playback is available only for Simulation.");
        ImGui::SameLine();
        if(ImGui::Button("Parameters")) m_enableMemoryWindow = true;
        ImGui::SameLine();
        if(ImGui::Button("Tool Table")) {
            m_tools = m_simulation.toolTable();
            initToolTableStrings();
            m_enableToolWindow = true;
        }
        ImGui::SameLine();
        const auto diagnosticsAvailable =
            simulation.simulationDiagnostics.has_value()
            || simulation.realtimeTiming.has_value();
        ImGui::BeginDisabled(!diagnosticsAvailable);
        if (ImGui::Button("Diagnostics")) {
            m_enableSimulationDiagnostics = true;
        }
        ImGui::EndDisabled();
        unavailableTooltip(
            !diagnosticsAvailable,
            "Executor diagnostics are not available for this session.");
        ImGui::End();
    }

    void renderProgramTab(const ngc::SimulationSnapshot &simulation) {
        const auto editMode = m_programPaneMode == ProgramPaneMode::Edit;
        ImGui::BeginDisabled(editMode);
        if(ImGui::Button("Edit")) m_programPaneMode = ProgramPaneMode::Edit;
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!editMode || m_programSource.empty() || m_worker.busy());
        if(ImGui::Button("Compile")) {
            m_programPaneMode = ProgramPaneMode::Compiled;
            if(!m_programSource.empty() && !m_worker.busy()) m_worker.compile(m_programSource);
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!m_programDirty);
        if(ImGui::Button("Save")) saveMainProgram();
        ImGui::EndDisabled();

        if(m_programSource.empty()) {
            ImGui::TextDisabled("Open a G-code program to begin.");
            return;
        }

        auto &[source, name] = m_programSource.back();
        ImGui::SameLine();
        ImGui::TextDisabled("%s%s", std::filesystem::path(name).filename().string().c_str(), m_programDirty ? " *" : "");
        ImGui::Separator();

        ImGui::BeginChild("##program_content", { 0.0f, 0.0f }, ImGuiChildFlags_None);

        if(m_programPaneMode == ProgramPaneMode::Edit) {
            if(ImGui::InputTextMultiline("##gcode_editor", &source, { -1.0f, -1.0f },
                                         ImGuiInputTextFlags_AllowTabInput)) {
                m_programDirty = true;
                rebuildMainProgramLines();
            }
        } else {
            const auto lineState = sourceLineExecutionState(simulation, name);
            const auto previewSelected = [&](const int line) {
                return std::ranges::contains(
                    m_previewSelectedSourceLines, PreviewSourceLine{name, line});
            };
            if(ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_C,
                               ImGuiInputFlags_RouteGlobal))
                copyCompiledSelectionToClipboard(name);

            ImGuiListClipper clipper;
            clipper.Begin(static_cast<int>(m_mainProgramLines.size()));
            if(lineState.currentLine && *lineState.currentLine > 0
               && *lineState.currentLine <= static_cast<int>(m_mainProgramLines.size())) {
                clipper.IncludeItemByIndex(*lineState.currentLine - 1);
            }
            if(m_previewSelectionScrollLine
               && m_previewSelectionScrollLine->source == name
               && m_previewSelectionScrollLine->line > 0
               && m_previewSelectionScrollLine->line
                    <= static_cast<int>(m_mainProgramLines.size()))
                clipper.IncludeItemByIndex(m_previewSelectionScrollLine->line - 1);
            while(clipper.Step()) {
                for(int index = clipper.DisplayStart; index < clipper.DisplayEnd; ++index) {
                    const auto lineNumber = index + 1;
                    const auto active = lineState.active(lineNumber);
                    const auto completed = lineState.completed(lineNumber);
                    const auto selectedByPreview = previewSelected(lineNumber);
                    const auto selectedManually = m_compiledSelectedSourceLine
                        == PreviewSourceLine{name, lineNumber};
                    ImGui::PushStyleColor(ImGuiCol_Header,
                        lineState.highlight(lineNumber,
                            selectedByPreview || selectedManually));
                    if(ImGui::Selectable(
                            std::format("{:5}  {}", lineNumber, m_mainProgramLines[index]).c_str(),
                            active || completed || selectedByPreview || selectedManually)) {
                        clearPreviewSelection();
                        m_compiledSelectedSourceLine = PreviewSourceLine{name, lineNumber};
                    }
                    if(lineState.current(lineNumber)) ImGui::SetScrollHereY(0.5f);
                    if(m_previewSelectionScrollLine
                       && *m_previewSelectionScrollLine == PreviewSourceLine{name, lineNumber}) {
                        if(!lineState.current(lineNumber)) ImGui::SetScrollHereY(0.5f);
                        m_previewSelectionScrollLine.reset();
                    }
                    ImGui::PopStyleColor();
                }
            }
        }
        ImGui::EndChild();
    }

    void submitMdiBlock() {
        if(m_mdiInput.find_first_not_of(" \t\r\n") == std::string::npos) return;

        m_mdiHistory.emplace_back(std::move(m_mdiInput));
        std::string source(m_mdiHistory.size() - 1, '\n');
        source += m_mdiHistory.back();
        source += '\n';

        auto programs = m_autoloadSource;
        programs.emplace_back(std::move(source), std::string(MDI_SOURCE_NAME));

        m_simulation.setTickMultiplier(m_simulationTickMultiplier);
        m_simulation.setRapidSpeed(m_simulatedRapidSpeed);
        const auto result = m_simulation.start(
            m_controlAuthority, programs, m_tools, true);
        if(!result) {
            m_mdiInput = std::move(m_mdiHistory.back());
            m_mdiHistory.pop_back();
            reportRejectedSessionAction("MDI", result);
            return;
        }

        m_mdiInput.clear();
        m_errorMessage.clear();
    }

    void renderMdiTab(const ngc::SimulationSnapshot &simulation) {
        const auto lineState = sourceLineExecutionState(simulation, MDI_SOURCE_NAME);
        const auto controls =
            ngc::gui::machineSessionControls(simulation, m_simulation.homingAvailable());

        const auto inputHeight = ImGui::GetFrameHeightWithSpacing();
        if(ImGui::BeginChild("##mdi_history", { 0.0f, -inputHeight }, ImGuiChildFlags_Borders)) {
            ImGuiListClipper clipper;
            clipper.Begin(static_cast<int>(m_mdiHistory.size()));
            while(clipper.Step()) {
                for(int index = clipper.DisplayStart; index < clipper.DisplayEnd; ++index) {
                    const auto lineNumber = index + 1;
                    const auto label = std::format("{:5}  {}", index + 1, m_mdiHistory[index]);
                    ImGui::PushStyleColor(ImGuiCol_Header, lineState.highlight(lineNumber));
                    if(ImGui::Selectable(label.c_str())) m_mdiInput = m_mdiHistory[index];
                    if(lineState.current(lineNumber)) ImGui::SetScrollHereY(0.5f);
                    ImGui::PopStyleColor();
                }
            }
        }
        ImGui::EndChild();

        const auto buttonWidth = ImGui::CalcTextSize("Run").x + ImGui::GetStyle().FramePadding.x * 2.0f;
        ImGui::SetNextItemWidth(std::max(1.0f, ImGui::GetContentRegionAvail().x - buttonWidth
                                               - ImGui::GetStyle().ItemSpacing.x));
        ImGui::BeginDisabled(!controls.canStart);
        const auto submittedWithEnter = ImGui::InputText("##mdi_input", &m_mdiInput,
                                                         ImGuiInputTextFlags_EnterReturnsTrue);
        ImGui::SameLine();
        const auto submittedWithButton = ImGui::Button("Run");
        if(ImGui::IsItemHovered()) ImGui::SetTooltip("Run this block on the simulated machine.");
        ImGui::EndDisabled();
        unavailableTooltip(!controls.canStart, ngc::gui::unavailableMotionReason(simulation));
        if(submittedWithEnter || submittedWithButton) submitMdiBlock();
    }

    void renderProgramPane(const ImGuiViewport &viewport, const ngc::SimulationSnapshot &simulation,
                           const float contentBottom) {
        ImGui::SetNextWindowPos({ viewport.Pos.x, viewport.Pos.y + m_toolbarHeight });
        ImGui::SetNextWindowSize({ m_programPaneWidth, contentBottom - viewport.Pos.y - m_toolbarHeight });
        constexpr auto flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove
            | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings;
        ImGui::Begin("##program_pane", nullptr, flags);

        if(ImGui::BeginTabBar("##left_pane_tabs")) {
            if(ImGui::BeginTabItem("Program")) {
                renderProgramTab(simulation);
                ImGui::EndTabItem();
            }
            if(ImGui::BeginTabItem("MDI")) {
                renderMdiTab(simulation);
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }
        ImGui::End();
    }

    static const char *axisLabel(const ngc::Machine::Axis axis) {
        switch(axis) {
            case ngc::Machine::Axis::X: return "X";
            case ngc::Machine::Axis::Y: return "Y";
            case ngc::Machine::Axis::Z: return "Z";
            case ngc::Machine::Axis::A: return "A";
            case ngc::Machine::Axis::B: return "B";
            case ngc::Machine::Axis::C: return "C";
        }
        return "?";
    }

    static ngc::AxisId jogAxis(const ngc::Machine::Axis axis) {
        return static_cast<ngc::AxisId>(static_cast<std::uint8_t>(axis));
    }

    void renderJogPane(const ImGuiViewport &viewport, const ngc::SimulationSnapshot &simulation,
                       const float contentBottom) {
        const auto left = viewport.Pos.x + viewport.Size.x - m_jogPaneWidth;
        ImGui::SetNextWindowPos({ left, viewport.Pos.y + m_toolbarHeight });
        ImGui::SetNextWindowSize({ m_jogPaneWidth, contentBottom - viewport.Pos.y - m_toolbarHeight });
        constexpr auto flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove
            | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings;
        ImGui::Begin("##jog_pane", nullptr, flags);

        const auto dro = ngc::gui::operatorDro(simulation);
        ImGui::TextUnformatted("Operator DRO");
        if (ImGui::BeginTable("##operator_dro", 4, ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_RowBg
                | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("Axis", ImGuiTableColumnFlags_WidthFixed, 34.0f);
            ImGui::TableSetupColumn("MCS");
            ImGui::TableSetupColumn("WCS");
            ImGui::TableSetupColumn("Tool tip");
            ImGui::TableHeadersRow();
            for (const auto &axis : m_axes) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(axisLabel(axis.axis));
                ImGui::TableNextColumn();
                ImGui::Text("% .4f", ngc::machineAxisPositionComponent(dro.machinePosition, axis.axis));
                ImGui::TableNextColumn();
                ImGui::Text("% .4f", ngc::machineAxisPositionComponent(dro.workPosition, axis.axis));
                ImGui::TableNextColumn();
                ImGui::Text("% .4f", ngc::machineAxisPositionComponent(dro.toolTipPosition, axis.axis));
            }
            ImGui::EndTable();
        }

        const auto homed = std::ranges::count_if(m_joints, [&](const auto &joint) {
            return (simulation.homedJoints & (ngc::JointMask { 1 } << joint.id)) != 0;
        });
        ImGui::Text("WCS: %s    Tool: T%d", dro.workCoordinateSystem.data(), dro.tool);
        ImGui::Text("Tool offset XYZ: % .4f  % .4f  % .4f",
                    dro.activeToolOffset.x, dro.activeToolOffset.y, dro.activeToolOffset.z);
        ImGui::Text("Tool offset ABC: % .4f  % .4f  % .4f",
                    dro.activeToolOffset.a, dro.activeToolOffset.b, dro.activeToolOffset.c);
        if (dro.spindleRunning) {
            ImGui::Text("Spindle: %s  %.3f", ngc::name(dro.spindleDirection).data(), dro.spindleSpeed);
        } else {
            ImGui::TextUnformatted("Spindle: Stopped");
        }
        if (simulation.supplyHeld) {
            if (simulation.trajectoryPlanning.windows.operatorHold) {
                ImGui::TextWrapped("Waiting for planned motion. Feed Hold requires Resume.");
            } else {
                ImGui::TextWrapped("Waiting for planned motion. Motion can restart automatically under Run.");
            }
        }
        ImGui::Text("Owner: %s    Homed: %zu/%zu joints",
                    ngc::gui::machineActivityName(dro.motionOwner).data(),
                    static_cast<std::size_t>(homed), m_joints.size());
        ImGui::Separator();

        ImGui::TextUnformatted("Jog");
        ImGui::Separator();
        const char *modes[] = { "Axes", "Coupled joints", "Individual joints" };
        ImGui::SetNextItemWidth(-FLT_MIN);
        if(ImGui::Combo("##jog_target_mode", &m_jogTargetMode, modes, 3)) {
            m_individualJogEnabled = false;
        }
        if(ImGui::RadioButton("Continuous", m_continuousJog)) m_continuousJog = true;
        ImGui::SameLine();
        if(ImGui::RadioButton("Incremental", !m_continuousJog)) m_continuousJog = false;

        auto speed = static_cast<float>(m_jogSpeedPercent);
        if(ImGui::SliderFloat("Speed", &speed, 1.0f, 100.0f, "%.0f%%")) m_jogSpeedPercent = speed;
        const std::array inchSteps { 0.001, 0.01, 0.1, 1.0 };
        const std::array millimetreSteps { 0.01, 0.1, 1.0, 10.0 };
        const auto &steps = m_machineUnit == ngc::Machine::Unit::Inch ? inchSteps : millimetreSteps;
        if(!m_continuousJog) {
            const auto preview = std::format("{:.3f}", steps[static_cast<std::size_t>(m_jogStepIndex)]);
            if(ImGui::BeginCombo("Step", preview.c_str())) {
                for(int index = 0; index < static_cast<int>(steps.size()); ++index) {
                    if(ImGui::Selectable(std::format("{:.3f}", steps[index]).c_str(), index == m_jogStepIndex))
                        m_jogStepIndex = index;
                }
                ImGui::EndCombo();
            }
        }

        if(m_jogTargetMode == 2) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.65f, 0.2f, 1.0f));
            ImGui::Checkbox("Enable individual joints", &m_individualJogEnabled);
            ImGui::PopStyleColor();
            ImGui::TextWrapped("Independent movement can rack a multi-motor gantry.");
        }
        ImGui::Separator();

        const auto controls =
            ngc::gui::machineSessionControls(simulation, m_simulation.homingAvailable());
        const auto otherMotion = !controls.canJog && !simulation.jogging;
        bool heldThisFrame = false;
        const auto continuousJogLeaseSeconds =
            m_pendantConfiguration.velocity.leaseDuration > 0.0
                ? m_pendantConfiguration.velocity.leaseDuration : 0.020;
        const auto leaseTicks = static_cast<std::uint32_t>(std::max(
            1.0, std::ceil(continuousJogLeaseSeconds
                           / m_simulationTiming.servoPeriod)
                * static_cast<double>(m_simulationTickMultiplier)));
        const auto submitDirection = [&](const std::string &label, const ngc::JogTarget target,
                                         const ngc::JogMotionLimits limits,
                                         const ngc::JogMotionLimits stopLimits,
                                         const ngc::JogTravelRange travel, const double direction,
                                         const bool enabled) {
            ImGui::BeginDisabled(!enabled || otherMotion || (simulation.jogging && !m_uiContinuousJog));
            const auto clicked = ImGui::Button(label.c_str(), { 54.0f, 0.0f });
            const auto held = ImGui::IsItemActive();
            const auto activated = ImGui::IsItemActivated();
            ImGui::EndDisabled();
            if (!enabled) {
                unavailableTooltip(true, "The selected axis or joint is not enabled for jogging.");
            } else if (otherMotion) {
                unavailableTooltip(true, ngc::gui::unavailableMotionReason(simulation));
            } else {
                unavailableTooltip(simulation.jogging && !m_uiContinuousJog,
                                   "Another jog request currently owns motion.");
            }
            if(m_continuousJog && held) {
                heldThisFrame = true;
                if(!m_uiContinuousJog && activated) {
                    const auto jog = m_nextJogId++;
                    const ngc::StartContinuousJogRequest request {
                        .id = m_nextJogRequest++, .jog = jog, .target = target,
                        .signedVelocity = direction * limits.velocity * m_jogSpeedPercent / 100.0,
                        .limits = limits, .stopLimits = stopLimits,
                        .travel = travel, .leaseTicks = leaseTicks,
                    };
                    const auto result = m_simulation.startJog(
                        m_controlAuthority, ngc::ControlRequest { request });
                    if(result) {
                        m_uiContinuousJog = jog;
                        m_lastJogRenewal = m_time;
                        m_errorMessage.clear();
                    } else {
                        reportRejectedSessionAction("Continuous jog", result);
                    }
                } else if(m_time - m_lastJogRenewal >= 0.005) {
                    if(m_simulation.renewJog(
                            m_controlAuthority, m_nextJogRequest++, *m_uiContinuousJog)) {
                        m_lastJogRenewal = m_time;
                    } else {
                        m_errorMessage =
                            "Continuous jog renewal was rejected because the request could not be queued.";
                    }
                }
            } else if(!m_continuousJog && clicked && enabled && !otherMotion && !simulation.jogging) {
                const ngc::StartIncrementalJogRequest request {
                    .id = m_nextJogRequest++, .jog = m_nextJogId++, .target = target,
                    .distance = direction * steps[static_cast<std::size_t>(m_jogStepIndex)],
                    .velocity = limits.velocity * m_jogSpeedPercent / 100.0,
                    .limits = limits, .stopLimits = stopLimits, .travel = travel,
                };
                const auto result = m_simulation.startJog(
                    m_controlAuthority, ngc::ControlRequest { request });
                if (!result) {
                    reportRejectedSessionAction("Incremental jog", result);
                } else {
                    m_errorMessage.clear();
                }
            }
        };

        if(m_jogTargetMode < 2) {
            for(const auto &axis : m_axes) {
                ngc::JointMask joints = 0;
                ngc::JogMotionLimits jointGroupLimits {
                    std::numeric_limits<double>::infinity(),
                    std::numeric_limits<double>::infinity(),
                    std::numeric_limits<double>::infinity(),
                };
                for(const auto id : axis.joints) {
                    joints |= ngc::JointMask { 1 } << id;
                    if (m_jogTargetMode == 1) {
                        const auto found = std::ranges::find(
                            m_joints, id, &ngc::JointConfiguration::id);
                        if (found != m_joints.end()) {
                            jointGroupLimits.velocity = std::min(
                                jointGroupLimits.velocity, found->maxVelocity);
                            jointGroupLimits.acceleration = std::min(
                                jointGroupLimits.acceleration,
                                found->maxAcceleration);
                            jointGroupLimits.jerk = std::min(
                                jointGroupLimits.jerk, found->maxJerk);
                        }
                    }
                }
                const auto homed = (simulation.homedJoints & joints) == joints;
                const auto enabled = m_jogTargetMode == 1 || homed;
                ImGui::Text("%s  % .4f%s", axisLabel(axis.axis), ngc::machineAxisPositionComponent(simulation.machinePosition, axis.axis),
                            homed ? "" : "  unhomed");
                ImGui::SameLine(std::max(100.0f, ImGui::GetWindowWidth() - 130.0f));
                const ngc::JogTarget target = m_jogTargetMode == 0
                    ? ngc::JogTarget { ngc::JogTargetType::Axis, jogAxis(axis.axis), 0 }
                    : ngc::JogTarget { ngc::JogTargetType::JointGroup, jogAxis(axis.axis), joints };
                const ngc::JogMotionLimits stopLimits = m_jogTargetMode == 0
                    ? ngc::JogMotionLimits {
                        axis.maxVelocity, axis.maxAcceleration, axis.maxJerk,
                    }
                    : jointGroupLimits;
                const ngc::JogMotionLimits limits {
                    stopLimits.velocity,
                    std::min(stopLimits.acceleration, m_joggingConfiguration.acceleration),
                    std::min(stopLimits.jerk, m_joggingConfiguration.jerk),
                };
                const ngc::JogTravelRange travel { axis.minimum, axis.maximum, homed };
                submitDirection(std::format("-##{}", axisLabel(axis.axis)), target, limits, stopLimits,
                                travel, -1.0, enabled);
                ImGui::SameLine();
                submitDirection(std::format("+##{}", axisLabel(axis.axis)), target, limits, stopLimits,
                                travel, 1.0, enabled);
            }
        } else {
            for(const auto &joint : m_joints) {
                const auto mask = static_cast<ngc::JointMask>(ngc::JointMask { 1 } << joint.id);
                const auto homed = (simulation.homedJoints & mask) != 0;
                ImGui::Text("%s  % .4f%s", joint.name.c_str(), simulation.joints.position[joint.id],
                            homed ? "" : "  unhomed");
                ImGui::SameLine(std::max(100.0f, ImGui::GetWindowWidth() - 130.0f));
                const ngc::JogTarget target { ngc::JogTargetType::Joint, jogAxis(joint.axis), mask };
                const auto velocity = std::max(1e-6, joint.maxVelocity * 0.25);
                const ngc::JogMotionLimits stopLimits {
                    velocity, joint.maxAcceleration, joint.maxJerk };
                const ngc::JogMotionLimits limits {
                    velocity,
                    std::min(joint.maxAcceleration, m_joggingConfiguration.acceleration),
                    std::min(joint.maxJerk, m_joggingConfiguration.jerk),
                };
                const auto range = ngc::jointCoordinateRange(joint);
                const ngc::JogTravelRange travel {
                    range.minimum, range.maximum, homed };
                submitDirection(std::format("-##joint{}", joint.id), target, limits, stopLimits, travel, -1.0,
                                m_individualJogEnabled);
                ImGui::SameLine();
                submitDirection(std::format("+##joint{}", joint.id), target, limits, stopLimits, travel, 1.0,
                                m_individualJogEnabled);
            }
        }

        if(m_uiContinuousJog && (!heldThisFrame || !m_continuousJog || !m_showJogPane)) {
            requestContinuousJogStop("Continuous jog stop", simulation);
        }

        ImGui::Separator();
        if(simulation.lastJogStopReason) {
            const auto reason = [&] {
                switch(*simulation.lastJogStopReason) {
                    case ngc::JogStopReason::TargetReached: return "target reached";
                    case ngc::JogStopReason::RequestedStop: return "released";
                    case ngc::JogStopReason::LeaseExpired: return "lease expired";
                    case ngc::JogStopReason::LimitReached: return "limit reached";
                    case ngc::JogStopReason::Disabled: return "disabled";
                    case ngc::JogStopReason::Aborted: return "aborted";
                    case ngc::JogStopReason::Fault: return "fault";
                    case ngc::JogStopReason::Superseded: return "superseded";
                }
                return "unknown";
            }();
            ImGui::TextDisabled("Last stop: %s", reason);
        }
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.65f, 0.08f, 0.08f, 1.0f));
        if(ImGui::Button("STOP MOTION", { -FLT_MIN, 0.0f })) {
            if(m_uiContinuousJog) {
                requestContinuousJogStop("Stop motion", simulation);
            } else {
                const auto result = m_simulation.stop(m_controlAuthority);
                if (!result) {
                    reportRejectedSessionAction("Stop motion", result);
                } else {
                    m_errorMessage.clear();
                }
            }
        }
        ImGui::PopStyleColor();
        ImGui::End();
    }

    static void renderMessage(const std::string_view source,
                              const ngc::InterpreterStatusMessage &message) {
        ImGui::TextDisabled("[%s]", std::string(source).c_str());
        ImGui::SameLine();
        switch (message.kind) {
            case ngc::InterpreterStatusKind::Error:
                ImGui::TextColored(ImVec4_Redish, "ERROR: %s", message.text.c_str());
                break;
            case ngc::InterpreterStatusKind::Alert:
                ImGui::TextColored(
                    ImVec4(1.0f, 0.75f, 0.2f, 1.0f),
                    "ALERT: %s", message.text.c_str());
                break;
            case ngc::InterpreterStatusKind::Print:
                ImGui::TextColored(ImVec4_Blueish, "PRINT: %s", message.text.c_str());
                break;
        }
    }

    void renderStatusBar(const ImGuiViewport &viewport, const ngc::SimulationSnapshot &simulation) {
        const auto y = viewport.Pos.y + viewport.Size.y - m_statusBarHeight;
        ImGui::SetNextWindowPos({ viewport.Pos.x, y });
        ImGui::SetNextWindowSize({ viewport.Size.x, m_statusBarHeight });
        constexpr auto flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize
            | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse
            | ImGuiWindowFlags_NoSavedSettings;
        ImGui::Begin("##status_bar", nullptr, flags);

        const auto faulted = simulation.powerState == ngc::MachinePowerState::Faulted
            || simulation.powerState == ngc::MachinePowerState::Unavailable
            || simulation.machineActivity == ngc::MachineActivity::Faulted
            || simulation.machineActivity == ngc::MachineActivity::Unavailable
            || simulation.status == ngc::SimulationStatus::Error;
        const auto summary = std::format("SIMULATION | {} | {} | {}",
            ngc::gui::powerStateName(simulation.powerState),
            ngc::gui::machineActivityName(simulation.machineActivity),
            ngc::gui::programOperationName(simulation.programOperation));
        if (faulted) {
            ImGui::TextColored(ImVec4_Redish, "%s", summary.c_str());
        } else {
            ImGui::TextUnformatted(summary.c_str());
        }

        const auto modalText = ngc::gui::machineModalText(simulation);
        if (!modalText.empty()) {
            ImGui::SameLine();
            ImGui::TextDisabled("| %s", modalText.c_str());
        }
        if (!simulation.statusMessages.empty()) {
            ImGui::SameLine();
            ImGui::TextDisabled("| Latest: %s", simulation.statusMessages.back().text.c_str());
        }

        const auto parserErrors = m_worker.parserErrors();
        const auto previewMessages = m_worker.statusMessages();
        ImGui::SeparatorText("Messages");
        const auto copyMessages = ImGui::Button("Copy Messages");
        if (copyMessages) {
            ImGui::LogToClipboard();
        }
        if (ImGui::BeginChild(
                "##message_console", { 0.0f, 0.0f }, ImGuiChildFlags_Borders,
                ImGuiWindowFlags_AlwaysVerticalScrollbar)) {
            const auto wasAtBottom =
                ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 1.0f;

            if (!m_errorMessage.empty()) {
                ImGui::TextColored(ImVec4_Redish, "[Operator] ERROR: %s", m_errorMessage.c_str());
            }
            if (!simulation.error.empty()) {
                ImGui::TextColored(
                    ImVec4_Redish, "[Simulation] MOTION ERROR: %s", simulation.error.c_str());
            }
            if (const auto &timing = simulation.realtimeTiming;
                timing && timing->ioFaultCode != 0) {
                ImGui::TextColored(
                    ImVec4_Redish,
                    "[Machine] I/O FAULT %u: joint %u | following error %+.6f "
                    "steps | target %.9f | actual %.9f | DPLL phase %.3f us",
                    timing->ioFaultCode,
                    timing->ioFaultJoint,
                    timing->ioFaultFollowingErrorSteps,
                    timing->ioFaultTargetPosition,
                    timing->ioFaultActualPosition,
                    static_cast<double>(
                        timing->ioFaultDpllPhaseErrorNanoseconds) * 1.0e-3);
            }
            for (const auto &error : parserErrors) {
                ImGui::TextColored(
                    ImVec4_Redish, "[Preview] ERROR: %s", error.text().c_str());
            }
            for (const auto &message : previewMessages) {
                renderMessage("Preview", message);
            }
            for (const auto &message : simulation.statusMessages) {
                renderMessage("Simulation", message);
            }

            if (m_errorMessage.empty() && simulation.error.empty()
                && (!simulation.realtimeTiming
                    || simulation.realtimeTiming->ioFaultCode == 0)
                && parserErrors.empty() && previewMessages.empty()
                && simulation.statusMessages.empty()) {
                ImGui::TextDisabled("No messages.");
            }
            if (wasAtBottom) {
                ImGui::SetScrollHereY(1.0f);
            }
        }
        ImGui::EndChild();
        if (copyMessages) {
            ImGui::LogFinish();
        }
        ImGui::End();
    }

    void renderSimulationDiagnostics(const ngc::SimulationSnapshot &simulation) {
        ImGui::SetNextWindowSize({ 760.0f, 620.0f }, ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSizeConstraints({ 480.0f, 320.0f }, { FLT_MAX, FLT_MAX });

        if (ImGui::Begin("Execution Diagnostics", &m_enableSimulationDiagnostics)) {
            if (ImGui::CollapsingHeader(
                    "Visualization", ImGuiTreeNodeFlags_DefaultOpen)) {
                ImGui::Checkbox(
                    "Cluster geometric jerk comb", &m_showClusterGeometricJerkComb);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(
                        "Log-scaled |q'''| teeth on short-entity cluster splines.\n"
                        "65 arc-length samples per planner piece. Red means the geometric\n"
                        "jerk speed cap is below programmed feed; green means it is not.");
                }
                ImGui::Checkbox("Executed jerk comb", &m_showExecutedJerkComb);
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip(
                        "One tooth every 10 executed servo periods at the tool tip.\n"
                        "Green is executed path jerk; red is unused capacity.");
                }
            }

            if (ImGui::CollapsingHeader(
                    "Scheduler and servo", ImGuiTreeNodeFlags_DefaultOpen)) {
                if (const auto &timing = simulation.realtimeTiming) {
                    ImGui::Text(
                        "RT ticks: %llu-%llu | Samples: %llu",
                        static_cast<unsigned long long>(timing->firstTick),
                        static_cast<unsigned long long>(timing->lastTick),
                        static_cast<unsigned long long>(timing->sampleCount));
                    ImGui::Text(
                        "Maximum wake: %.1f us | Maximum tick: %.1f us | "
                        "Minimum slack: %.1f us",
                        static_cast<double>(
                            timing->maximumWakeLatenessNanoseconds) * 1.0e-3,
                        static_cast<double>(
                            timing->maximumExecutionNanoseconds) * 1.0e-3,
                        static_cast<double>(
                            timing->minimumDeadlineSlackNanoseconds) * 1.0e-3);
                    ImGui::Text(
                        "Missed deadlines: %llu | Skipped periods: %llu | "
                        "Maximum consecutive: %llu",
                        static_cast<unsigned long long>(
                            timing->missedDeadlines),
                        static_cast<unsigned long long>(
                            timing->skippedPeriods),
                        static_cast<unsigned long long>(
                            timing->maximumConsecutiveMisses));
                    ImGui::Text(
                        "Diagnostic publication backpressure: %llu",
                        static_cast<unsigned long long>(
                            timing->failedPublications));
                    if (timing->ioFaultCode != 0) {
                        ImGui::TextColored(
                            ImVec4_Redish,
                            "I/O fault %u: joint %u | following error %+.6f "
                            "steps | target %.9f | actual %.9f | "
                            "DPLL phase %.3f us",
                            timing->ioFaultCode,
                            timing->ioFaultJoint,
                            timing->ioFaultFollowingErrorSteps,
                            timing->ioFaultTargetPosition,
                            timing->ioFaultActualPosition,
                            static_cast<double>(
                                timing->ioFaultDpllPhaseErrorNanoseconds)
                                * 1.0e-3);
                    }
                    ImGui::Separator();
                }
                if (const auto &diagnostics = simulation.simulationDiagnostics) {
                    const auto elapsed = std::max(diagnostics->programElapsedSeconds, 0.0);
                    const auto totalWholeSeconds = static_cast<std::uint64_t>(elapsed);
                    const auto hours = totalWholeSeconds / 3600;
                    const auto minutes = totalWholeSeconds / 60 % 60;
                    const auto seconds =
                        elapsed - static_cast<double>(hours * 3600 + minutes * 60);
                    ImGui::Text(
                        "Program elapsed: %.3f s (%02llu:%02llu:%06.3f)",
                        elapsed, static_cast<unsigned long long>(hours),
                        static_cast<unsigned long long>(minutes), seconds);
                    ImGui::Text(
                        "Servo: %.3f ms | Scheduler: %.3f ms (%u ticks) | Playback: x%u",
                        diagnostics->servoPeriodSeconds * 1000.0,
                        diagnostics->schedulerPeriodSeconds * 1000.0,
                        diagnostics->servoTicksPerSchedulerPeriod,
                        diagnostics->tickMultiplier);
                    ImGui::Text(
                        "Servo ticks: %llu | Missed deadlines: %llu",
                        static_cast<unsigned long long>(diagnostics->servoTicks),
                        static_cast<unsigned long long>(diagnostics->deadlineMisses));
                    ImGui::Text(
                        "Last wake lateness: %.1f us | Maximum: %.1f us | "
                        "Maximum tick: %.1f us",
                        diagnostics->lastWakeLatenessSeconds * 1.0e6,
                        diagnostics->maximumWakeLatenessSeconds * 1.0e6,
                        diagnostics->maximumTickExecutionSeconds * 1.0e6);
                    ImGui::Text(
                        "Executed path jerk: %.6g", diagnostics->executedPathJerk);
                } else if (!simulation.realtimeTiming) {
                    ImGui::TextDisabled(
                        "Scheduler diagnostics are unavailable for this backend.");
                }
            }

            if (ImGui::CollapsingHeader(
                    "Geometry stream", ImGuiTreeNodeFlags_DefaultOpen)) {
                const auto &geometry = simulation.geometryStream;
                ImGui::Text(
                    "Messages: %llu | Slices: %llu | Standalone commands: %llu | "
                    "Continuous ends: %llu",
                    static_cast<unsigned long long>(geometry.messagesPublished),
                    static_cast<unsigned long long>(geometry.slicesPublished),
                    static_cast<unsigned long long>(geometry.standaloneCommandsPublished),
                    static_cast<unsigned long long>(geometry.continuousEndsPublished));
                ImGui::Text(
                    "Prepared: %.3f s path in %.3f s | Queue high-water: %zu | "
                    "Maximum pieces: %zu",
                    geometry.preparedSeconds, geometry.preparationSeconds,
                    geometry.forwardQueueHighWater, geometry.maximumPreparedPieces);
                ImGui::Text(
                    "Maximum nominal slice: %.3f s | Retained-source high-water: %zu",
                    geometry.maximumSliceNominalDuration,
                    geometry.retainedSourceHighWater);
                if (!geometry.lastFailure.empty()) {
                    ImGui::TextColored(
                        ImVec4_Redish, "Last failure: %s", geometry.lastFailure.c_str());
                }
            }

            if (ImGui::CollapsingHeader(
                    "Trajectory planning", ImGuiTreeNodeFlags_DefaultOpen)) {
                const auto &planning = simulation.trajectoryPlanning;
                if (!simulation.trajectoryPlanningActivity.empty()) {
                    ImGui::Text(
                        "Current activity (%.3f s): %s",
                        simulation.trajectoryPlanningActivitySeconds,
                        simulation.trajectoryPlanningActivity.c_str());
                }
                if (!simulation.trajectoryDriverActivity.empty()) {
                    ImGui::Text(
                        "Driver: %s", simulation.trajectoryDriverActivity.c_str());
                }
                if (!simulation.trajectoryContinuousPlanSummary.empty()) {
                    ImGui::TextWrapped(
                        "Continuous plan: %s",
                        simulation.trajectoryContinuousPlanSummary.c_str());
                }
                if (!simulation.trajectoryContinuousCorrectionHistory.empty()) {
                    ImGui::TextWrapped(
                        "Correction history: %s",
                        simulation.trajectoryContinuousCorrectionHistory.c_str());
                }
                const auto &windows = planning.windows;
                if (windows.epoch) {
                    ImGui::TextUnformatted(std::format("Window {} | Candidate {} | Live tickets {}",
                        windows.selected, windows.candidate, windows.liveTickets).c_str());
                    ImGui::TextUnformatted(std::format("Solves {} ({:.4f} s) | Obsolete {} | Capacity retries {}",
                        windows.solves, windows.solveSeconds, windows.obsoleteCandidates, windows.capacityRetries).c_str());
                    ImGui::TextUnformatted(std::format("Continuations {} | Alternatives {} | Supply rests {} | Restarts {}",
                        windows.successors, windows.alternatives, windows.supplyRests, windows.restartActivations).c_str());
                    ImGui::TextUnformatted(std::format("Completed chunks {} | Normal {:.4f} s | Alternative {:.4f} s | Markers {}",
                        windows.completedChunks, windows.normalSeconds, windows.alternativeSeconds, windows.markers).c_str());
                    ImGui::TextUnformatted(std::format("Peak prepared history {} bytes | {} timing pieces | {} commands",
                        windows.peakBytes, windows.peakTimingPieces, windows.peakCommands).c_str());
                    ImGui::Separator();
                    ImGui::TextUnformatted("Legacy item planning");
                }
                ImGui::Text(
                    "Commands: %llu | Chunks: %llu | Planned duration: %.6f s",
                    static_cast<unsigned long long>(planning.commandsPlanned),
                    static_cast<unsigned long long>(planning.planChunks),
                    planning.plannedDuration);
                ImGui::Text(
                    "Continuous inputs: %llu | Exact stops: %llu | Windows: %llu | "
                    "Commands blended: %llu",
                    static_cast<unsigned long long>(planning.continuousModeInputs),
                    static_cast<unsigned long long>(planning.continuousExactStops),
                    static_cast<unsigned long long>(planning.blendedWindows),
                    static_cast<unsigned long long>(planning.blendedCommands));
                ImGui::Text(
                    "Planning time last/max/total: %.6f / %.6f / %.6f s",
                    planning.lastPlanningSeconds, planning.maximumPlanningSeconds,
                    planning.totalPlanningSeconds);
                ImGui::Text(
                    "Maximum window commands: %zu | Normal spans: %u | Stop spans: %u",
                    planning.maximumWindowCommands, planning.maximumNormalSpans,
                    planning.maximumStopSpans);
                ImGui::Text(
                    "Rolling candidates: %llu | Suffix failures: %llu | "
                    "Prefix failures: %llu | Search: %.6f s",
                    static_cast<unsigned long long>(planning.rollingBoundaryCandidates),
                    static_cast<unsigned long long>(planning.rollingSuffixProbeFailures),
                    static_cast<unsigned long long>(planning.rollingPrefixProbeFailures),
                    planning.rollingSearchSeconds);
            }

            if (ImGui::CollapsingHeader(
                    "Backend execution", ImGuiTreeNodeFlags_DefaultOpen)) {
                const auto backendState = [](const ngc::BackendState state) {
                    switch (state) {
                        case ngc::BackendState::Disabled: return "Disabled";
                        case ngc::BackendState::Held: return "Held";
                        case ngc::BackendState::Running: return "Running";
                        case ngc::BackendState::Holding: return "Holding";
                        case ngc::BackendState::Faulted: return "Faulted";
                    }
                    return "Unknown";
                };
                ImGui::Text(
                    "State: %s | Epoch: %llu | Chunk: %llu | Span: %llu | "
                    "Progress: %.6f",
                    backendState(simulation.trajectoryBackendState),
                    static_cast<unsigned long long>(simulation.trajectoryBackendEpoch),
                    static_cast<unsigned long long>(simulation.trajectoryBackendChunk),
                    static_cast<unsigned long long>(
                        simulation.trajectoryBackendSpan),
                    simulation.trajectoryBackendSpanProgress);
                ImGui::Text(
                    "Velocity: %.6g | Acceleration: %.6g | Rate: %.6f | "
                    "Rate acceleration: %.6g",
                    simulation.trajectoryBackendVelocity,
                    simulation.trajectoryBackendAcceleration,
                    simulation.trajectoryBackendExecutionRate,
                    simulation.trajectoryBackendExecutionRateAcceleration);
                const auto &windows = simulation.trajectoryPlanning.windows;
                if (windows.sampledChunk && windows.sampledChunk == simulation.trajectoryBackendChunk
                        && windows.epoch == simulation.trajectoryBackendEpoch) {
                    ImGui::Text("Remaining normal %.6f s | Alternative %.6f s | Ready successor %.6f s | Fault tail %.6f s",
                        windows.remainingNormal, windows.remainingAlternative, windows.readySuccessor, windows.independentTail);
                } else if (!windows.chain) {
                    ImGui::Text(
                        "Normal motion: %.6f s committed (%.6f active + %.6f queued, "
                        "%u items) | Stop branch: %.6f s",
                        simulation.trajectoryBackendCommittedNormalSeconds,
                        simulation.trajectoryBackendActiveNormalRemainingSeconds,
                        simulation.trajectoryBackendQueuedNormalSeconds,
                        simulation.trajectoryBackendQueuedExecutionItems,
                        simulation.trajectoryBackendStopBranchSeconds);
                }
                ImGui::Text(
                    "Last branch: %llu | Fault code: %u",
                    static_cast<unsigned long long>(
                        simulation.trajectoryBackendLastBranch),
                    simulation.trajectoryBackendFaultCode);
                if (!simulation.trajectoryBackendSpanDetail.empty()) {
                    ImGui::TextWrapped(
                        "Active execution span: %s",
                        simulation.trajectoryBackendSpanDetail.c_str());
                }
            }
        }

        ImGui::End();
    }

    void renderOperatorAlert(const ngc::SimulationSnapshot &simulation) {
        if (!simulation.operatorAlert) {
            return;
        }

        const auto &viewport = *ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(
            viewport.GetCenter(), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
        ImGui::SetNextWindowSizeConstraints(
            ImVec2(360.0f, 0.0f), ImVec2(640.0f, FLT_MAX));
        ImGui::Begin(
            "Operator Alert", nullptr,
            ImGuiWindowFlags_AlwaysAutoResize
                | ImGuiWindowFlags_NoCollapse
                | ImGuiWindowFlags_NoSavedSettings);
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 560.0f);
        ImGui::TextUnformatted(simulation.operatorAlert->c_str());
        ImGui::PopTextWrapPos();
        ImGui::Separator();
        if (simulation.status == ngc::SimulationStatus::Paused) {
            ImGui::TextUnformatted("Press Resume to continue or Stop to abort.");
        } else {
            ImGui::TextUnformatted("Waiting for the program pause boundary.");
        }
        ImGui::End();
    }

    void renderSplitters(const ImGuiViewport &viewport, const float contentBottom) {
        auto *drawList = ImGui::GetForegroundDrawList();
        const auto splitterColor = IM_COL32(95, 105, 115, 255);
        drawList->AddRectFilled({ viewport.Pos.x + m_programPaneWidth - 2.0f, viewport.Pos.y + m_toolbarHeight },
                                { viewport.Pos.x + m_programPaneWidth + 2.0f, contentBottom }, splitterColor);
        ImGui::SetNextWindowPos({ viewport.Pos.x + m_programPaneWidth - 4.0f, viewport.Pos.y + m_toolbarHeight });
        ImGui::SetNextWindowSize({ 8.0f, contentBottom - viewport.Pos.y - m_toolbarHeight });
        ImGui::Begin("##program_splitter", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground
            | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
        ImGui::InvisibleButton("##drag_program", { -FLT_MIN, -FLT_MIN });
        if(ImGui::IsItemActive()) {
            m_programPaneWidth = std::clamp(m_programPaneWidth + ImGui::GetIO().MouseDelta.x, 260.0f,
                                            viewport.Size.x - (m_showJogPane ? m_jogPaneWidth : 0.0f) - 240.0f);
        }
        ImGui::End();

        drawList->AddRectFilled({ viewport.Pos.x, contentBottom - 2.0f },
                                { viewport.Pos.x + viewport.Size.x, contentBottom + 2.0f }, splitterColor);
        ImGui::SetNextWindowPos({ viewport.Pos.x, contentBottom - 4.0f });
        ImGui::SetNextWindowSize({ viewport.Size.x, 8.0f });
        ImGui::Begin("##status_splitter", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground
            | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
        ImGui::InvisibleButton("##drag_status", { -FLT_MIN, -FLT_MIN });
        if(ImGui::IsItemActive()) {
            m_statusBarHeight = std::clamp(m_statusBarHeight - ImGui::GetIO().MouseDelta.y, 80.0f,
                                           viewport.Size.y - m_toolbarHeight - 120.0f);
        }
        ImGui::End();
    }

    void render() {
        if(m_previewAfterCompile && !m_worker.busy()) {
            if(m_worker.compiled()) m_worker.execute();
            m_previewAfterCompile = false;
        }

        const auto managerState = m_simulation.state();
        m_controlAuthority = managerState.authority;
        auto simulation = m_simulation.snapshot();
        processPendant(simulation);
        simulation = m_simulation.snapshot();
        const auto sessions = m_simulation.snapshots();
        const auto [simulationTools, toolTableRevision] =
            m_simulation.toolTableSnapshot();
        if ((managerState.authority.target != m_toolTableRevisionTarget
             || toolTableRevision != m_simulationToolTableRevision)
           && m_worker.setToolTable(simulationTools)) {
            m_tools = simulationTools;
            m_simulationToolTableRevision = toolTableRevision;
            m_toolTableRevisionTarget = managerState.authority.target;
            if (m_enableToolWindow) {
                initToolTableStrings();
            }
        }
        const auto &viewport = *ImGui::GetMainViewport();
        m_toolbarHeight = ImGui::GetFrameHeight() * 3.0f + ImGui::GetStyle().ItemSpacing.y * 2.0f
            + ImGui::GetStyle().WindowPadding.y * 2.0f;
        const auto contentBottom = viewport.Pos.y + viewport.Size.y - m_statusBarHeight;
        m_viewportRect = {
            viewport.Pos.x + m_programPaneWidth,
            viewport.Pos.y + m_toolbarHeight,
            viewport.Pos.x + viewport.Size.x - (m_showJogPane ? m_jogPaneWidth : 0.0f),
            contentBottom,
        };

        renderToolbar(viewport, simulation, managerState, sessions);
        renderProgramPane(viewport, simulation, contentBottom);
        if(m_showJogPane) renderJogPane(viewport, simulation, contentBottom);
        else if(m_uiContinuousJog) {
            requestContinuousJogStop("Continuous jog stop", simulation);
        }
        renderStatusBar(viewport, simulation);
        renderSplitters(viewport, contentBottom);
        renderOperatorAlert(simulation);

        if(m_enableOpenDialog) renderOpenDialog();
        if(m_enableMemoryWindow) renderMemoryWindow();
        if(m_enableToolWindow) renderToolWindow(simulation);
        if (m_enableSimulationDiagnostics) {
            renderSimulationDiagnostics(simulation);
        }
        publishOperatorError();
    }

    void processPendant(const ngc::SimulationSnapshot &simulation) {
        if(!m_pendantManager) return;
        const auto machineAxis = [](const ngc::pendant::Axis axis) {
            switch(axis) {
                case ngc::pendant::Axis::X: return ngc::Machine::Axis::X;
                case ngc::pendant::Axis::Y: return ngc::Machine::Axis::Y;
                case ngc::pendant::Axis::Z: return ngc::Machine::Axis::Z;
                case ngc::pendant::Axis::A: return ngc::Machine::Axis::A;
                case ngc::pendant::Axis::B: return ngc::Machine::Axis::B;
                case ngc::pendant::Axis::C: return ngc::Machine::Axis::C;
            }
            return ngc::Machine::Axis::X;
        };
        ngc::pendant::vista_cnc_p2s::ManagerEvent event;
        while(m_pendantManager->tryTakeEvent(event)) {
            if(const auto *disconnected = std::get_if<ngc::pendant::vista_cnc_p2s::Disconnected>(&event))
                m_errorMessage = std::format(
                    "VistaCNC P2-S pendant disconnected: {}", disconnected->error.message);
            if(const auto *failed = std::get_if<ngc::pendant::vista_cnc_p2s::DisplayFailed>(&event))
                m_errorMessage = std::format(
                    "VistaCNC P2-S display update failed: {}", failed->error.message);
            for(const auto &intent : m_pendantProfile.consume(event)) {
                if (const auto *emergencyStop =
                        std::get_if<ngc::pendant::EmergencyStopSwitchChanged>(&intent)) {
                    m_simulation.setPendantEmergencyStop(emergencyStop->active);
                }
                m_operatorJogController.consume(intent);
                m_pendantTouchOffController.consume(intent);
            }
        }

        if(const auto action = m_operatorJogController.next(simulation)) {
            const auto accepted = std::visit([&](const auto &request) {
                using T = std::decay_t<decltype(request)>;
                if constexpr(std::same_as<T, ngc::StartIncrementalJogRequest>
                             || std::same_as<T, ngc::StartContinuousJogRequest>)
                    return static_cast<bool>(
                        m_simulation.startJog(
                            m_controlAuthority, ngc::ControlRequest { request }));
                else if constexpr(std::same_as<T, ngc::SetContinuousJogVelocityRequest>)
                    return m_simulation.setJogVelocity(m_controlAuthority, request);
                else if constexpr(std::same_as<T, ngc::RenewJogLeaseRequest>)
                    return m_simulation.renewJog(
                        m_controlAuthority, request.id, request.jog);
                else
                    return m_simulation.stopJog(
                        m_controlAuthority, request.id, request.jog);
            }, *action);
            m_operatorJogController.submitted(*action, accepted);
        }
        if(auto error = m_operatorJogController.takeError())
            m_errorMessage = std::format("VistaCNC P2-S pendant: {}", *error);
        if(auto error = m_pendantTouchOffController.takeError())
            m_errorMessage = std::format("VistaCNC P2-S pendant: {}", *error);
        if(const auto commit = m_pendantTouchOffController.takeCommit()) {
            if(auto applied = m_simulation.setActiveWorkCoordinate(
                    m_controlAuthority, machineAxis(commit->axis), commit->workPosition); !applied)
                m_errorMessage = std::format(
                    "VistaCNC P2-S touch-off was not applied: {}", applied.error());
        }

        const auto device = m_pendantManager->snapshot();
        const auto selectedAxis = m_pendantProfile.snapshot().selectedAxis;
        if(device.connected && selectedAxis) {
            const auto selectedMachineAxis = machineAxis(*selectedAxis);
            const auto workOffset = simulation.activePresentation.workCoordinateSystem
                ? simulation.activePresentation.workCoordinateSystem->offset
                : ngc::position_t {};
            const auto workPosition = simulation.machinePosition
                - workOffset - simulation.activePresentation.activeToolOffset;
            const auto workCoordinateSystem =
                simulation.activePresentation.workCoordinateSystem
                ? std::string_view(
                    simulation.activePresentation.workCoordinateSystem->name)
                : std::string_view("G54");
            const auto position = ngc::machineAxisPositionComponent(workPosition, selectedMachineAxis);
            const auto &touchOff = m_pendantTouchOffController.snapshot();
            const auto display = m_pendantProfile.snapshot().mode == ngc::pendant::Mode::Zero
                    && touchOff.axis == selectedAxis
                ? ngc::pendant::vista_cnc_p2s::formatZeroDisplay(
                    workCoordinateSystem, *selectedAxis, position, touchOff.workPosition)
                : ngc::pendant::vista_cnc_p2s::formatPositionDisplay(
                    workCoordinateSystem, *selectedAxis, position);
            if(auto queued = m_pendantManager->setDisplay(display); !queued)
                m_errorMessage = std::format(
                    "VistaCNC P2-S display update failed: {}", queued.error().message);
        }
    }

    void renderToolWindow(const ngc::SimulationSnapshot &simulation) {
        ImGui::SetNextWindowSize({ 950.0f, 360.0f }, ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSizeConstraints({ 500.0f, 220.0f }, { FLT_MAX, FLT_MAX });

        if (ImGui::Begin("Machine Tool Table", &m_enableToolWindow)) {
            const auto target = activeTargetName();
            const auto store = activeToolTableStore();
            ImGui::Text("Owner: %s", target.data());
            ImGui::SameLine();
            ImGui::TextDisabled(
                "| Store: %s", store.string().c_str());
            const auto sessionMutable = m_simulation.controllerDataMutable();
            const auto storeReady = activeToolTableStoreReady();
            const auto canEdit = storeReady && sessionMutable;
            if (!canEdit) {
                const auto reason = !storeReady
                    ? std::string_view(
                        "The selected tool-table store is unavailable; edits are disabled "
                        "to preserve it.")
                    : ngc::gui::controllerDataUnavailableReason(simulation);
                ImGui::TextDisabled("Editing disabled: %s", std::string(reason).c_str());
            }
            ImGui::BeginDisabled(!canEdit);
            ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, { 0, 0 });
            const auto tableHeight = -ImGui::GetFrameHeightWithSpacing();

            if(ImGui::BeginTable("##tool_table", 9,
                                 ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                                 ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_Resizable |
                                 ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY,
                                 { 0.0f, tableHeight })) {
                ImGui::TableSetupColumn("Tool Number");
                ImGui::TableSetupColumn("X");
                ImGui::TableSetupColumn("Y");
                ImGui::TableSetupColumn("Z");
                ImGui::TableSetupColumn("A");
                ImGui::TableSetupColumn("B");
                ImGui::TableSetupColumn("C");
                ImGui::TableSetupColumn("Diameter");
                ImGui::TableSetupColumn("Comment");
                ImGui::TableHeadersRow();

                for(std::size_t row = 0; row < m_toolStrings.size(); row++) {
                    auto &tool = m_toolStrings[row];
                    ImGui::PushID(static_cast<int>(row));
                    ImGui::TableNextRow();

                    ImGui::TableSetColumnIndex(0);
                    ImGui::SetNextItemWidth(-FLT_MIN);
                    ImGui::InputText("##number", &tool.number);

                    ImGui::TableSetColumnIndex(1);
                    ImGui::SetNextItemWidth(-FLT_MIN);
                    ImGui::InputText("##x", &tool.x);

                    ImGui::TableSetColumnIndex(2);
                    ImGui::SetNextItemWidth(-FLT_MIN);
                    ImGui::InputText("##y", &tool.y);

                    ImGui::TableSetColumnIndex(3);
                    ImGui::SetNextItemWidth(-FLT_MIN);
                    ImGui::InputText("##z", &tool.z);

                    ImGui::TableSetColumnIndex(4);
                    ImGui::SetNextItemWidth(-FLT_MIN);
                    ImGui::InputText("##a", &tool.a);

                    ImGui::TableSetColumnIndex(5);
                    ImGui::SetNextItemWidth(-FLT_MIN);
                    ImGui::InputText("##b", &tool.b);

                    ImGui::TableSetColumnIndex(6);
                    ImGui::SetNextItemWidth(-FLT_MIN);
                    ImGui::InputText("##c", &tool.c);

                    ImGui::TableSetColumnIndex(7);
                    ImGui::SetNextItemWidth(-FLT_MIN);
                    ImGui::InputText("##diameter", &tool.diameter);

                    ImGui::TableSetColumnIndex(8);
                    ImGui::SetNextItemWidth(-FLT_MIN);
                    ImGui::InputText("##comment", &tool.comment);
                    ImGui::PopID();
                }

                ImGui::EndTable();
            }

            ImGui::PopStyleVar();

            if(ImGui::Button("Reload")) {
                reloadToolTable();
            }

            ImGui::SameLine();

            if(ImGui::Button("Save")) {
                saveToolTableStrings();
            }

            ImGui::SameLine();

            if(ImGui::Button("New")) {
                int nextToolNumber = 1;

                for(const auto &tool : m_toolStrings) {
                    if(const auto number = ngc::fromChars(tool.number)) {
                        nextToolNumber = std::max(nextToolNumber, static_cast<int>(*number) + 1);
                    }
                }

                m_toolStrings.emplace_back(tool_table_strings_t {
                    .number = ngc::toChars(nextToolNumber),
                    .x = "0",
                    .y = "0",
                    .z = "0",
                    .a = "0",
                    .b = "0",
                    .c = "0",
                    .diameter = "0",
                    .comment = {},
                });
            }
            ImGui::EndDisabled();
        }

        ImGui::End();
    }

    void renderMemoryWindow() {
        if (ImGui::Begin("Machine Parameters", &m_enableMemoryWindow)) {
            const auto target = activeTargetName();
            const auto store = activeParameterStore();
            ImGui::Text("Owner: %s", target.data());
            ImGui::SameLine();
            ImGui::TextDisabled(
                "| Store: %s", store.string().c_str());
            if (!activeParameterStoreReady()) {
                ImGui::TextDisabled(
                    "Store unavailable: the existing file will not be overwritten.");
            }
            const auto parameters = m_simulation.parameterSnapshot();
            if(ImGui::BeginTable("", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
                ImGui::TableSetupColumn("Address");
                ImGui::TableSetupColumn("Internal Name");
                ImGui::TableSetupColumn("Name");
                ImGui::TableSetupColumn("Value");
                ImGui::TableHeadersRow();

                uint32_t address = 0;

                for(const auto &[var, name, addr, _flags, _value] : ngc::gVars) {
                    if(addr != 0) {
                        address = addr;
                    }

                    ImGui::TableNextRow();

                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(std::format("{}", address).c_str());

                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(std::format("{}", ngc::name(var)).c_str());

                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextUnformatted(std::format("{}", name).c_str());

                    ImGui::TableSetColumnIndex(3);
                    const auto value = parameters.at(var);
                    ImGui::TextUnformatted(std::format("{}", value).c_str());

                    address++;
                }
            }

            ImGui::EndTable();
        }

        ImGui::End();
    }

    void renderOpenDialog() {
        ImGui::OpenPopup("Open File");

        if(ImGui::BeginPopupModal("Open File", &m_enableOpenDialog)) {
            ImGui::Text("path: %s", m_path.string().c_str());
            ImGui::Separator();

            if(ImGui::Selectable("..")) {
                m_path = (m_path / "..").lexically_normal();
            }

            std::error_code directoryError;
            std::filesystem::directory_iterator iterator(m_path, directoryError);
            for(; !directoryError && iterator != std::filesystem::directory_iterator(); iterator.increment(directoryError)) {
                const auto &entry = *iterator;
                if(ImGui::Selectable(std::format("{}", entry.path().filename().string()).c_str())) {
                    std::error_code typeError;
                    if(entry.is_directory(typeError)) {
                        m_path = entry.path().lexically_normal();
                        break;
                    }

                    if(!typeError && entry.is_regular_file(typeError)) {
                        auto result = ngc::readFile(entry.path().string());

                        if(!result) {
                            m_errorMessage = result.error().what();
                            break;
                        }

                        auto autoload = readAutoloadSources();
                        if(!autoload) {
                            m_errorMessage = autoload.error();
                            break;
                        }

                        m_autoloadSource = std::move(*autoload);
                        auto programs = m_autoloadSource;
                        programs.emplace_back(*result, entry.path().string());
                        m_programSource = std::move(programs);
                        rebuildMainProgramLines();
                        m_enableOpenDialog = false;
                        m_programPaneMode = ProgramPaneMode::Edit;
                        m_programDirty = false;
                        m_errorMessage.clear();
                    }

                    if(typeError) {
                        m_errorMessage = std::format("failed to inspect '{}': {}", entry.path().string(), typeError.message());
                        break;
                    }
                }
            }

            if(directoryError) {
                m_errorMessage = std::format("failed to read '{}': {}", m_path.string(), directoryError.message());
            }

            ImGui::EndPopup();
        }
    }
};

Application::Application(GLFWwindow *window, const ngc::MachineConfiguration &configuration,
                         const ngc::spline_detail::SplineFitSolver splineFitSolver,
                         const ngc::ContinuousBoundaryAccelerationMode boundaryAccelerationMode)
    : m_impl(std::make_unique<ApplicationImpl>(window, configuration, splineFitSolver,
          boundaryAccelerationMode)) {}
Application::~Application() = default;

void Application::init() { m_impl->init(); }
void Application::preRender() { m_impl->preRender(); }
void Application::setLastFrameRenderSeconds(const double seconds) {
    m_impl->setLastFrameRenderSeconds(seconds);
}
void Application::addScroll(const double delta) { m_impl->addScroll(delta); }
void Application::terminate() { m_impl->terminate(); }
void Application::render() { m_impl->render(); }
void Application::render3D() { m_impl->render3D(); }
