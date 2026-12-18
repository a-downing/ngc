"""Replay one section decision with no scheduler race in a private tree."""
from pathlib import Path
import sys

out = Path(sys.argv[1])
tests = Path("src/PlanningWindowPoolTests.cpp").read_text()
headers = tests[:tests.index("    void physicalIdentifiers")]
stationary = tests[tests.index("    bool stationary("):tests.index("    bool stationaryAtOrigin")]
body = tests[tests.index("    std::vector<std::uint64_t> camRecovery"):tests.index("    void sessionRecovery")]
body = body.replace("const bool refill =", """const bool afterRestart = stats.restartActivations && stats.activations == stats.commits
                && stats.activations <= 18 + stats.terminalRests && stats.terminalRests == 11;
            const bool refill = afterRestart ||""").replace("afterRestart || stats.chain", "afterRestart || (stats.chain").replace("&& !delay;", "&& !delay);")
body = body.replace("check(observed == starve", "check(stats.supplyRests == unsigned(starve) && observed == starve")
body = body.replace("stats.activations <= 15 +", "stats.activations <= (starve ? 15 : 17) +")
main = """
}

int main(int argc, char **argv) {
    try {
        const auto order = camRecovery(argc > 1);
        for (const auto id : order) {
            std::cout << id << '\\n';
        }
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
""".replace("char **argv", "char **")
(out / "cam.cpp").write_text(headers + stationary + body + main)
source = Path("src/WindowPlanningCoordinator.cpp").read_text()
key = "auto result = m_planner.planPreparedCandidate(m_ended, m_retryTarget, upper);"
assert source.count(key) == 1
source = source.replace(key, """std::println(stderr, "scope={} ended={} pieces={}", int(m_solveTarget.scope), m_ended, m_planner.m_windowTimingPieces);
        """ + key)
(out / "coord.cpp").write_text("#include <print>\n" + source)
accounting = out / "rejection.cpp"
key = "if (id <= m_lastActivation) {"
trace = """if (id >= 2148 && id <= 2150) {
                const auto &source = stop ? stop->geometry.commands[input].presentation : plan.inputs[input].presentation;
                std::println(stderr, "logical={} window={} chunk={} marker={} index={} previous={} text={}", id,
                    event.window, chunk.id, marker.id, m_marker, m_lastActivation,
                    source.activeBlocks.empty() ? "" : source.activeBlocks.back().text);
            }
            """
assert accounting.read_text().count(key) == 1
accounting.write_text(accounting.read_text().replace(key, trace + key))
