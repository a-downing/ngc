"""Add NRT failure details to a private copy, preserving all return paths."""
from pathlib import Path
import sys

data = Path("src/WindowExecutionAccounting.cpp").read_text()
i = data.index("bool WindowExecutionAccounting::observe(")
j = data.index("bool WindowExecutionAccounting::matchesFailedRest(", i)
body = data[i:j]
body = body.replace("return false;", "return rejected(__LINE__);")
body = body.replace("const auto found =", """const auto rejected = [&](int line) {
            std::println(stderr, "reject line={} event={} window={} selected={} index={} marker={} active={} completed={} entered={} alternative={} awaitingRest={}",
                line, event.effect.index(), event.window, m_selected, m_index, m_marker, m_lastActivation, m_completed, m_entered, m_alternative, m_awaitingRest);
            return false;
        };
        const auto found =""", 1)
body = body.replace("if (id <= m_lastActivation) {", """if (id <= m_lastActivation) {
                std::println(stderr, "activation={}", id);""")
body = body.replace("if (completed <= m_completed || completed > m_lastActivation) {", """if (completed <= m_completed || completed > m_lastActivation) {
                std::println(stderr, "coverage={}", completed);""")
Path(sys.argv[1]).write_text("#include <print>\n" + data[:i] + body + data[j:])
