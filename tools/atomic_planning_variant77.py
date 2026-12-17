"""Independent disposable variants of the supply trace."""
from pathlib import Path
import subprocess
import sys

root = Path(sys.argv[1])
assert root.resolve().is_relative_to(Path('build').resolve()) and root.name == 'source'


def change(file, *pairs):
    path = root / 'src' / file
    data = path.read_text()
    for old, new in pairs:
        assert data.count(old) == 1, old
        data = data.replace(old, new)
    path.write_text(data)


if sys.argv[2] == 'input':
    patch = Path('tools/atomic_planning_input_wake.patch').read_text()
    patch = patch.replace('             auto value = std::make_unique<PreparedStreamMessage>(std::move(message));\n', '')
    patch = patch.replace('@@ -106,6 +137,9 @@', '@@ -107,3 +138,6 @@')
    patch = patch.replace('             ++m_diagnostics.messagesPublished;\n             m_diagnostics.forwardQueueHighWater = std::max(m_diagnostics.forwardQueueHighWater,\n                 m_forward.size());', '             latency::mark("produced", m_epoch, sequence, m_forward.size());')
    for options in [['--check'], []]:
        subprocess.run(['git', 'apply', *options, '--directory=' + str(root)], input=patch, text=True, check=True)
    change('include/machine/GeometryStreamProducer.h',
           ('const auto sequence = m_sequence - 1;', '''const bool lifecycle = std::holds_alternative<PreparedBlockLifecycleMessage>(message);
            const auto sequence = m_sequence - 1;'''),
           ('if (m_refill) {', '''if (m_refill && (!lifecycle || m_forward.size() >= m_forward.capacity() / 2)) {'''))
elif sys.argv[2] == 'proof':
    # Keep the compiler and planner calls on their original implementation.
    change('PlanningWindowPool.cpp',
           ('using Pool = PlanningWindowPool;', '''using Pool = PlanningWindowPool;
    extern thread_local bool residentProof;'''),
           ('if (auto status = verifyExecutable', '''struct Scope {
            Scope() { residentProof = true; }
            ~Scope() { residentProof = false; }
        } scope;
        if (auto status = verifyExecutable'''))
    source = (root / 'src/TrajectoryCompiler.cpp').read_text()
    original = source[source.index('        double maximumAbsolutePolynomial('):source.index('        std::array<double, 5> componentCoefficients(')]
    trial = original.replace('const std::vector<double> &values', 'std::initializer_list<double> values')
    trial = trial.replace('std::vector<double> stationary) {', '''std::initializer_list<double> stationary) {
                if (!residentProof) {
                    return originalMaximum(values, stationary);
                }
''')
    trial = trial.replace('for (const auto root :', '''if (std::ranges::all_of(stationary, [](double c) { return c == 0; })) {
                    return result;
                }
                for (const auto root :''').replace('std::move(stationary)', 'std::vector<double>(stationary)')
    change('TrajectoryCompiler.cpp', ('namespace ngc {', '''namespace ngc {
    thread_local bool residentProof{};'''),
           (original, original.replace('maximumAbsolutePolynomial', 'originalMaximum') + trial))
else:
    raise ValueError(sys.argv[2])
