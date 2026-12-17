"""Instrument only a fresh private copy of the current NRT sources."""
from pathlib import Path
import argparse
import shutil

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--root", type=Path, required=True)
root = parser.parse_args().root.resolve()
dest = root / "source"
dest.mkdir(parents=True)
for directory in ("src", "tools", "tests"):
    shutil.copytree(directory, dest / directory)
shutil.copyfile("1002_3d.ngc", dest / "1002_3d.ngc")
cmake = Path("CMakeLists.txt").read_text().replace("set(IMGUI_DIR imgui)", f'set(IMGUI_DIR "{Path.cwd()}/imgui")')
for name in ("glfw", "tomlplusplus", "path_tempo"):
    cmake = cmake.replace(f"add_subdirectory({name}", f'add_subdirectory("{Path.cwd()}/{name}" {name}')
(dest / "CMakeLists.txt").write_text(cmake)
shutil.copyfile("tools/ValidationProbe.h", dest / "src/include/ValidationProbe.h")
shutil.copyfile("tools/atomic_planning_validation.cpp", dest / "tools/ngc_simulation_diagnostic.cpp")


def edit(name, *replacements):
    path = dest / name
    data = path.read_text()
    for before, after in replacements:
        if data.count(before) != 1:
            raise ValueError((name, before))
        data = data.replace(before, after)
    path.write_text('#include <ValidationProbe.h>\n' + data)


headers = "src/include/machine/"
edit(headers + "GeometryStreamProducer.h",
     ("result.id = m_nextCommand++;", "result.id = m_nextCommand++;\n            validation::source.command(result.id);"),
     ("if(lifecycle->phase == BlockLifecyclePhase::Entered)", """validation::source.lifecycle(lifecycle->block.id, lifecycle->phase == BlockLifecyclePhase::Entered);
                        if(lifecycle->phase == BlockLifecyclePhase::Entered)"""))
edit(headers + "PresentationTracker.h",
     ("TrajectoryCommandPresentation active{};", "TrajectoryCommandPresentation active{};\n            PreparedCommandId logical = 0;"))
edit(headers + "PreparedTrajectoryExecutionDriver.h",
     ("const auto &item = planned.items[itemIndex];", """const auto &item = planned.items[itemIndex];
                validation::published = input.commandId;"""))
edit("src/PresentationTracker.cpp",
     ("m_snapshot.completedBlocks.push_back(block);", """validation::append(validation::execution.closures, {block.id, validation::execution.through});
        m_snapshot.completedBlocks.push_back(block);"""),
     ("if (effect.entered) {", """if (effect.activated) {
            validation::execution.activate(effect.activated, *effect.presentation);
        }
        if (effect.completed) {
            validation::execution.complete(effect.completed);
        }
        if (effect.entered) {"""),
     ("presentation.active = captured;", "presentation.active = captured;\n        presentation.logical = validation::published;"),
     ("setActivePresentation(presentation.active);", """validation::execution.activate(presentation.logical, presentation.active);
        setActivePresentation(presentation.active);"""))
edit("tools/ngc_simulation_diagnostic.cpp",
     ("return finalSnapshot.status ==", "return validation::verify() && finalSnapshot.status =="))
