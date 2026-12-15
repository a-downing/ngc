"""Create a disposable, instrumented Simulation source tree under build/atomic."""
from pathlib import Path
import shutil
import subprocess

root = Path.cwd()
dest = Path("build/atomic/source")
dest.mkdir(parents=True, exist_ok=False)
for name in ("src", "tools", "tests"):
    shutil.copytree(name, dest / name)

# Keep the original dependency checkouts and use separate binary directories.
cmake = Path("CMakeLists.txt").read_text()
cmake = cmake.replace("set(IMGUI_DIR imgui)", f'set(IMGUI_DIR "{root.as_posix()}/imgui")')
for name in ("glfw", "tomlplusplus", "path_tempo"):
    cmake = cmake.replace(f"add_subdirectory({name}", f'add_subdirectory("{root.as_posix()}/{name}" {name}')
(dest / "CMakeLists.txt").write_text(cmake)
subprocess.run(["git", "apply", f"--directory={dest.as_posix()}", "tools/atomic_planning_trace.patch"], check=True)
