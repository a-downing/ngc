"""Create a disposable, instrumented Simulation source tree under build/."""
from pathlib import Path
import argparse
import shutil
import subprocess

root = Path.cwd()
parser = argparse.ArgumentParser(description=__doc__)
mode = parser.add_mutually_exclusive_group()
mode.add_argument("--phase7", action="store_true", help="build the paired Linux Simulation diagnostic")
mode.add_argument("--trace", action="store_true", help="Phase 7 with branch and sample growth probes")
args = parser.parse_args()
phase7 = args.phase7 or args.trace
base = "phase7-trace" if args.trace else "phase7" if phase7 else "atomic"
dest = Path("build") / base / "source"
dest.mkdir(parents=True, exist_ok=False)
for name in ("src", "tools", "tests"):
    shutil.copytree(name, dest / name, ignore=shutil.ignore_patterns("SimulationBenchmark.h"))

if phase7:
    shutil.copyfile("tools/SimulationBenchmark.h", dest / "src/include/SimulationBenchmark.h")
    shutil.copyfile("tools/atomic_planning_phase7.cpp", dest / "tools/ngc_simulation_diagnostic.cpp")

# Keep the original dependency checkouts and use separate binary directories.
cmake = Path("CMakeLists.txt").read_text()
cmake = cmake.replace("set(IMGUI_DIR imgui)", f'set(IMGUI_DIR "{root.as_posix()}/imgui")')
for name in ("glfw", "tomlplusplus", "path_tempo"):
    cmake = cmake.replace(f"add_subdirectory({name}", f'add_subdirectory("{root.as_posix()}/{name}" {name}')
(dest / "CMakeLists.txt").write_text(cmake)
patches = ["phase7"] if phase7 else ["trace"]
if args.trace:
    patches.append("phase7_trace")
for patch in patches:
    subprocess.run(["git", "apply", f"--directory={dest.as_posix()}",
                    f"tools/atomic_planning_{patch}.patch"], check=True)
