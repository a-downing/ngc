"""Create a disposable, instrumented Simulation source tree under build/."""
from pathlib import Path
import argparse
import shutil
import subprocess

root = Path.cwd()
parser = argparse.ArgumentParser(description=__doc__)
mode = parser.add_mutually_exclusive_group()
mode.add_argument("--latency", action="store_true", help="build the Linux Phase 7.3 control diagnostic")
mode.add_argument("--phase7", action="store_true", help="build the paired Linux Simulation diagnostic")
mode.add_argument("--trace", action="store_true", help="Phase 7 with branch and sample growth probes")
mode.add_argument("--history", action="store_true", help="Phase 7 trace with prepared history accounting")
mode.add_argument("--payload", action="store_true", help="Phase 7 trace with executable payload probes")
parser.add_argument("--private-tempo", action="store_true", help="copy the PathTempo checkout for isolated instrumentation")
parser.add_argument("--directory", help="fresh directory name under build")
args = parser.parse_args()
trace = args.trace or args.history or args.payload
phase7 = args.phase7 or trace
base = "phase7" if phase7 else "atomic"
if trace:
    base = "phase7-history" if args.history else "phase7-trace"
if args.payload:
    base = "phase7-payload"
if args.latency:
    base = "latency"
dest = Path("build") / (args.directory or base) / "source"
dest.mkdir(parents=True, exist_ok=False)
for name in ("src", "tools", "tests"):
    shutil.copytree(name, dest / name, ignore=shutil.ignore_patterns("SimulationBenchmark.h"))
shutil.copyfile("1002_3d.ngc", dest / "1002_3d.ngc")

if phase7:
    shutil.copyfile("tools/SimulationBenchmark.h", dest / "src/include/SimulationBenchmark.h")
    shutil.copyfile("tools/atomic_planning_phase7.cpp", dest / "tools/ngc_simulation_diagnostic.cpp")

if args.latency:
    shutil.copyfile("tools/LatencyProbe.h", dest / "src/include/LatencyProbe.h")
    shutil.copyfile("tools/atomic_planning_latency.cpp", dest / "tools/ngc_simulation_diagnostic.cpp")

# Keep the original dependency checkouts and use separate binary directories.
cmake = Path("CMakeLists.txt").read_text()
cmake = cmake.replace("set(IMGUI_DIR imgui)", f'set(IMGUI_DIR "{root.as_posix()}/imgui")')
for name in ("glfw", "tomlplusplus", "path_tempo"):
    if name == "path_tempo" and args.private_tempo:
        shutil.copytree(name, dest / name, ignore=shutil.ignore_patterns(".git", "build"))
        continue
    cmake = cmake.replace(f"add_subdirectory({name}", f'add_subdirectory("{root.as_posix()}/{name}" {name}')
(dest / "CMakeLists.txt").write_text(cmake)
patches = ["phase7"] if phase7 else ["trace"]
if args.latency:
    patches = ["latency"]
if trace:
    patches.append("phase7_trace")
if args.history:
    patches.append("history")
if args.payload:
    patches.append("payload")
for patch in patches:
    subprocess.run(["git", "apply", f"--directory={dest.as_posix()}",
                    f"tools/atomic_planning_{patch}.patch"], check=True)
