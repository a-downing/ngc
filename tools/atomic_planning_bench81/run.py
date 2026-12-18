"""Run paired trials serially. Pass a fresh series name and matrix name."""
from pathlib import Path
import sys, os, shutil, subprocess, time, hashlib, json

base = Path(sys.argv[1]).resolve()
fixtures = base / "fixtures"
runs = base / sys.argv[2]
runs.mkdir()
matrix = sys.argv[3]
for line in Path("docs/atomic_planning_validation.sha256").read_text().splitlines():
    digest, name = line.split()
    with (fixtures / name).open("rb") as source:
        actual = hashlib.file_digest(source, "sha256") if matrix == "pressure" else hashlib.sha256(source.read())
    if actual.hexdigest() != digest:
        raise ValueError(name)

extra = {
    "exact": "G20 G90 G61 F120\n" + "".join(f"G1 X{i / 1000:.3f}\n" for i in range(1, 33)) + "M30\n",
    "mdi": "G20 G90 G61 M3 S500\nG1 X0.1 F60\nM5\nG64 P0.001\nG1 X0.2\nG38.3 X1.2 F60\nG61 G1 X1.3\n",
    "supply": "G20 G90 G64 P0.0001\nF60\n" + "".join(f"G1 X{i * .002:.3f}\n" for i in range(1, 1001)),
}
order = 0

def pair(name, rate=1, target="sim", action="normal", n=2):
    global order
    for rep in range(n):
        modes = ["baseline", "current"]
        if rep % 2:
            modes.reverse()
        for mode in modes:
            build = base.parent / "base" if mode == "baseline" else base
            order += 1
            trial = runs / f"{order:03}-{name}-{target}-{rate}-{action}-{rep}-{mode}"
            trial.mkdir()
            shutil.copytree(fixtures / "autoload", trial / "autoload")
            for file in ["machine.toml", "tool_table.txt"]:
                shutil.copyfile(fixtures / file, trial / file)
            program = trial / (name + ".nc")
            if name in extra:
                program.write_text(extra[name])
            else:
                shutil.copyfile(fixtures / program.name, program)
            env = os.environ.copy()
            env.pop("PEER", None)
            env["ACTION"] = action
            if target == "ipc":
                env["PEER"] = str(build / "bin/ngc_ipc_test_peer.exe")
            meta = dict(start=time.time(), load=os.getloadavg(), sha256=hashlib.sha256(program.read_bytes()).hexdigest())
            with (trial / "log").open("w") as log:
                binary = {"light": "light-probe", "reject": "reject-probe", "poll": "light-probe" if action == "fast" else "sparse-probe"}.get(matrix, "bin/ngc_simulation_diagnostic")
                cmd = [build / binary, program.name, str(rate), "worker"]
                with subprocess.Popen(cmd, cwd=trial, env=env, stdout=log, stderr=subprocess.STDOUT) as proc:
                    meta.update(pid=proc.pid, code=proc.wait(timeout=1550))
            meta.update(end=time.time(), after=os.getloadavg())
            (trial / "meta").write_text(json.dumps(meta))
            print(trial.name, meta["code"], round(meta["end"] - meta["start"], 3), flush=True)

if matrix == "smoke":
    for target in ["sim", "ipc"]:
        pair("mdi", 1, target, n=1)
        pair("supply", 1, target, "stopmove", 1)
    pair("linear", 1, "ipc", "delay", 1)
    pair("gentle", 50, "sim", "holdlate", 1)
if matrix == "performance":
    pair("linear", 50, action="warm", n=1)
    for name in ["exact", "1001", "section", "1002_3d", "adaptive", "adaptive_pockets", "linear", "gentle", "3600", "100k", "full"]:
        pair(name, 50)
    for rate in [1, 3]:
        for name in ["linear", "gentle"]:
            pair(name, rate)
if matrix == "delivery":
    for target in ["sim", "ipc"]:
        pair("exact", 1, target, "warm", 1)
        for name in ["exact", "mdi", "supply"]:
            pair(name, 1, target)
    pair("supply", 1, "ipc", "starve")
    for action in ["normal", "delay"]:
        pair("linear", 1, "ipc", action)
if matrix == "control":
    for target in ["sim", "ipc"]:
        pair("supply", 1, target, "warm", 1)
        for command in ["hold", "stop"]:
            pair("gentle", 1, target, command + "late", 3)
            pair("supply", 1, target, command + "move", 3)
    for command in ["hold", "stop"]:
        pair("linear", 50, "sim", command + "rest", 3)
if matrix == "light":
    pair("linear", 50, action="warm", n=1)
    for name in ["exact", "section", "linear", "gentle", "3600", "1002_3d"]:
        pair(name, 50)

if matrix == "pressure":
    extra["short"] = "\n".join((fixtures / "linear.nc").read_text().splitlines()[:1502]) + "\nM30\n"
    pair("supply", 1, "ipc", "warm", 1)
    for name in ["linear", "short"]:
        for action in ["normal", "delay"]:
            pair(name, 1, "ipc", action, 4)
    for target in ["sim", "ipc"]:
        pair("exact", 1, target, "rss")
        pair("supply", 1, target, "rss")

if matrix == "reject":
    pair("section", 50, action="warm", n=1)
    pair("section", 40, n=3)
    pair("section", 50, n=3)
    pair("1002_3d", 50)

if matrix == "poll":
    pair("linear", 50, action="warm", n=1)
    for action in ["fast", "sparse"]:
        pair("100k", 50, action=action)

if matrix == "refine":
    pair("linear", 50, action="warm", n=1)
    for rate in [50, 3, 1]:
        pair("gentle", rate)
    pair("section", 50)
    pair("1002_3d", 50)
    pair("supply", 1, "ipc", "warm", 1)
    for action in ["normal", "delay"]:
        pair("linear", 1, "ipc", action)
    for command in ["hold", "stop"]:
        pair("gentle", 1, "ipc", command + "late")
