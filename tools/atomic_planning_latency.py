"""Run paired trials from a disposable Phase 7.3 tree and retain per-process traces."""
from pathlib import Path
import argparse
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("out", type=Path)
parser.add_argument("--repeat", type=int, default=3)
args = parser.parse_args()
root = Path("build/latency").resolve()
args.out.mkdir(parents=True)
cases = [
    ("linear", 1, "stationary"), ("linear", 1, "moving"), ("linear", 1, "outside"),
    ("linear", 1, "busy"), ("gentle", 1, "ended"), ("3600", 1, "moving"),
    ("linear", 50, "moving"), ("gentle", 50, "ended"), ("adaptive", 50, "stationary"),
    ("3600", 50, "moving")
]
matrix = [(name, mode, rate, target) for name, rate, target in cases for mode in ("legacy", "shared")]
matrix += [("linear", "shared", rate, target) for rate, target in
           [(1, "obsolete"), (1, "alternative"), (1, "recovery"), (50, "supply"), (50, "recovery")]]
matrix += [("linear", "peer", 1, target) for target in ("outside", "moving", "supply")]
matrix += [("linear", "shared", 1, "single"), ("adaptive", "legacy", 50, "initial"), ("adaptive", "shared", 50, "initial")]
matrix += [("3600", mode, 1, "relief") for mode in ("legacy", "shared")]
for trial in range(args.repeat):
    for name, mode, rate, target in matrix:
        for action in ("hold", "stop"):
            case = f"{name}-{mode}-{rate}-{target}-{action}-{trial}"
            with (args.out / case).open("w") as stream:
                try:
                    result = subprocess.run([root / "bin/ngc_simulation_diagnostic", name + ".nc", mode, str(rate), action, target],
                                            cwd=root / "runs", stdout=stream, stderr=subprocess.STDOUT, timeout=16)
                    if result.returncode:
                        print("exit", result.returncode, file=stream)
                except subprocess.TimeoutExpired:
                    print("timeout", file=stream)
            print(case, (args.out / case).read_text().splitlines()[-1], flush=True)
