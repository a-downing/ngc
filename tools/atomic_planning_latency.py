"""Run paired trials from a disposable latency tree and retain per-process traces."""
from pathlib import Path
import argparse
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("out", type=Path)
parser.add_argument("--repeat", type=int, default=3)
parser.add_argument("--worker", action="store_true", help="run matched Phase 7.4 matrix")
parser.add_argument("--targeted", action="store_true", help="single-tick, accelerated Rosette and cancellation follow-up")
args = parser.parse_args()
root = Path("build/latency74" if args.worker or args.targeted else "build/latency").resolve()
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
if args.worker:
    matrix = [(name, mode, rate, target) for name, mode, rate, target in matrix
              if target not in ("single", "stationary", "initial") or (name, target) in (("linear", "stationary"), ("adaptive", "initial"))]
    matrix += [("linear", "shared", rate, "complete") for rate in (1, 50)]
    matrix += [(name, "peerworker" if mode == "peer" else "worker", rate, target)
               for name, mode, rate, target in matrix if mode != "legacy"]

if args.targeted:
    matrix = [(name, mode, rate, target) for mode in ("shared", "worker") for name, rate, target in (
        ("linear", 1, "single"), ("3600", 50, "relief"), ("gentle", 1, "late"),
        ("linear", 1, "moving"), ("linear", 1, "recovery"), ("linear", 50, "recovery"))]

for trial in range(args.repeat):
    for name, mode, rate, target in matrix:
        for action in (("none",) if target == "complete" else ("hold", "stop")):
            case = f"{name}-{mode}-{rate}-{target}-{action}-{trial + (100 if args.targeted else 0)}"
            with (args.out / case).open("w") as stream:
                try:
                    result = subprocess.run([root / "bin/ngc_simulation_diagnostic", name + ".nc", mode, str(rate), action, target],
                                            cwd=root / "runs", stdout=stream, stderr=subprocess.STDOUT, timeout=16)
                    if result.returncode:
                        print("exit", result.returncode, file=stream)
                except subprocess.TimeoutExpired:
                    print("timeout", file=stream)
            print(case, (args.out / case).read_text().splitlines()[-1], flush=True)
