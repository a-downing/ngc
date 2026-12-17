"""Interleave extra 50x trials using the three Phase 7.5 Release trees."""
import argparse
from pathlib import Path
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
for name in ("base", "poll", "wake", "output"):
    parser.add_argument(name, type=Path)
parser.add_argument("--first", type=int, default=100)
parser.add_argument("--repeat", type=int, default=8)
args = parser.parse_args()
args.output.mkdir(parents=True)
cases = [("base", "worker"), ("poll", "worker"), ("wake", "worker"), ("poll", "shared")]
for trial in range(args.repeat):
    for variant, mode in cases:
        root = getattr(args, variant).resolve()
        path = args.output / f"{variant}-linear-{mode}-50-complete-none-{trial+args.first}"
        with path.open("w") as output:
            subprocess.run([root / "bin/ngc_simulation_diagnostic", "linear.nc", mode, "50", "none", "complete"],
                           cwd=root / "runs", stdout=output, stderr=subprocess.STDOUT, check=True, timeout=16)
    cases = cases[1:] + cases[:1]
