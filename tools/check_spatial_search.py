"""Compare whole-chain Spatial phase exports and replay changed motion."""
import argparse
import csv
from pathlib import Path
import re

import numpy as np

from spatial_dp import A, J, attach, curve, state, valid


def read(prefix):
    with open(f"{prefix}_pieces.csv", newline="", errors="replace") as file:
        pieces = list(csv.DictReader(file))
    attach(pieces, f"{prefix}_phases.csv")
    if not pieces:
        raise ValueError("expected whole-chain motion")
    return pieces


def compare(original, trial, geometry, axis_speed, axes, samples=8193):
    """The reference supplies dense geometry, independent of the new timing."""
    if len(original) != len(trial) or len(geometry) != len(original):
        raise ValueError("different timing grids")
    changed, failed = [], []
    keys = ("plan", "timing_piece", "prepared_piece", "prepared_kind", "knot_interval",
            "length", "curve_from", "curve_to", "programmed_velocity_limit", "static_velocity_limit")
    for i, (base, p) in enumerate(zip(original, trial)):
        if any(base[key] != p[key] for key in keys):
            raise ValueError(f"different geometry or feed at piece {i}")
        if i and trial[i-1]["plan"] == p["plan"]:
            if not np.allclose(state(trial[i-1], "exit"), state(p, "entry"), atol=1e-8, rtol=0.):
                raise ValueError(f"discontinuous handoff at piece {i}")
        elif state(base, "entry") != state(p, "entry"):
            raise ValueError(f"changed initial state at piece {i}")
        if i+1 == len(trial) or trial[i+1]["plan"] != p["plan"]:
            if state(base, "exit") != state(p, "exit"):
                raise ValueError(f"changed final state at piece {i}")
        if (np.array_equal(base["phases"], p["phases"]) and
                all(state(base, end) == state(p, end) for end in ("entry", "exit"))):
            continue
        changed.append(i)
        q = dict(p, stations=geometry[i, :, :2], third=geometry[i, :, 2],
                 axis_speed=axis_speed, geometric_cap=True)
        if not valid(q, curve(q), axes, state(q, "entry"), state(q, "exit"), q["phases"], samples):
            failed.append(i)
    return changed, failed


def limits(prefix):
    data = Path(f"{prefix}.log").read_bytes()
    text = data.decode("utf-16" if data.startswith(b"\xff\xfe") else "utf-8-sig", errors="replace")
    scalar = re.findall(r"^scalar_limits (\S+) (\S+)", text, re.M)
    axes = np.array(re.findall(r"^axis_limits (\S+) (\S+)", text, re.M), dtype=float)
    speed = np.array(re.findall(r"^axis_velocity (\S+)", text, re.M), dtype=float)
    if (len(scalar) != 1 or tuple(map(float, scalar[0])) != (A, J)
            or axes.shape != (6, 2) or speed.shape != (6,)
            or not re.search(r"^final status=Completed ", text, re.M)):
        raise ValueError("expected a completed diagnostic with A=10, J=500 and six axis limits")
    return speed, axes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path, help="reference time-law export prefix")
    parser.add_argument("candidate", type=Path, help="candidate time-law export prefix")
    args = parser.parse_args()
    original, trial = read(args.reference), read(args.candidate)
    speed, axes = limits(args.reference)
    trial_speed, trial_axes = limits(args.candidate)
    if not np.array_equal(speed, trial_speed) or not np.array_equal(axes, trial_axes):
        parser.error("the axis limits differ")
    geometry = np.loadtxt(f"{args.reference}_geometry.txt").reshape(len(original), -1, 3, 6)
    if geometry.shape[1] < 129:
        parser.error("export the reference with at least 128 geometry divisions")
    other = np.loadtxt(f"{args.candidate}_geometry.txt").reshape(len(trial), -1, 3, 6)
    stride, remainder = divmod(geometry.shape[1]-1, other.shape[1]-1)
    if remainder or not np.allclose(geometry[:, ::stride], other, rtol=1e-10, atol=1e-10):
        parser.error("use the same geometry and a candidate grid that divides the reference grid")
    changed, failed = compare(original, trial, geometry, speed, axes)
    print(f"Whole-chain G64 seconds: {sum(float(p['duration']) for p in original):.9f}"
          f" -> {sum(float(p['duration']) for p in trial):.9f}")
    print(f"{len(changed)} changed pieces, {len(failed)} failed replay")
    if failed:
        raise SystemExit(f"Failed piece indices: {failed}")


if __name__ == "__main__":
    main()
