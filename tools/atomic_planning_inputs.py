"""Prepare isolated Phase 1 inputs. Run from the repository root."""
from pathlib import Path
import argparse
import hashlib
import math
import re
import shutil

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("directory", type=Path, nargs="?", default=Path("build/atomic/runs"))
out = parser.parse_args().directory
out.mkdir(parents=True, exist_ok=False)
for name in ("machine.toml", "tool_table.txt"):
    shutil.copyfile(name, out / name)
shutil.copytree("autoload", out / "autoload")

for name, before in (("adaptive", "N8265"), ("adaptive_pockets", "N25880")):
    program = Path(name + ".ngc").read_text()
    if program.count(before + " ") != 1 or program.count("N15 G20\n") != 1:
        raise ValueError(f"Unexpected fixture layout in {name}")
    if name == "adaptive":
        program = program.replace("N15 G20\n", "N15 G20\nG10 L2 P1 Z-5\n")
    (out / (name + ".nc")).write_text(program.replace(before + " ", "G49\n" + before + " "))

for name in ("linear", "gentle"):
    with (out / (name + ".nc")).open("w") as stream:
        print("G20 G64 P0.00001\nF180", file=stream)
        for i in range(1, 2101):
            t = i / 10000
            point = f"X{t:.5f}" if name == "linear" else f"X{math.sin(t):.12f} Y{1-math.cos(t):.12f}"
            print("G1", point, file=stream)
        print("M30", file=stream)


def translate(match):
    axis, number = match.groups()
    return f"{axis}{float(number) + (75 if axis == 'Y' else -10):.4f}"


with Path("Rosette-1200k.nc").open() as source, (out / "full.nc").open("w") as full:
    digest = hashlib.sha256(Path(source.name).read_bytes()).hexdigest()
    header = [next(source) for _ in range(6)]
    if digest == "d78be3345fc64e5572c47eda929904b012bbbe26e3ea59b459b45920e0f54464":
        header.insert(2, "G64 P0.127\n")
    elif digest == "21e55b3ee439459f80e2834cb13ffbe434a8718ba054d8ca53f5bf4d30995f38":
        header.append(next(source))
    else:
        raise ValueError("Unexpected Rosette SHA-256: " + digest)
    assert header[2].strip() == "G64 P0.127" and header[-1].strip() == "F3600"
    prefix = []
    for line in header:
        prefix.append(re.sub(r"([YZ])([-\d.]+)", translate, line))
    full.writelines(prefix)
    for i, line in enumerate(source, 1):
        line = re.sub(r"([YZ])([-\d.]+)", translate, line)
        full.write(line)
        if i <= 100000:
            prefix.append(line)
        if i in (30000, 100000):
            program = "".join(prefix) + "G0 Z-5\nM30\n"
            if i == 30000:
                for feed in ("3600", "1828.8"):
                    (out / (feed + ".nc")).write_text(program.replace("F3600", "F" + feed))
            else:
                (out / "100k.nc").write_text(program)
