"""Prepare private validation fixtures, run Simulation, or collect per-trial results."""
import argparse
import csv
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--root", required=True, type=Path)
parser.add_argument("action", choices=["prepare", "run", "collect", "controls"])
parser.add_argument("--fixtures", nargs="+", default=["1001", "section", "1002_3d", "adaptive", "adaptive_pockets", "linear", "gentle", "3600", "100k"])
parser.add_argument("--rates", nargs="+", default=["50"])
parser.add_argument("--modes", nargs="+", choices=["sync", "worker"], default=["sync", "worker"])
args = parser.parse_args()
root = args.root.resolve()
fixtures = root / "fixtures"

if args.action == "prepare":
    subprocess.run([sys.executable, "tools/atomic_planning_inputs.py", fixtures], check=True)

    for name, end in [("1001", "1270"), ("1002_3d", "88265")]:
        source = Path(name + ".ngc").read_bytes()
        first = b"N15 G20"
        last = f"N{end} G53 G0 Z0.".encode()
        if source.count(first) != 1 or source.count(last) != 1:
            raise ValueError(name)
        data = source.replace(first, first + b"\nG10 L2 P1 Z-5").replace(last, b"G49\n" + last)
        (fixtures / (name + ".nc")).write_bytes(data)
    (fixtures / "section.nc").write_bytes(data[:data.index(b"N55 ")] + data[data.index(b"N77140 "):])
    for path in sorted(fixtures.rglob("*")):
        if path.is_file():
            print(hashlib.sha256(path.read_bytes()).hexdigest(), path.relative_to(fixtures), sep="  ")

if args.action == "controls":
    with Path("docs/atomic_planning_validation_reductions.csv").open() as stream:
        hashes = {r["case"]: r["sha256"] for r in csv.DictReader(stream)}
    for name in ("offset", "original"):
        trial = root / name
        trial.mkdir()
        data = Path("1001.ngc").read_bytes()
        if name == "offset":
            data = data.replace(b"N15 G20", b"N15 G20\nG10 L2 P1 Z-5")
        digest = hashlib.sha256(data).hexdigest()
        if digest != hashes[name]:
            raise ValueError(name)
        (trial / "test.nc").write_bytes(data)
        shutil.copytree(fixtures / "autoload", trial / "autoload")
        for file in ("machine.toml", "tool_table.txt"):
            shutil.copyfile(fixtures / file, trial / file)
        result = subprocess.run([root / "probe", "test.nc", "50", "sync"], cwd=trial,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60, text=True)
        (trial / "log").write_text(result.stdout)
        print(name, digest, result.returncode, result.stdout)

if args.action == "run":
    for rate in args.rates:
        for name in args.fixtures:
            for mode in args.modes:
                trial = root / f"{name}-{mode}-{rate}"
                trial.mkdir()
                shutil.copytree(fixtures / "autoload", trial / "autoload")
                for file in ["machine.toml", "tool_table.txt", name + ".nc"]:
                    shutil.copyfile(fixtures / file, trial / file)
                with (trial / "log").open("w") as log:
                    result = subprocess.run([root / "probe", name + ".nc", rate, mode], cwd=trial,
                                            stdout=log, stderr=subprocess.STDOUT, timeout=1550)
                (trial / "exit").write_text(str(result.returncode))
                print(trial.name, result.returncode, flush=True)

if args.action == "collect":
    rows = []
    for log in sorted(root.glob("*-*-*/log")):
        row = dict(fixture=log.parent.name.rsplit("-", 2)[0])
        for line in log.read_text().splitlines():
            if line.startswith("METRIC "):
                fields, sep, error = line.partition(" error=")
                row.update(field.split("=", 1) for field in fields.split()[1:])
                if sep:
                    row["error"] = error
        code = log.with_name("exit")
        row["exit"] = code.read_text().strip() if code.exists() else "unknown"
        if "status" not in row:
            raise ValueError(log)
        rows.append(row)
    if not rows:
        raise ValueError("no trials")
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    references = {}
    for row in rows:
        if row["exit"] != "0" or row["status"] != "Completed" or row.get("oracle") == "false":
            raise ValueError(row)
        if "oracle" in row and (row["oracle"] != "true" or row["expected"] != row["hits"]
                                or row["through"] != row["hits"] or row["closures"] != row["blocks"]):
            raise ValueError(row)
        if (row["alternatives"] != row["rests"] or int(row["restarts"]) > int(row["rests"])
                or row["admissions"] != str(int(row["activations"]) + int(row["revocations"]))
                or row["entered"] != row["completed"] or row["tickets"] != "0" or row["fence"] != "0"):
            raise ValueError(row)
        key = row["fixture"]
        expected_resumes = int(key in ("1001", "1002_3d", "section", "adaptive", "adaptive_pockets"))
        if int(row["resumes"]) != expected_resumes:
            raise ValueError(row)
        reference = references.setdefault(key, row)
        if any(abs(float(row[axis]) - float(reference[axis])) > 1e-8 for axis in "xyzabc"):
            raise ValueError(row)
        if "oracle" in row and any(row[field] != reference[field] for field in ("order", "blocks", "hits")):
            raise ValueError(row)
