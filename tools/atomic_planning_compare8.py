"""Check a complete Phase 8 oracle matrix against both frozen Phase 7.9 references."""
import argparse
import csv
import math
from pathlib import Path
import re
import sys


def check(condition, detail):
    if not condition:
        raise ValueError(detail)


def matrix(path, count):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    by_key = {(r["fixture"], r["rate"], r["mode"]): r for r in rows}
    check(len(rows) == len(by_key) == count, f"{path} incomplete or duplicate trials")
    return by_key


def compare(path):
    base = matrix(Path("docs/atomic_planning_79_coverage.csv"), 48)
    new = matrix(path, 32)
    check(set(new) == {(f, t, "sync" if m == "shared" else m)
                      for f, t, m in base if m != "legacy"}, "unexpected trial set")
    for (fixture, rate, mode), row in new.items():
        for prior in ("legacy", "shared" if mode == "sync" else "worker"):
            key = fixture, rate, prior
            old = base[key]
            check(row.keys() == old.keys(), (path, key, "schema"))
            fields = "exit status error oracle expected hits through closures blocks order resumes velocity acceleration queued tickets"
            for field in fields.split():
                check(row[field] == old[field], (path, key, field, old[field], row[field]))
            if prior != "legacy":
                check(row["fence"] == old["fence"] == "0", (path, key, "fence"))
            for axis in "xyzabc":
                check(math.isclose(float(old[axis]), float(row[axis]), abs_tol=1e-8, rel_tol=0),
                      (path, key, axis, old[axis], row[axis]))
        check(row["entered"] == row["completed"], row)
        check(int(row["admissions"]) == int(row["activations"]) + int(row["revocations"]), row)
        check(int(row["restarts"]) <= int(row["rests"]) == int(row["alternatives"]), row)
    print(path, len(new), {k: sum(int(r[k]) for r in new.values())
                           for k in "hits closures resumes rests restarts obsolete".split()}, file=sys.stderr)


def normalized(path):
    data = path.read_text()
    data = re.sub(r"^Test project [^\n]+/build/release(?:79|8)-\w+$", "Test project", data, flags=re.M)
    return re.sub(r" +[0-9]+\.[0-9]+ sec(?=\n|$)", " TIME sec", data)


def controls(log):
    with Path("docs/atomic_planning_validation_reductions.csv").open() as stream:
        hashes = {r["case"]: r["sha256"] for r in csv.DictReader(stream)}
    rows = []
    for line in log.read_text().splitlines():
        if line.startswith(("offset ", "original ")):
            name, digest, code, _ = line.split(maxsplit=3)
            check(digest == hashes[name], (name, digest))
            rows.append(dict(case=name, sha256=digest, exit=code))
        elif line.startswith("METRIC "):
            fields, sep, error = line.partition(" error=")
            rows[-1].update(pair.split("=", 1) for pair in fields.split()[1:])
            if sep:
                rows[-1]["error"] = error
    check([r["case"] for r in rows] == ["offset", "original"], "missing control")
    for r in rows:
        check(r["exit"] == "1" and r["status"] == "Error" and r["oracle"] == "false"
              and "axis Z range" in r["error"] and "outside [-8.5, 0.001]" in r["error"]
              and r["tickets"] == r["queued"] == r["velocity"] == r["acceleration"] == "0"
              and r["fence"] == "2", r)
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("matrix", nargs="+", type=Path)
    parser.add_argument("--controls", type=Path, help="emit the checked negative trial CSV on stdout")
    parser.add_argument("--release", type=Path, help="compare the three CTest logs with /tmp/ngc79-*")
    args = parser.parse_args()
    for source in args.matrix:
        compare(source)
    if args.release:
        for name in ("focus", "release1", "release2"):
            check(normalized(args.release / (name + ".log")) == normalized(Path(f"/tmp/ngc79-{name}.log")),
                  f"{name} log differs from reference")
    if args.controls:
        controls(args.controls)
