"""Run isolated Linux Simulation pairs. See docs/atomic_planning_phase7.md."""
import argparse
import csv
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

ROOT = Path("build/phase7").resolve()
INPUTS = ROOT / "inputs"

FIXTURES = ("3600", "1828.8", "adaptive", "adaptive_pockets", "linear", "gentle", "100k", "full")


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def run(directory, fixture, rate, mode, executable):
    program = fixture + ".nc"
    limit = 20 if rate == 1 and fixture not in ("linear", "gentle") else 86400
    log = directory / f"{fixture}-{rate}-{mode}.log"
    with tempfile.TemporaryDirectory(dir=directory) as scratch, log.open("x") as output:
        for name in ("machine.toml", "tool_table.txt", program):
            shutil.copyfile(INPUTS / name, Path(scratch) / name)
        shutil.copytree(INPUTS / "autoload", Path(scratch) / "autoload")
        cmd = [executable, program, str(limit), str(rate), mode]
        # Combining buffered stdout with stderr can splice trace records into METRIC lines.
        with tempfile.TemporaryFile(dir=scratch, mode="w+") as trace, subprocess.Popen(
                cmd, cwd=scratch, stdout=output, stderr=trace) as child:
            deadline = time.monotonic() + 3600
            while True:
                pid, status, usage = os.wait4(child.pid, os.WNOHANG)
                if pid:
                    child.returncode = os.waitstatus_to_exitcode(status)
                    break
                if time.monotonic() > deadline:
                    child.kill()
                    raise TimeoutError(log)
                time.sleep(0.1)
            trace.seek(0)
            shutil.copyfileobj(trace, output)
    row = dict(fixture=fixture, rate=rate, mode=mode, limit=limit, peakKiB=usage.ru_maxrss,
               user=usage.ru_utime, system=usage.ru_stime)
    for line in log.read_text().splitlines():
        if line.startswith("METRIC "):
            row.update(field.split("=", 1) for field in line.split()[1:])
    print(log.stem, row.get("status"), row.get("wall"), row.get("executed"), row.get("window_supplyRests"), flush=True)
    if child.returncode != int(row.get("status") == "Error"):
        raise RuntimeError(log)
    if row.get("shared") != str(mode == "shared").lower():
        raise RuntimeError(log)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--fixtures", nargs="+", choices=FIXTURES, default=FIXTURES)
    parser.add_argument("--rates", nargs="+", type=int, choices=(50, 1), default=(50, 1))
    build = parser.add_mutually_exclusive_group()
    build.add_argument("--history", action="store_true", help="use prepared history probes")
    parser.add_argument("--modes", nargs="+", choices=("legacy", "shared"), default=("legacy", "shared"))
    build.add_argument("--trace", action="store_true", help="use separate investigative build")
    build.add_argument("--payload", action="store_true", help="use executable payload probes")
    args = parser.parse_args()
    binary_root = ROOT.with_name("phase7-trace") if args.trace else ROOT
    if args.history:
        binary_root = ROOT.with_name("phase7-history")
    if args.payload:
        binary_root = ROOT.with_name("phase7-payload")
    executable = binary_root / "bin/ngc_simulation_diagnostic"
    args.directory.mkdir(parents=True)
    with (args.directory / "sha256").open("x") as manifest:
        for path in [executable, *sorted(INPUTS.rglob("*"))]:
            if path.is_file():
                print(digest(path), path.relative_to(binary_root if path == executable else ROOT), file=manifest)
    with (args.directory / "results.csv").open("x") as stream:
        writer = None
        for rate in args.rates:
            for fixture in args.fixtures:
                for mode in args.modes:
                    row = run(args.directory, fixture, rate, mode, executable)
                    if not writer:
                        writer = csv.DictWriter(stream, fieldnames=row.keys(), lineterminator="\n")
                        writer.writeheader()
                    writer.writerow(row)
                    stream.flush()


if __name__ == "__main__":
    main()
