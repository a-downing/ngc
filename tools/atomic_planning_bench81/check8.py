"""Compare the collected oracle matrix to Phase 8 after atomic_planning_compare8.py."""
import csv
import math
import sys
from pathlib import Path


def matrix(path):
    with Path(path).open() as stream:
        data = list(csv.DictReader(stream))
    results = {(r["fixture"], r["rate"], r["mode"]): r for r in data}
    if len(data) != 32 or len(results) != 32:
        raise ValueError(path)
    return results


old = matrix("docs/atomic_planning_8_coverage.csv")
new = matrix(sys.argv[1])
for key, row in old.items():
    for field in "exit status error oracle expected hits through closures blocks order resumes velocity acceleration queued tickets fence".split():
        if row[field] != new[key][field]:
            raise ValueError((key, field))
    for axis in "xyzabc":
        if not math.isclose(float(row[axis]), float(new[key][axis]), rel_tol=0, abs_tol=1e-8):
            raise ValueError((key, axis))
print("32/32 matched frozen Phase 8 logical outcomes")
