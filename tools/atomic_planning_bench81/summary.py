"""Summarize reduced CSVs with pandas."""
from pathlib import Path
import sys
import pandas as pd

p = Path(sys.argv[1])
r, s, c = [pd.read_csv(p / (key + ".csv")) for key in ("rows", "samples", "controls")]
print("warmups", (r.action == "warm").sum())
for table in (r, s, c):
    table.drop(table[table.action == "warm"].index, inplace=True)
print("measured", len(r), "successful", (r.code == 0).sum())
print("nonzero", r.loc[r.code != 0, ["series", "index", "code"]])
r = r[r.code == 0].copy()
r.loc[r.target == "ipc", "executed"] = float("nan")
print("load", r.load.describe())
k = ["series", "name", "rate", "target", "action", "mode"]
def describe(table, keys, column, path):
    g = table.groupby(keys)[column]
    out = g.agg(["size", "min", "median", "max", "sum"])
    out["p95"] = g.quantile(.95, interpolation="higher")
    out.to_csv(p / (path + ".csv"))
describe(s, k + ["metric"], "ms", "distribution")
describe(s, ["series", "target", "action", "mode", "metric"], "ms", "pooled")
describe(c.melt(id_vars=k + ["index", "rep"]), k + ["variable"], "value", "latency")
r["residual"] = r.wall - r.executed / r.rate
r["blocksPerWall"] = r.blocks / r.wall
r["commitsPerSolveSecond"] = r.commits / r.solveSeconds
r["MiB"] = r.frontKiB / 1024
r["secondsPerWall"] = r.executed / r.wall
cols = "wall executed secondsPerWall residual blocksPerWall solves misses solveSeconds maxSolve commitsPerSolveSecond commits activations successors rests restarts obsolete stale recovery cancelN peakTickets pieces bytes commands messages chunksPeak MiB frontCPU peerKiB peerCPU".split()
r.groupby(k)[cols].agg(["mean", "min", "max"]).to_csv(p / "trials.csv")
wide = r.pivot(index=k[: - 1] + ["rep"], columns="mode", values="wall").dropna()
wide["delta"] = wide.current - wide.baseline
print("complete pairs", len(wide))
wide.to_csv(p / "paired.csv")
print("wall with means")
print(r.groupby(k)[["wall", "executed", "solveSeconds", "rests", "obsolete"]].mean().round(3).to_string())
