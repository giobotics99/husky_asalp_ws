#!/usr/bin/env python3
"""Summary of one or more critic_logger CSVs: one row per run, the numbers used to judge the SemanticCritic.

    python3 analyze_critics.py ~/asalp/logs/critics_*.csv            # table on screen
    python3 analyze_critics.py ~/asalp/logs/critics_*.csv --out summary.csv

Per run (only the cycles after the robot starts moving; the identical evaluations logged before the start are dropped):
  duration_s, path_m, v_mean   time, distance driven (sum of the x, y steps in odom) and mean speed
  cycles                       DWB control cycles
  active_pct                   % of cycles where the SemanticCritic penalised at least one candidate (sem_n_pos > 0)
  changed_pct, changed_n       % / number of cycles where, without the SemanticCritic, DWB would have sent another
                               command (changed = 1): the semantic term actually steered the robot
  sem_chosen_n                 cycles where the CHOSEN trajectory still crosses semantic cost (sem_chosen > 0)
  stop_s                       time spent with v < 0.02 m/s (freezes, rotations on the spot)
  grid_cells_med               median number of grid cells with cost > 0 (how much of the scene is "semantic")
  grid_age_med_ms, _p90        delay of the grid when it reached the logger (image stamp -> logger). It includes the
                               logger's own delay, so it is an upper bound of the age seen by the critic.
"""
import argparse
import csv
import math
import os
import statistics


def pct(a, b):
    return 100.0 * a / b if b else 0.0


def summarise(path):
    rows = [r for r in csv.DictReader(open(path)) if r.get("t")]
    if not rows:
        return None
    f = {k: [float(r[k]) for r in rows] for k in ("t", "x", "y", "v", "sem_chosen", "grid_cells", "grid_age_ms")}
    # drop the leading cycles logged before the robot moves (same pose)
    s = 0
    while s + 1 < len(rows) and math.hypot(f["x"][s + 1] - f["x"][0], f["y"][s + 1] - f["y"][0]) < 1e-3:
        s += 1
    idx = range(s, len(rows))
    n = len(idx)
    path_m = sum(math.hypot(f["x"][i] - f["x"][i - 1], f["y"][i] - f["y"][i - 1]) for i in list(idx)[1:])
    dur = f["t"][-1] - f["t"][s]
    stop = sum(f["t"][i] - f["t"][i - 1] for i in list(idx)[1:] if f["v"][i - 1] < 0.02)
    active = sum(1 for i in idx if int(rows[i]["sem_n_pos"]) > 0)
    changed = sum(int(rows[i]["changed"]) for i in idx)
    ages = sorted(f["grid_age_ms"][i] for i in idx if not math.isnan(f["grid_age_ms"][i]))
    return {
        "run": os.path.basename(path),
        "duration_s": round(dur, 1),
        "path_m": round(path_m, 2),
        "v_mean": round(path_m / dur, 3) if dur > 0 else 0.0,
        "cycles": n,
        "active_pct": round(pct(active, n), 1),
        "changed_pct": round(pct(changed, n), 1),
        "changed_n": changed,
        "sem_chosen_n": sum(1 for i in idx if f["sem_chosen"][i] > 0),
        "stop_s": round(stop, 1),
        "grid_cells_med": statistics.median(f["grid_cells"][i] for i in idx),
        "grid_age_med_ms": round(statistics.median(ages)) if ages else "",
        "grid_age_p90_ms": round(ages[int(0.9 * (len(ages) - 1))]) if ages else "",
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    res = [r for r in (summarise(p) for p in a.csv) if r]
    if not res:
        print("no data")
        return
    keys = list(res[0])
    w = [max(len(k), *(len(str(r[k])) for r in res)) for k in keys]
    print("  ".join(k.ljust(x) for k, x in zip(keys, w)))
    for r in res:
        print("  ".join(str(r[k]).ljust(x) for k, x in zip(keys, w)))
    if a.out:
        with open(os.path.expanduser(a.out), "w", newline="") as fo:
            wr = csv.DictWriter(fo, fieldnames=keys)
            wr.writeheader()
            wr.writerows(res)
        print(f"-> {a.out}")


if __name__ == "__main__":
    main()
