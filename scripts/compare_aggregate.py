#!/usr/bin/env python3
"""Aggregate eval_metrics CSV rows into a per-config mean +/- std table.

Reads the results.csv produced by replay_eval.sh (one row per run, tagged with
config + run index) and prints, for each config, the mean +/- std of the key VIO
metrics, plus the % improvement of every other config over the first (baseline)
config. NaN rows (failed/diverged runs) are reported separately and excluded
from the statistics.

Usage:  compare_aggregate.py RESULTS.csv
"""

from __future__ import annotations

import csv
import math
import sys
from collections import defaultdict

METRICS = [
    ("ate_pos_rmse_m", "ATE pos RMSE (m)", "lower"),
    ("ate_ori_rmse_deg", "ATE ori RMSE (deg)", "lower"),
    ("rpe8_pos_m", "RPE @8m pos (m)", "lower"),
    ("rpe40_pos_m", "RPE @40m pos (m)", "lower"),
]


def fnum(x):
    try:
        v = float(x)
        return None if math.isnan(v) else v
    except (TypeError, ValueError):
        return None


def stats(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return float("nan"), float("nan"), 0
    n = len(vals)
    m = sum(vals) / n
    sd = (sum((v - m) ** 2 for v in vals) / n) ** 0.5 if n > 1 else 0.0
    return m, sd, n


def main() -> int:
    if len(sys.argv) < 2:
        print("usage: compare_aggregate.py RESULTS.csv", file=sys.stderr)
        return 2
    with open(sys.argv[1]) as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print("no rows in results CSV")
        return 1

    configs = []
    by = defaultdict(list)
    fails = defaultdict(int)
    for r in rows:
        c = r.get("config", "?")
        if c not in configs:
            configs.append(c)
        by[c].append(r)
        if fnum(r.get("ate_pos_rmse_m")) is None:
            fails[c] += 1

    label_w = 20
    col_w = max(18, max(len(c) for c in configs) + 3)
    header = "metric".ljust(label_w) + "".join(c.ljust(col_w) for c in configs)
    print(header)
    print("-" * len(header))
    agg = {}
    for key, label, _ in METRICS:
        line = label.ljust(label_w)
        for c in configs:
            m, sd, n = stats([fnum(r.get(key)) for r in by[c]])
            agg[(c, key)] = (m, sd, n)
            cell = "n/a" if n == 0 else f"{m:.3f} +/- {sd:.3f}"
            line += cell.ljust(col_w)
        print(line)
    line = "ok runs".ljust(label_w)
    for c in configs:
        ok = stats([fnum(r.get("ate_pos_rmse_m")) for r in by[c]])[2]
        line += f"{ok}/{len(by[c])}".ljust(col_w)
    print(line)

    if any(fails.values()):
        print("\nFailed/diverged runs (excluded from stats): "
              + ", ".join(f"{c}={fails[c]}" for c in configs if fails[c]))

    if len(configs) >= 2:
        base = configs[0]
        print(f"\nImprovement vs baseline '{base}'  (+ = better, - = worse):")
        for c in configs[1:]:
            parts = []
            for key, label, _ in METRICS:
                bm = agg[(base, key)][0]
                cm = agg[(c, key)][0]
                if bm and not math.isnan(bm) and not math.isnan(cm) and bm != 0:
                    parts.append(f"{label}: {100 * (bm - cm) / bm:+.1f}%")
            print(f"  {c}")
            for p in parts:
                print(f"      {p}")
    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
