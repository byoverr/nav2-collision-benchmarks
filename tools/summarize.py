"""Validate completion against the expanded matrix, then summarize paired timings."""

import csv
import math
import sys
from collections import defaultdict
from pathlib import Path
from statistics import median

root = Path(sys.argv[1])
expected = set()
for line in (root / "cases.txt").read_text().splitlines():
    engine, scene, shape, n, batch, repeats, seed, res = line.split()[:8]
    for rep in range(int(repeats)):
        key = (engine, scene, shape, n, res, batch, seed, str(rep))
        if key in expected:
            raise ValueError(f"duplicate case {key}")
        expected.add(key)

groups = defaultdict(dict)
methods = set()
with (root / "raw.csv").open() as stream:
    for row in csv.DictReader(stream):
        key = tuple(
            row[k]
            for k in (
                "engine",
                "scene",
                "shape",
                "width",
                "resolution",
                "batch",
                "seed",
                "repeat",
            )
        )
        method = row["method"]
        if method in groups[key]:
            raise ValueError(f"duplicate result {key}")
        groups[key][method] = row
        methods.add(method)
if not groups or "stock" not in methods or set(groups) != expected:
    raise ValueError("incomplete matrix")
summary = defaultdict(list)
for key, samples in groups.items():
    if set(samples) != methods or any(
        len({r[k] for r in samples.values()}) != 1
        for k in ("hits", "calls", "edt_us", "area_m2")
    ):
        raise ValueError(f"inconsistent results {key}")
    summary[key[:-2]].append(samples)


def total(row):
    return float(row["prepare_us"]) + float(row["query_us"])


print("# Nav2 collision benchmark\n")
if (root / "revision.txt").exists():
    revision = (root / "revision.txt").read_text().strip()
    print(
        f"[Nav2 {revision[:10]}](https://github.com/ros-navigation/navigation2/tree/{revision})\n"
    )
print(
    f"{len(summary)} configurations, {len(groups)} matched batches, {len(methods)} methods. "
    "All recorded decisions and MPPI scores passed the reference checks.\n"
)
print(
    "Times in µs per batch. Total includes checker preparation and work, excluding geometry setup and shared EDT. "
    "Work is either a pose batch or one CostCritic score. Change is paired against stock, negative is faster. "
    "Calls count actual footprint queries. Hits count colliding poses or trajectories.\n"
)
for engine in ("critic", "direct"):
    print("##", "MPPI CostCritic" if engine == "critic" else "Direct footprint checks")
    print(
        "\n| Scene | Shape | m² | Grid side | m/cell | Batch | Method | Calls | Hits | Setup | EDT | Prep | Work | Total | p95 total | Change |"
    )
    print(
        "|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"
    )
    for key, batches in summary.items():
        if key[0] != engine:
            continue
        for name in sorted(methods, key=lambda m: (m != "stock", m)):
            rows = [b[name] for b in batches]
            values = sorted(map(total, rows))
            paired = median(total(b[name]) / total(b["stock"]) - 1 for b in batches)
            stats = [
                median(float(r[k]) for r in rows)
                for k in (
                    "calls",
                    "hits",
                    "setup_us",
                    "edt_us",
                    "prepare_us",
                    "query_us",
                )
            ]
            stats.extend([median(values), values[math.ceil(0.95 * len(values)) - 1]])
            print(
                "|",
                " | ".join(
                    [
                        *key[1:3],
                        rows[0]["area_m2"],
                        *key[3:],
                        name,
                        *(f"{x:.2f}" for x in stats),
                        f"{paired:+.1%}",
                    ]
                ),
                "|",
            )
    print()
