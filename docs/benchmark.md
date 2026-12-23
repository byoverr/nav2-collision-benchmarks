# Reproduction

With Docker running and Git installed, run from the checkout:

```bash
./benchmark.sh full
```

Use `./benchmark.sh smoke` for a smaller matrix. The first build compiles ROS 2 Rolling
dependencies and Nav2 from source. Each invocation resolves upstream **main** once
and builds that exact SHA. To repeat a run after main moves:

```bash
NAV2_REVISION=$(cat runs/REPLACE_WITH_RUN_NAME/revision.txt) ./benchmark.sh full
```

Each run creates a directory in `runs/`. Open **report.html** to filter by test,
scene, footprint, map, batch and algorithm. The directory also contains a Markdown
table, raw CSV, the input matrix, expanded cases, compiler and source fingerprints,
the Nav2 SHA and ROS logs. The container is removed on exit. Docker retains its
build cache and image. Use `REBUILD=1` to force a Docker build for the same SHA. The ROS Rolling package set is not pinned.

For a native build, source a Rolling workspace built through `nav2_mppi_controller`
with the same Nav2 checkout, Release, OpenMP off. Use a fresh build directory
when changing checkout. Python 3, CMake and a C++20 compiler are required.

```bash
NAV2_SRC=/path/to/navigation2 ./run.sh full
```

## Reading the bitmask checker

Start with [the adapter](../checkers/bitmask.cpp). Only a clear result from
[the prefilter](../checkers/bitmask/footprint_bitmask.hpp) skips Nav2. Every uncertain pose
goes through the original perimeter checker.

1. [Geometry](../checkers/bitmask/footprint_masks.hpp) groups poses by heading and subcell
   offset. Each mask contains all cells that Nav2's line iterator could visit
   for any pose in that group, including the closing edge.
2. [Map preparation](../checkers/bitmask/packed_costmap.hpp) packs blocked cells into words
   and combines successive rows into power-of-two ranges.
3. At query time a clear bounding box rules out collision. Otherwise the checker
   intersects the perimeter mask with the map. An overlap means **check exactly**,
   since a nearby pose in the same group may account for the overlap.

## What is measured

**Direct** uses Nav2 Costmap2D and the original perimeter checker
`footprintCostAtPose` on free/lethal grids. Poses have longitudinal offsets ±1.1 m,
lateral offsets ±0.17 m and heading variation ±0.32 rad. Passage and post positions
alternate by one cell to exercise updates. Every result must equal stock.

**MPPI CostCritic** uses Costmap2DROS, the Nav2 inflation plugin (radius 1 m,
scaling 3), and 56-step synthetic differential-drive rollouts, dt 0.05 s, stride 2.
The [adapter](../tools/adapter.py) generates a local copy of the selected Nav2
CostCritic, replacing its polygon call with the checker interface for candidates.
The stock timer calls the unmodified upstream critic. Stock call counts come
from a separate untimed pass through the adapter using the original checker.
Candidate timings include dispatch and counting. It keeps Nav2's centre-cost tests and early exits.
The unmodified linked CostCritic independently supplies the expected cost vector,
trajectory collision flags and failure flag. Any difference stops the run.
The map and trajectories are fixed within each case. This measures one critic,
not a full MPPI controller call or a Gazebo drive. Geometry and sensor histories
from different drives are not compared here.

## Matrix

Edit [matrix.json](../matrix.json) to change vertices in metres, passage headings in
degrees, clear widths in metres, seeds, repeats and batch sizes. Keep the
`diagonal`, `long` and `compact` keys used in the focused sweeps and smoke test.
New scene keys describe straight passages by default. The special fixtures
`wall`, `posts` and `corner` use [explicit geometry](../src/scenes.cpp).

| Parameter | Full profile |
|---|---|
| Scenes | Open, wall, corner, posts, straight passage, diagonal passage, tight and wide passages |
| Shapes | Offset rectangle, long rectangle, concave L, square, octagon. No padding. |
| Base map | 80 × 80, 5 cm cells. Three seeds, one warm-up and ten measured runs per seed. |
| Direct | 2,048 poses. Scaling up to 2,048 × 2,048 cells with fixed local geometry. |
| MPPI | 1,000 trajectories. The actual footprint call count can be zero. |
| Both | Additional 128 and 4,096 batches and 2.5 cm resolution in the same 4 m window. |

## Reading the results

Wall times are µs per batch on one thread. Order rotates each repetition.
Setup is one geometry build, copied to each repeat. EDT is shared across methods.
Prep is each checker's map refresh. Work is the query loop or one critic score.
Total is the median of prep + work. p95 is nearest rank over those totals.
Change is the median per-pair percentage difference from stock over seeds and
repeats. Negative is faster. Both shape area and vertex layout matter.
Hits count colliding poses in direct mode and colliding trajectories in MPPI.

Known-space maps and perimeter semantics only. The additional bitmask
[edge test](../tests/edges.cpp) covers changing origins, word boundaries, map edges
and both unknown-space policies. A passing test says nothing about filled polygons
or physical contact. The [earlier isolated CSV](../results/m4.csv) uses a different
schema and Nav2 revision (5417814). Keep it separate from current results.
