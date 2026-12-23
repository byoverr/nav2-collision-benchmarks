# Nav2 collision benchmarks

A common test bench for [Nav2 #6910](https://github.com/ros-navigation/navigation2/issues/6910).
Drop in a C++ checker and compare it with Nav2 and the bitmask on identical inputs.
The two experiments separate individual collision queries from the work that
MPPI actually requests after its own cost filters.

[Apple M4 report](results/m4-cff4049d/report.md) · [Raw measurements](results/m4-cff4049d/raw.csv) · [Downloadable HTML](results/m4-cff4049d/report.html)

## Quick start

From the repository root with Git and Docker installed, run a short correctness check.
The first build compiles Nav2 and can take several minutes.

```bash
./benchmark.sh smoke
```

Run `./benchmark.sh full` for measurements. Open **report.html** in the printed
output directory. Each run records the upstream Nav2 main SHA. For a pinned
revision, native builds and the timing protocol, see [Reproduction](docs/benchmark.md).

## Where to start

| I want to… | Start here |
|---|---|
| Add a collision checker | [Example](examples/identity.cpp) and [interface](include/checker.hpp) |
| Understand the reference | [Stock Nav2 checker](include/stock.hpp) |
| Follow the bitmask fast path | [Bitmask adapter](checkers/bitmask.cpp) and [algorithm notes](docs/benchmark.md#reading-the-bitmask-checker) |
| Change robot geometry, batch size or seeds | [Matrix](matrix.json) and [case generation](tools/matrix.py) |
| Add a scene | [Costmap generation](src/scenes.cpp) |
| Review what gets timed | [Direct queries](src/direct.cpp) and [MPPI CostCritic](src/critic.cpp) |
| Change the results table | [Summary](tools/summarize.py) and [HTML view](tools/html_report.py) |

## Add an algorithm

1. Copy [examples/identity.cpp](examples/identity.cpp) to `checkers/identity.cpp`.
2. Rename the file, class, returned name and factory. For `checkers/circle_tree.cpp`
   the factory is `bench::make_circle_tree()`. CMake discovers all checker files.
3. Implement the [interface](include/checker.hpp) and run the same command.

| Method | Inputs and lifetime |
|---|---|
| configure | Copy the polygon if needed. Build geometry once per case at the given metres per cell. |
| prepare | Refresh per batch. Treat the Nav2 costmap and distance field as read-only until the next prepare. |
| collision | World x and y in metres, yaw in radians. Return true for collision. Use Stock for uncertain poses. |

The field is Nav2's Euclidean distance transform, indexed **field(y, x)**, in
cells, already square-rooted. Obstacles have distance zero. It is computed from
lethal cells before inflation and provided to every checker. The standalone fixture
computes it separately from the inflation plugin to avoid changing upstream code.
This models an available field. It does not expose a new public API in Nav2.
If your method needs an exclusive EDT, include its cost once per map update.


Try the unchanged example first. It delegates every pose to stock Nav2, so it
should produce exactly the same decisions. Each file directly under `checkers/`
registers one method. Put private headers in a matching subdirectory.

```bash
cp examples/identity.cpp checkers/identity.cpp
./benchmark.sh smoke
```

## How a run works

[benchmark.sh](benchmark.sh) selects Nav2 and launches Docker.
[run.sh](run.sh) expands the matrix, builds the C++ executable and runs the tests.
[main.cpp](src/main.cpp) reads one case per line, selects the experiment and writes
the raw CSV. Both experiments [configure the same checkers](src/methods.cpp),
rotate their execution order and verify the results before reporting timings.
The summary validates completeness before the HTML report is generated.
