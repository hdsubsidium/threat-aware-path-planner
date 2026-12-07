# threat-aware-path-planner

A small, self-contained C++20 route planner for a UAV-like vehicle crossing a
2-D map with circular threat zones and hard no-fly polygons. It implements
threat-weighted A* and RRT* as two independent planners, smooths both results
with line-of-sight shortcutting, and renders the map and routes to SVG.

The project is an **educational simulation**. The threat model is a synthetic
scalar field, the vehicle is a point, and nothing here is intended for real
navigation, mission planning or any operational use.

![Urban corridor scenario](docs/urban_corridor.svg)

## Features

- **Threat field with smooth falloff** — each circular zone peaks at its centre
  and fades to exactly zero at its radius, so paths can graze an outer edge
  without a discontinuous cost jump.
- **Hard no-fly polygons** — arbitrary simple polygons (including concave ones)
  are rasterized into the occupancy grid, with edge-crossing checks so thin
  walls cannot slip between cell centres.
- **Threat-weighted A\*** — 8-connected grid search over
  `length + weight * exposure`, with an admissible octile heuristic and no
  diagonal corner cutting.
- **RRT\*** — sampling-based alternative with best-parent selection, local
  rewiring, goal bias and deterministic seeding for reproducible demos.
- **Guarded path smoothing** — greedy line-of-sight shortcutting that must
  improve the weighted objective *and* keep exposure within 25 % of the
  sub-path it replaces.
- **Honest metrics** — path length, exposure integral, peak intensity and
  weighted cost for raw and smoothed paths.
- **SVG output** — threat gradients, hatched no-fly areas, both planners, a
  legend, metric grid and scale bar.
- **No third-party dependencies** — standard library only, with a small
  self-written test harness (47 test cases, 255 checks).
- **Make and CMake** builds; GitHub Actions CI runs `make test` on Ubuntu.

## How it works

### Threat model

For zone *i* with centre `c_i`, radius `R_i` and peak intensity `a_i`:

```
t_i(p) = 0.5 * a_i * (1 + cos(pi * |p - c_i| / R_i))   if |p - c_i| < R_i
         0                                             otherwise
```

The total field is the sum over all zones, `T(p) = Σ t_i(p)`. Exposure along a
path is the line integral of that field:

```
E(γ) = ∫_γ T(p) ds
```

and the planner minimizes the weighted objective

```
J(γ) = L(γ) + w * E(γ)
```

where `L` is path length and `w` is the scenario's `weight`. For one grid edge
the cost uses the mean intensity at its endpoints, `c(a,b) = |b-a| * (1 + w *
(T(a)+T(b))/2)`, which keeps the octile heuristic admissible because every edge
costs at least its Euclidean length.

A note on units: intensity is a dimensionless synthetic value, so exposure is
reported in intensity-metres. Peak intensity is reported separately, because a
brief crossing of a ring core and a long graze of its fringe can have similar
integrals but very different peaks.

### A\*

Standard best-first search with `f(n) = g(n) + h(n)`. The heuristic is the
octile distance,

```
h = max(dx, dy) + (sqrt(2) - 1) * min(dx, dy)
```

which is admissible for 8-connected movement with length-based costs. Diagonal
moves are rejected when either adjacent orthogonal cell is blocked, preventing
corner cutting. The scenario weight multiplies exposure in `g`, so a larger
weight buys a longer path with less time near threat centres.

### RRT\*

The alternative planner samples uniformly in the map bounds with a 5 % goal
bias, extends the nearest node by `step_size`, and checks the segment against the
occupancy grid. New nodes choose the cheapest collision-free parent inside the
rewire radius, then nearby nodes are rewired through the new node. A node within
`goal_connect_radius` of the goal that has a clear segment produces a candidate
goal cost; the cheapest candidate wins. Sampling uses a small xorshift64*
generator seeded from the scenario options, so a fixed seed reproduces a fixed
path.

RRT\* optimizes the same objective as A\*, but in continuous space. It can find
slightly shorter routes because it is not restricted to cell centres, at the
cost of being probabilistic and usually slower.

### Path smoothing

Smoothing walks the raw polyline and, from each anchor, tries to jump to the
farthest later vertex. A jump is accepted only if:

1. the straight segment is clear of every no-fly polygon and blocked cell;
2. its sampled cost is no worse than the sub-path it replaces; and
3. its sampled exposure is at most 1.25× the exposure of that sub-path.

The exposure of the candidate chord is integrated along the chord, not guessed
from its endpoints, so a shortcut across a threat ring is rejected even when
both endpoints sit in quiet air. Both guards together mean smoothing never
returns a path with a worse objective, and it cannot silently trade safety for
distance.

## Project structure

```
.
├── include/tapp/
│   ├── geometry.hpp      # Vec2, segments, polygons
│   ├── threat.hpp        # threat zones, no-fly areas, field queries
│   ├── grid_map.hpp      # occupancy grid and collision checks
│   ├── path.hpp          # path, metrics, edge cost
│   ├── astar.hpp         # A* planner
│   ├── rrtstar.hpp       # RRT* planner
│   ├── scenario.hpp      # text scenario loader
│   ├── smoothing.hpp     # shortcutting under guards
│   └── svg.hpp           # SVG renderer interface
├── src/                  # implementations + main.cpp (CLI)
├── tests/                # self-written harness and 47 test cases
├── examples/             # three text scenarios
├── docs/                 # generated SVG maps used by this README
├── .github/workflows/ci.yml
├── Makefile
├── CMakeLists.txt
└── LICENSE
```

## Build, run, test

Requires a C++20 compiler and `make`. No packages, no network.

```sh
make                 # builds build/tapp_cli
make test            # builds and runs build/tapp_tests
make test-sanitize   # rebuilds with ASan + UBSan and runs build/tapp_tests
make demo            # regenerates docs/*.svg from examples/
make clean
```

Run one scenario, optionally overriding the weight or the RRT\* budget:

```sh
./build/tapp_cli examples/twin_gap.txt
./build/tapp_cli examples/island_chain.txt --weight 6 --rrt-iters 20000 --seed 7
./build/tapp_cli examples/urban_corridor.txt --svg /tmp/urban.svg
```

CMake works as an alternative build:

```sh
cmake -S . -B build-cmake
cmake --build build-cmake -j
ctest --test-dir build-cmake --output-on-failure
```

## Sample output

Real output of `make demo` on macOS (arm64), first scenario. Timings vary by
machine; lengths and costs do not.

```
Scenario : examples/urban_corridor.txt
Grid     : 140 x 90 cells @ 1.00 m  (12600 cells, 528 blocked)
Start    : (6.00, 45.00)   goal (134.00, 45.00)
Threat   : 2 rings, 2 no-fly areas, weight 2.0

A*  (threat-weighted grid search)
  expanded 3512 nodes in 0.7 ms
  raw      length   148.5 m   exposure    1.10   peak  0.09   cost  150.67
  smoothed length   139.3 m   exposure    1.03   peak  0.07   cost  141.39   (-6.2% length, -6.5% exposure)

RRT* (5000 iterations, seed 1592594996)
  sampled 4811 nodes in 58.6 ms
  raw      length   139.2 m   exposure    1.13   peak  0.08   cost  141.46
  smoothed length   138.2 m   exposure    1.18   peak  0.08   cost  140.55   (-0.7% length, +3.8% exposure)

SVG      : docs/urban_corridor.svg
```

`make test` ends with:

```
47 test cases (0 failed), 255 checks, 0 failures
All tests passed.
```

### The other two scenarios

![Twin gap scenario](docs/twin_gap.svg)

In `twin_gap` the only opening is a 16 m corridor with a threat ring centred on
it. No detour is cheaper, so both planners cross the ring and report real
exposure (A\* raw: 8.26 intensity-metres, peak 0.60) instead of avoiding it.

![Island chain scenario](docs/island_chain.svg)

`island_chain` closes almost the whole map with two land masses and puts a ring
in the remaining strait, so the route has to accept exposure again while
threading the gap.

## Scenario format

Plain text, one directive per line, `#` starts a comment.

```
size 140 90            # grid width and height in cells
cell 1.0               # metres per cell
start 6 45             # start point, metres
goal 134 45            # goal point, metres
weight 2.0             # threat weight in the objective
rrt 5000               # optional RRT* iteration budget (default 4000)
threat 58 45 26 1.00   # x y radius peak
nofly block 74 55 88 55 88 70 74 70   # name then x y pairs
```

Start and goal must lie inside the grid and outside every no-fly polygon.
`size` dimensions and the `rrt` iteration budget are whole numbers; a
fractional value is rejected rather than truncated. Malformed files fail with a
`line N: ...` message rather than silently defaulting.

## Weight sensitivity

The weight is the main design knob. On `urban_corridor`, sweeping it moves A\*
from "cut straight through the ring" to "pay 2.5 m to stay outside it":

| weight | length (m) | exposure | peak | cost |
|-------:|-----------:|---------:|-----:|-----:|
| 0.5 | 140.2 | 12.75 | 0.53 | 146.56 |
| 1.0 | 146.8 |  2.27 | 0.11 | 149.08 |
| 2.0 | 148.5 |  1.10 | 0.09 | 150.67 |
| 4.0 | 151.0 |  0.00 | 0.00 | 150.95 |
| 8.0 | 151.0 |  0.00 | 0.00 | 150.95 |

Reproduce with:

```sh
for w in 0.5 1 2 4 8; do
  ./build/tapp_cli examples/urban_corridor.txt --weight "$w" --no-svg | grep '^  raw'
done
```

At `w = 4` the route already clears every ring, so larger weights change
nothing.

## Tests

The suite covers vector and segment math, concave polygon containment, the
cosine falloff (including an analytic integral check), grid rasterization of
thin walls, A\* optimality on open ground and detours around walls, both
planners' failure cases, RRT\* determinism, the smoothing guards, scenario
parsing errors and SVG escaping. Run it with `make test`; a non-zero exit code
means at least one check failed.

## Limitations and future work

- **2-D and static.** No altitude, terrain, wind, time dimension, moving
  obstacles or vehicle dynamics. Adding a layered 3-D grid or a Dubins/Reeds-
  Shepp path model would be the natural next step.
- **Additive threat only.** Overlapping rings compound; there is no occlusion,
  probability of detection or sensor model. A line-of-sight visibility check or
  a probabilistic exposure model would make the field more realistic.
- **Grid quantization.** Obstacles are inflated by up to one cell, and A\* is
  optimal only on the grid graph (and only with `heuristic_weight == 1`). Fine
  grids cost memory and time; a distance-field or any-angle planner would
  remove the staircase artifact.
- **Edge-cost approximation.** A\* uses endpoint-mean intensity per edge, which
  is accurate at 1 m cells but would under-sample a very sharp gradient. RRT\*
  edges are short by construction.
- **Greedy smoothing.** The shortcut pass is not globally optimal; it is fast,
  deterministic and bounded by the two guards.
- **Single query, single agent.** RRT\* is rebuilt per run, and there is no
  multi-agent deconfliction.
- **Not for operational use.** Synthetic threats, point vehicle, no certification
  or real-world validation.

## License

MIT — see [LICENSE](LICENSE). Copyright (c) 2026 Cem C.
