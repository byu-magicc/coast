# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). Until 1.0.0, minor versions may
include breaking changes; they are called out under **Changed** or **Removed**.

Each pull request adds its entry under **Unreleased**. Cutting a release turns that section
into a version (see [`RELEASING.md`](RELEASING.md)).

## [Unreleased]

### Changed

- README: the `pip install coast-planner` path is self-contained. *Check that it works*
  (`coast-planner-demo`) and the virtual-environment tips (PowerShell, conda) sit under it
  rather than inside the from-source steps, and in-page links that don't work on the PyPI page
  are replaced. (#62)

### Fixed

- Planned trajectories could pass inside the drone radius, or touch an obstacle. The corridor
  repair step merged path segments without checking line of sight, so it could replace two thin
  corridors with one zero-width corridor through an obstacle's inflation. Merges now require a
  clear line of sight. Over 150 random pillar fields, violations fell from 24 to 1 (0.5 m
  voxels) and 59 to 1 (0.25 m), with no obstacle contacts. Plans are refused more often in
  dense clutter as a result: in the offline forest benchmark at 15% density, 21 of 80 runs
  reach the goal instead of 27-28 (the same forests in repeated runs). The refused plans cut
  through inflation further ahead than the harness flies before replanning. (#52)
- When A* could not reach the goal, the plan could end inside an obstacle's inflation. The
  soft-obstacle fallback search is cut at its first blocked cell, but the smoother was handed
  the whole soft path, through the obstacle, and was handed it even when the fallback was not
  used. A goal behind a wall gave a "successful" plan that came 0.25 m from the wall (drone
  radius 0.49 m). In the offline forest benchmark (80 forests each at 10, 15 and 20% density)
  this was the source of the remaining collisions: 1 -> 0 at 15% with the corridor-repair fix
  already applied, and 4 -> 0 with `heat_from_inflated_boundary`. Worst-case planning time fell
  too (p90 of per-run maximum at 15%: 103 -> 80 ms).

## [0.1.0] - 2026-12-07

First public release of **COAST** (Corridor-Optimized Aerially-Safe Trajectories): a real-time
minimum-snap B-spline trajectory planner with Safe Flight Corridors, as a C++17 library and the
`coast-planner` Python package.

```bash
pip install coast-planner
```

Prebuilt wheels: CPython 3.9–3.15 on Linux (x86_64, aarch64), macOS (Intel, Apple Silicon)
and Windows (x86_64).

### Added

- **Demo environments** (`coast_planner.scenarios`): `coast-planner-demo --env NAME` plans
  through the built-in `simple` or `hard` environment, or a user-designed JSON file, all the
  way to the goal (no planning horizon). `--mode sfc|free|both` picks the
  corridor-constrained plan, the unconstrained solve or both; `--voxel` sets the map
  resolution; `--export FILE` writes an environment as editable JSON; `--verbose` shows the
  planner log. The demo reports planning time and classifies the result: exit status 1 when
  a successful plan comes too close to an obstacle or misses the goal (likely a bug), 2 when
  there is no trajectory (including optimiser refusals, which are not necessarily bugs).
  `plot_trajectory` gains `obstacles=`.
- `licenses/`: license texts and notices for the third-party code compiled into the wheels
  (OSQP, QDLDL, AMD, Eigen, pybind11, nanoflann), included in every wheel. The library is
  compiled with `EIGEN_MPL2_ONLY` as a guard against including any non-MPL2 Eigen code.
- Citation of the COAST paper (arXiv:2611.22447) in the README and as the preferred citation
  in `CITATION.cff`. (#1)
- **Wheel builds** (`.github/workflows/wheels.yml`, cibuildwheel): CPython 3.9–3.14 wheels for
  Linux (x86_64, aarch64), macOS (Intel, Apple Silicon) and Windows (x86_64), each tested in a
  clean environment, plus a tested sdist. Publishing to TestPyPI and PyPI through trusted
  publishing. (#30)
- **Unconstrained minimum-snap solvers** for clamped and natural uniform B-splines
  (`MinSnapEvalClamped`, `MinSnapEvalNatural`). The optimal control points are a closed-form
  linear map of the boundary states, `C = SE · Q`, so a free-space solve is one matrix product.
- **SFC-constrained mission planner** (`TrajectoryPlanner::plan_mission`):
  - a three-state (FREE / OCCUPIED / UNKNOWN) sparse voxel map (`SparseVoxelGrid`), raycast
    with Amanatides–Woo and accumulated across scans;
  - an A* front end in which unknown space is traversable at a cost, bounded by
    `planning_horizon`;
  - Safe Flight Corridors built along the smoothed path;
  - an OSQP minimum-snap QP with MINVO kinodynamic bounds and corridor containment through
    exclusive and bridge control-point pools;
  - whole-path time allocation, a time-stretch retry loop, and a wall-clock solve budget
    (`max_solve_time_ms`).
- **Header-only helpers:** `bspline_eval.hpp` (de Boor `TrajectorySampler`) and
  `trajectory_metrics.hpp` (duration, jerk RMS, control effort and related scores).
- **Safety net for release builds:** `eigen_safety.hpp` is force-included so Eigen bounds
  assertions throw instead of corrupting memory (`MIN_SNAP_EIGEN_SAFETY`, on by default).
- **Tools:** `minimal_planner_loop` example, stress sweep (`stress_planner`), QP-failure replay
  tools, and probes for walls and `v_max`.
- **Python package `coast_planner`** (pybind11), installable with `pip install`. It covers the
  unconstrained solvers, the voxel grid, `FrontEndConfig`, `TrajectoryPlanner`,
  `PlanningResult` (with its corridors) and `TrajectorySampler`. A test suite checks boundary
  states and minimum-snap optimality by evaluating the splines. (#2)
- **Optional plotting module `coast_planner.plot`** (`pip install "coast-planner[viz]"`):
  `plot_trajectory`, `plot_profiles` and `plot_plan` for trajectories, derivative profiles
  and plans with their corridors and obstacles. Python `Corridor` objects gain `vertices`.
  (#27)
- `coast-planner-demo` command, installed with the package: runs the plotting demo after a
  `pip install` without cloning the repository (the code moved to `coast_planner._demo`;
  `python/examples/plot_demo.py` still works).
- **Continuous integration** on Linux, macOS and Windows: C++ build, tests and example, plus
  `pip install` and pytest on Python 3.9 and 3.13. (#3, #7)
- **Dependency bundling:** Eigen 3.4.0, OSQP v1.0.0 and GoogleTest 1.15.2 are downloaded when
  not installed. `MIN_SNAP_BUNDLED_DEPS=ON` always downloads them, and pip builds use it, so
  the Python package needs only a compiler and git. (#7)
- BSD 3-Clause license.
- Contributing guide, code of conduct (Contributor Covenant 2.1), and issue and
  pull-request templates. (#24)
- `CITATION.cff` with authors and ORCIDs (GitHub's "Cite this repository" button; read by
  Zenodo for release DOIs), and a Citing section in the README. (#33)

- Release check: the Wheels workflow verifies that the tag, `pyproject.toml`, `CITATION.cff`
  and `CHANGELOG.md` agree on the version (and release date) before anything is published.

### Changed

- CI skips changes that touch only documentation (Markdown, `docs/`, `paper/`, `CITATION.cff`,
  license files, issue/PR templates); any other file still runs it in full. The Wheels
  workflow now also runs when `licenses/` changes, since those files ship in the wheels.
- **Documentation figures and repository links:** the README opens with top-down and 3D views
  of a demo plan and has an architecture diagram (`docs/images/architecture.svg`: required
  inputs, voxel map, front end, min-snap QP, output, the re-plan loop, the main tunable
  parameters and a QR code to the repository). Links, clone instructions, the `pyproject.toml`
  project URLs, `CITATION.cff` and the PyPI trusted-publisher setup in `RELEASING.md` now use
  the repository's new name, `byu-magicc/coast`.
- **No built-in map size.** `FrontEndConfig.map_bounds` is now an optional geofence, off by
  default (it was a 100 x 100 x 15 m placeholder centred on the origin). When set, both A* and
  the optimiser respect it; unset axes have no limit. The A* search box is sized from the
  planning horizon or, with no horizon, the start-to-goal distance (it was a fixed 60 m).
  Altitude limits come from `min_altitude` and `max_altitude` only: **there is no implicit
  7.5 m ceiling any more**, so set `max_altitude` if the vehicle must stay below a height. (#53)
- **Altitude limits and the geofence now bound the trajectory, not just the search.**
  `max_altitude` / `min_altitude` only limited A*'s path; the corridors around it extend past
  them, and the smoothed trajectory followed (200 random fields with a 6 m ceiling: 39 of 168
  trajectories went above it, worst 9.47 m; now none, with the same success rate). They are now
  planes on the control points too, added only where a corridor crosses them. (#57)
- **`min_altitude`, `max_altitude` and `map_bounds` now bound the vehicle, not its centre.**
  The planned position stays `drone_physical_radius` inside each limit; the radius is applied
  internally, so set the limits where the vehicle's surface may go. To keep an existing
  configuration's behaviour, subtract the radius from `min_altitude` (e.g.
  `radius + 0.1` becomes `0.1`) and add it to `max_altitude`. Limits that leave no room raise
  `ValueError` / `std::invalid_argument`. (#57)
- README: limits and operating envelope (the radius rule; plan once airborne, with vertical
  takeoff and landing handled outside the planner, as the ROSflight integration does). (#57)
- `coast-planner-demo` reports a goal outside the `map_bounds` geofence or the altitude limits
  as an invalid environment, and exits with 2 for invalid environment files and arguments
  (it exited with 1, the code for a likely planner bug). (#53)
- Copyright holder in `LICENSE` is Brigham Young University.
- `plot_demo.py` checks whether plot windows can open and, if not (Python without Tcl/Tk,
  no display), explains why and saves the plots as PNGs instead of failing or silently
  showing nothing. README prerequisites now list `python3-tk` (Ubuntu), the Tcl/Tk
  installer option (Windows), and `conda deactivate` before using the venv.
- README rewritten as a short overview: what COAST is, step-by-step installation from the
  repository for Linux, macOS and Windows, one example, and pointers to the ROSflight
  integration. The detailed material moved unchanged into `docs/` (how it works, Python and
  C++ guides, configuration, building and development, limitations).
- **Renamed the Python package to COAST's name:** install with `pip install coast-planner`,
  import as `coast_planner` (previously `min-snap` / `min_snap`, never published). The C++
  library target `min_snap_engine` and the `MIN_SNAP_*` CMake options are unchanged, so C++
  consumers such as roscopter are unaffected. (#32)
- Python packaging metadata for PyPI: SPDX license expression (BSD-3-Clause), keywords,
  classifiers and project URLs; `requires-python` raised to 3.9 (3.8 is end-of-life and was
  never tested). (#30)
- `TrajectoryPlanner` takes a `std::shared_ptr<mapping::SparseVoxelGrid>` rather than a list
  of obstacle boxes. The Python bindings were rebuilt for this API. (#2)
- `optimize.cpp` includes `<osqp.h>` instead of `<osqp/osqp.h>`, so OSQP installed outside a
  default include path (or the bundled copy) works. (#7)
- README brought up to date: corrected defaults, Python API reference, cross-platform
  build commands, known limitations. (#8)

### Removed

- The original pure-Python prototype, the `data/` benchmark figures and `requirements.txt`
  are no longer on `main`. They are preserved on the `legacy/python-prototype` branch and
  the `prototype-archive` tag. The bindings benchmark moved to
  `python/examples/benchmark.py`. (#22)

### Fixed

- `coast-planner-demo` opens plot windows from a Python 3.13.0 virtual environment on Windows,
  where Tcl can't find its library ("Can't find a usable init.tcl"; fixed upstream in 3.13.1):
  it points Tcl at the base installation and retries. (#48; restored after #49 overwrote it,
  now with tests)
- The `map_bounds` geofence planes were applied in the optimiser's start-centred frame, so the
  geofence was centred on wherever the vehicle started rather than on the world origin
  (`map_bounds.z = 12` at a 3 m start altitude gave a 9 m ceiling, not 6 m). (#57)
- Natural splines relaxed "the last 6 rows" of each end pool as the map runway; with fewer
  geofence rows that relaxed corridor walls instead. It now relaxes exactly the geofence rows. (#57)
- The default CMake build no longer fails on machines without roscopter: `monte_carlo`, which
  needs a roscopter header, is skipped when that header is not found. (#3)
- Windows (MSVC) build: force-include with `/FI`, `_USE_MATH_DEFINES`, `/bigobj`, `/utf-8`,
  and missing `<chrono>` includes in two test files. (#7)
- Python bindings segfaulted on NumPy array arguments when built with pybind11 < 2.12, which
  predates NumPy 2; pybind11 ≥ 2.12 is now required. (#2)
- `TrajectoryPlanner` unit tests no longer depend on CI runner speed. (#25)
- The README documented `unknown_traversal_cost = 2.0`, a value that makes A* flood outward;
  the real default is 0.5. Also corrected `astar_max_nodes` (3000) and `planning_horizon`
  (12.0). (#8)
- README: the Ubuntu prerequisites now include `python3-dev`, without which `pip install`
  fails on a fresh install. (#46)

[Unreleased]: https://github.com/byu-magicc/coast/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/byu-magicc/coast/releases/tag/v0.1.0
