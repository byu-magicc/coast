# COAST: Corridor-Optimized Aerially-Safe Trajectories

[![PyPI](https://img.shields.io/pypi/v/coast-planner)](https://pypi.org/project/coast-planner/)
[![Python](https://img.shields.io/pypi/pyversions/coast-planner)](https://pypi.org/project/coast-planner/)
[![CI](https://github.com/byu-magicc/coast/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/byu-magicc/coast/actions/workflows/ci.yml)
[![arXiv](https://img.shields.io/badge/arXiv-2611.22447-b31b1b)](https://arxiv.org/abs/2611.22447)
[![License](https://img.shields.io/badge/license-BSD--3--Clause-blue)](https://github.com/byu-magicc/coast/blob/main/LICENSE)

<p align="center">
  <img src="https://raw.githubusercontent.com/byu-magicc/coast/main/docs/images/demo-plan-2d.png" alt="Top-down view of a COAST plan: four Safe Flight Corridors around two obstacles, with the trajectory coloured by speed from start to goal" width="49%">
  <img src="https://raw.githubusercontent.com/byu-magicc/coast/main/docs/images/demo-plan-3d.png" alt="3D view of the same COAST plan, showing the corridors as boxes and the obstacles as pillars" width="49%">
</p>

COAST is a real-time trajectory planner for multirotors flying through cluttered,
partially-unknown environments. Given a start state, a goal and LiDAR returns, it produces a
smooth, snap-minimised B-spline trajectory that is kept inside Safe Flight Corridors as a
**hard constraint**: fast enough to re-plan on board at 10 Hz.

Online planners usually trade one of these for the other: penalty-based methods are fast but
give no collision guarantee, while corridor-based methods are safe but slow. COAST keeps both:

- **Corridors as hard constraints, without integer variables.** An A\* front end over a
  three-state (free / occupied / unknown) voxel map builds a chain of rectangular-prism Safe
  Flight Corridors that resize to the local obstacles. The B-spline's convex-hull and
  finite-support properties keep the curve inside the corridors by construction.
- **Non-conservative kinodynamic limits.** Velocity and acceleration bounds are enforced on
  MINVO control points, which bound the curve far more tightly than B-spline control points.
- **Snap minimisation as one sparse QP.** A precomputed penalty matrix makes the objective
  quadratic in the control points, solved with OSQP.
- **Fast.** Median QP solve **0.32 ms** and mean end-to-end replan **3.1 ms** across 1,000
  randomised forests at 5% obstacle density (103,687 solves). In closed-loop ROSflight
  simulation, **zero** commanded setpoints violated the per-axis velocity or acceleration
  limits (Intel i7-7700; see the [COAST paper](https://arxiv.org/abs/2611.22447)).
- **C++17 library with Python bindings**, no ROS dependency, on Linux, macOS and Windows.

Known limitations, including the exceptions to corridor containment, are listed in
[docs/limitations.md](https://github.com/byu-magicc/coast/blob/main/docs/limitations.md).

## Architecture

<p align="center">
  <img src="https://raw.githubusercontent.com/byu-magicc/coast/main/docs/images/architecture.svg" alt="COAST architecture: inputs feed a voxel map, an A* and Safe Flight Corridor front end, then a minimum-snap QP with MINVO bounds, producing B-spline control points; the multirotor re-plans with each new scan" width="100%">
</p>

Each stage is described in [docs/how-it-works.md](https://github.com/byu-magicc/coast/blob/main/docs/how-it-works.md).
For slides and documents, a [PNG version](https://raw.githubusercontent.com/byu-magicc/coast/main/docs/images/architecture.png)
(2560 × 1380) is also available.

## Installation

```bash
pip install coast-planner            # Python 3.9–3.15 on Linux, macOS and Windows
pip install "coast-planner[viz]"     # optional: plotting with matplotlib
```

Prebuilt wheels are provided, so no compiler is needed. Installing into a virtual environment
is recommended:

| | Create | Activate |
|---|---|---|
| Linux / macOS | `python3 -m venv .venv` | `source .venv/bin/activate` |
| Windows (PowerShell) | `py -m venv .venv` | `.venv\Scripts\Activate.ps1` |

If PowerShell refuses to activate ("running scripts is disabled"), run
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` once and activate again. If you use
Anaconda, run `conda deactivate` first, so conda's `(base)` environment doesn't mix with the
venv. In a new terminal, activate the environment again before using COAST.

### Check that it works

```bash
coast-planner-demo
```

This opens plots of a free-space trajectory and of a planned path around two obstacles. If
plot windows can't open on your machine (for example, Python without Tcl/Tk, or a remote
session), the demo explains why and saves the plots as PNG files in `coast_demo_plots/`
instead. The planner itself works either way.

`coast-planner-demo --env hard` plans through a harder environment: three staggered rows of
pillars and then a window in a wall. You can also design your own environments as JSON files
to test the planner on; see
[Test environments](https://github.com/byu-magicc/coast/blob/main/docs/python.md#test-environments-and-the-demo).

### From source (to modify the code or run the examples)

Installing from the repository compiles the planner; `pip` downloads its dependencies (Eigen,
OSQP, pybind11, NumPy). The first install takes a few minutes.

#### 1. Prerequisites (one-time)

You need Python 3.9 or newer, git, and a C++17 compiler:

| OS | Install |
|---|---|
| Ubuntu / Debian | `sudo apt install build-essential git python3-dev python3-venv python3-tk` |
| macOS | `xcode-select --install` (Python 3 from [python.org](https://www.python.org/downloads/) or Homebrew) |
| Windows | [Visual Studio Build Tools](https://visualstudio.microsoft.com/visual-cpp-build-tools/) with the workload **"Desktop development with C++"**, [Git](https://git-scm.com/download/win), and Python from [python.org](https://www.python.org/downloads/) (keep the installer's default **"tcl/tk and IDLE"** option; plot windows need it) |

#### 2. Download and install

Linux / macOS:

```bash
git clone https://github.com/byu-magicc/coast.git
cd coast
python3 -m venv .venv
source .venv/bin/activate
pip install ".[viz]"
```

Windows (PowerShell):

```powershell
git clone https://github.com/byu-magicc/coast.git
cd coast
py -m venv .venv
.venv\Scripts\Activate.ps1
pip install ".[viz]"
```

The virtual-environment tips above (PowerShell, conda, new terminals) apply here too.

#### 3. Check that it works

Run `coast-planner-demo`, as described above.

To modify the code, install in editable mode instead: `pip install -e ".[viz,test]"`. Python
edits then apply immediately; re-run it after changing C++. To use the C++ library directly
with CMake, see [docs/building.md](https://github.com/byu-magicc/coast/blob/main/docs/building.md).

## Example

Plan around an obstacle and plot the result. Coordinates are **NED** (x north, y east,
z down), so an altitude of 3 m is `z = -3`.

```python
from coast_planner import SparseVoxelGrid, ObstacleBox, FrontEndConfig, TrajectoryPlanner
from coast_planner.plot import plot_plan
import matplotlib.pyplot as plt

radius = 0.49                                        # vehicle radius (m)
grid = SparseVoxelGrid(resolution=0.5, inflation_radius=radius)
pillar = ObstacleBox(min=[4.5, -0.5, -7.0], max=[5.5, 0.5, 0.0])
grid.update_from_obstacles([pillar])                 # or grid.update_from_scan(origin, lidar_points)

cfg = FrontEndConfig(voxel_resolution=0.5, drone_physical_radius=radius, min_altitude=0.1)
planner = TrajectoryPlanner(cfg, grid, v_max=3.0, a_max=2.0)
result = planner.plan_mission(start_pos=[0, 0, -3], end_pos=[10, 0, -3])

print(result)                                        # success, corridors, timing
traj = result.sampler()                              # position / velocity / acceleration at any time t
plot_plan(result, obstacles=[pillar], goal=[10, 0, -3])
plt.show()
```

### Limits and operating envelope

- **Limits describe where the vehicle may go, not its centre.** `min_altitude`,
  `max_altitude` and the optional `map_bounds` geofence are kept clear by the whole vehicle: the
  planned position (the vehicle's centre, or wherever you measure position from) stays
  `drone_physical_radius` inside each one. COAST adds or subtracts the radius itself, so set
  the limits where the vehicle's surface may go. For example, with a 0.49 m radius,
  `max_altitude=6.0` keeps the centre at or below 5.51 m, and `min_altitude=0.1` keeps it at or
  above 0.59 m. All three are set on `FrontEndConfig`; altitudes are meters above ground
  (positive-up).
- **Start planning once the vehicle is airborne.** COAST plans flight through the air. Take
  off and land with a simple vertical move, and hand over to COAST in between. A start resting
  on the ground (altitude 0) is outside the region it plans in. The
  [ROSflight integration](https://github.com/byu-magicc/coast#use-with-ros-2-and-rosflight) does this: it flies straight up to the
  first waypoint's altitude, activates COAST for the mission, and descends straight down after
  the last waypoint. Vehicles with no ground to take off from, such as underwater vehicles,
  don't need this: set `min_altitude` below the operating region (negative values are allowed).

More examples, including the closed-form unconstrained solver, are in
[`python/examples/`](https://github.com/byu-magicc/coast/tree/main/python/examples)
and the [Python guide](https://github.com/byu-magicc/coast/blob/main/docs/python.md).

## Use with ROS 2 and ROSflight

For a complete flight stack (LiDAR processing, 10 Hz replanning, setpoint dispatch and
trajectory tracking), see the ROSflight integration used in the COAST paper's experiments:

- [COAST_roscopter](https://github.com/apd915/COAST_roscopter): the ROScopter multirotor
  autopilot running COAST for real-time obstacle avoidance
- [COAST_rosflight_ros_pkgs](https://github.com/apd915/COAST_rosflight_ros_pkgs): ROSflight
  packages with the simulated forest benchmark worlds and sensor setup

## Documentation

- [How COAST works](https://github.com/byu-magicc/coast/blob/main/docs/how-it-works.md): pipeline, corridor containment, coordinate conventions
- [Python guide](https://github.com/byu-magicc/coast/blob/main/docs/python.md) and [C++ guide](https://github.com/byu-magicc/coast/blob/main/docs/cpp.md): usage, API reference, integrating into your own system
- [Configuration](https://github.com/byu-magicc/coast/blob/main/docs/configuration.md): every `FrontEndConfig` parameter
- [Building and development](https://github.com/byu-magicc/coast/blob/main/docs/building.md): CMake options, tests, benchmarks
- [Gotchas and known limitations](https://github.com/byu-magicc/coast/blob/main/docs/limitations.md)
- [Changelog](https://github.com/byu-magicc/coast/blob/main/CHANGELOG.md)

## Running the tests

```bash
pip install -e ".[test]" && pytest python/tests          # Python
cmake -S cpp -B cpp/build && cmake --build cpp/build --config Release && ctest --test-dir cpp/build -C Release   # C++
```

## Contributing and support

Questions, bug reports and pull requests are welcome through
[GitHub issues](https://github.com/byu-magicc/coast/issues).

See [`CONTRIBUTING.md`](https://github.com/byu-magicc/coast/blob/main/CONTRIBUTING.md) for
development setup, conventions and where to ask for help. Participation is governed by the
[Code of Conduct](https://github.com/byu-magicc/coast/blob/main/CODE_OF_CONDUCT.md).

## Citing

If you use COAST in research, please cite the paper
([arXiv:2611.22447](https://arxiv.org/abs/2611.22447)):

```bibtex
@misc{pelaez2026coast,
  title         = {{COAST}: Safe Flight Corridor Planner for Fast and Robust Snap Minimized Trajectories},
  author        = {Pelaez, Alejandro and Beard, Randal W.},
  year          = {2026},
  eprint        = {2611.22447},
  archivePrefix = {arXiv},
  primaryClass  = {cs.RO},
  doi           = {10.48550/arXiv.2611.22447},
  url           = {https://arxiv.org/abs/2611.22447},
  note          = {Submitted to the 2027 American Control Conference}
}
```

Citation metadata for the software itself, with authors and ORCIDs, is in
[`CITATION.cff`](https://github.com/byu-magicc/coast/blob/main/CITATION.cff);
GitHub's **Cite this repository** button generates BibTeX and APA from it.

## License

BSD 3-Clause; see [`LICENSE`](https://github.com/byu-magicc/coast/blob/main/LICENSE).
Copyright (c) 2026, Brigham Young University. The Python wheels also contain compiled
third-party code (OSQP, Eigen, pybind11 and others); their licenses are listed in
[`licenses/`](https://github.com/byu-magicc/coast/tree/main/licenses).
