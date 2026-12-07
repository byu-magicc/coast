"""A successful plan keeps the drone radius clear of every obstacle.

Kept apart from test_scenarios.py, which skips itself as a whole when matplotlib is missing (as
it is in the wheel tests), so these run on every platform the wheels are built for.
"""

import contextlib
import os

import numpy as np
import pytest

from coast_planner import FrontEndConfig, ObstacleBox, SparseVoxelGrid, TrajectoryPlanner
from coast_planner.scenarios import box_clearance, load


@contextlib.contextmanager
def quiet():
    """The planner prints a progress banner; keep test output readable."""
    devnull, saved = os.open(os.devnull, os.O_WRONLY), os.dup(1)
    try:
        os.dup2(devnull, 1)
        yield
    finally:
        os.dup2(saved, 1)
        os.close(devnull)
        os.close(saved)


@pytest.mark.parametrize("voxel", [0.5, 0.25])
@pytest.mark.parametrize("name", ["simple", "hard"])
def test_plans_keep_drone_radius_clear(name, voxel):
    """Regression (#52): at the default and at a finer map resolution. Before the fix, the
    corridor repair merged segments through obstacle inflation (0.355 m clearance on `simple`
    at 0.25 m, contact on `hard` at 0.25 m)."""
    s = load(name)
    s.voxel_resolution = voxel
    s.config["max_solve_time_ms"] = 0.0  # no wall-clock budget: slow runners can't cut a solve
    with quiet():
        result, _ = s.plan()
    assert result.success
    tr = result.sampler()
    P = tr.sample(np.linspace(tr.start_time, tr.end_time, 3000))[:, :3]
    assert box_clearance(P, s.obstacles) >= s.drone_radius - 2e-3


@pytest.mark.parametrize("voxel", [0.5, 0.25])
def test_blocked_route_stops_short_of_the_obstacle(voxel):
    """Regression: a goal behind a wall the vehicle cannot cross. The hard search cannot reach
    it, so the soft-obstacle pass runs; the chain must stop before the wall. The smoother used
    to smooth the soft path in full -- through the wall -- whether or not it was adopted, so a
    "successful" plan ended inside the wall's inflation, 0.25 m from it at 0.5 m voxels."""
    r = 0.49
    wall = ObstacleBox([6.0, -40.0, -12.0], [6.5, 40.0, 0.0])  # taller than the ceiling
    grid = SparseVoxelGrid(resolution=voxel, inflation_radius=r)
    grid.update_from_obstacles([wall])
    cfg = FrontEndConfig(voxel_resolution=voxel, drone_physical_radius=r, min_altitude=0.1,
                         max_altitude=10.0, planning_horizon=0.0, max_solve_time_ms=0.0,
                         astar_max_time_ms=1e6)  # node budget only: deterministic
    with quiet():
        result = TrajectoryPlanner(cfg, grid, v_max=3.0, a_max=2.0).plan_mission(
            [0.0, 0.0, -2.5], [12.0, 0.0, -2.5])
    assert not result.reached_goal
    for c in result.corridors:
        assert not grid.is_occupied_inflated(c.secondary_position)
    if result.success:
        tr = result.sampler()
        P = tr.sample(np.linspace(tr.start_time, tr.end_time, 3000))[:, :3]
        assert box_clearance(P, [wall]) >= r - 2e-3
