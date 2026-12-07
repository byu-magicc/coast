"""A successful plan keeps the drone radius clear of every obstacle.

Kept apart from test_scenarios.py, which skips itself as a whole when matplotlib is missing (as
it is in the wheel tests), so these run on every platform the wheels are built for.
"""

import contextlib
import os

import numpy as np
import pytest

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
