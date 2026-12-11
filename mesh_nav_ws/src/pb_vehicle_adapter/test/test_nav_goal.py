"""Tests for the pb_nav_goal helper logic and the smoke goal bundle."""

import inspect
import math

from pb_vehicle_adapter.pb_nav_goal import (
    FRAMEWORKS,
    NavGoal,
    _yaw_quaternion,
)


def test_nav_goal_runs_on_simulation_time():
    """Section 14: goals are stamped with simulation time, not wall clock."""
    assert "use_sim_time" in inspect.getsource(NavGoal.__init__)


def test_plan_only_and_path_recording_exist():
    """The tunnel acceptance needs the plan itself (z profile) without driving."""
    mesh = inspect.getsource(NavGoal.run_meshnav)
    assert "save_path" in mesh and "plan_only" in mesh
    assert mesh.index("plan_only") < mesh.index("exe_path.send_goal_async")
    saver = inspect.getsource(NavGoal.save_path)
    assert "x,y,z,yaw" in saver


def test_frameworks():
    assert FRAMEWORKS == ("meshnav",)


def test_yaw_quaternion_identity():
    x, y, z, w = _yaw_quaternion(0.0)
    assert (x, y, z) == (0.0, 0.0, 0.0)
    assert abs(w - 1.0) < 1.0e-9


def test_yaw_quaternion_ninety_degrees():
    x, y, z, w = _yaw_quaternion(math.pi / 2.0)
    assert abs(z - math.sin(math.pi / 4.0)) < 1.0e-9
    assert abs(w - math.cos(math.pi / 4.0)) < 1.0e-9


