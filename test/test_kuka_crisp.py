"""kuka_crisp's switch between REST and ARMED, free drive's parameters, the homing goal. No ROS."""

from __future__ import annotations

import kuka_crisp as kc
import numpy as np
import pytest
from rclpy.duration import Duration

REST = {
    kc.PASSTHROUGH: "active",
    kc.REST: "active",
    kc.ARMED: "inactive",
    "joint_state_broadcaster": "active",
}
ARMED = REST | {kc.REST: "inactive", kc.ARMED: "active"}


def test_a_switch_activates_one_torque_controller_and_deactivates_the_other_at_once():
    assert kc.switch_request(REST, kc.ARMED) == ([kc.ARMED], [kc.REST])
    assert kc.switch_request(ARMED, kc.REST) == ([kc.REST], [kc.ARMED])


def test_the_state_asked_for_needs_no_switch():
    assert kc.switch_request(REST, kc.REST) == ([], [])
    assert kc.switch_request(ARMED, kc.ARMED) == ([], [])


def test_with_neither_torque_controller_active_the_one_asked_for_comes_in():
    neither = REST | {kc.REST: "inactive"}
    assert kc.switch_request(neither, kc.REST) == ([kc.REST], [])
    assert kc.cell_state(neither).startswith("neither")


def test_without_the_passthrough_nothing_is_switched():
    with pytest.raises(RuntimeError, match=kc.PASSTHROUGH):
        kc.switch_request(REST | {kc.PASSTHROUGH: "inactive"}, kc.ARMED)


def test_only_the_two_torque_controllers_can_be_switched_to():
    with pytest.raises(ValueError):
        kc.switch_request(REST, "pose_broadcaster")


def test_the_cell_state_names_rest_and_armed():
    assert kc.cell_state(REST) == "REST"
    assert kc.cell_state(ARMED) == "ARMED"


def test_the_home_goal_is_one_point_timed_for_the_joint_with_the_farthest_to_go():
    start = np.deg2rad([0.0, 30.0, 0.0, -75.0, 0.0, 75.0, 0.0])
    goal = np.deg2rad([10.0, 20.0, -5.0, -90.0, 0.0, 60.0, 30.0])
    trajectory = kc.home_goal(start, goal, np.deg2rad(10.0)).trajectory

    assert trajectory.joint_names == kc.JOINTS
    (point,) = trajectory.points
    assert np.allclose(point.positions, goal)
    # A7 has the farthest to go, 30 deg. Positions only: the controller interpolates linearly.
    assert Duration.from_msg(point.time_from_start).nanoseconds == pytest.approx(3e9)
    assert not point.velocities and not point.accelerations


def test_a_home_past_a_joint_limit_is_refused():
    with pytest.raises(ValueError, match="lbr_A4"):
        kc.check_within_limits([0.0, 30.0, 0.0, -125.0, 0.0, 75.0, 0.0])


def test_every_free_drive_parameter_has_a_default_to_go_back_to():
    defaults, _ = kc.load_gains(kc.DEFAULT_GAINS)
    free, _ = kc.load_gains(kc.FREE_DRIVE_GAINS)
    assert free["task.k_pos_x"] == 0.0 and free["nullspace.stiffness"] == 0.0
    assert set(free) <= set(defaults)
    assert all(isinstance(defaults[name], float) for name in free)
