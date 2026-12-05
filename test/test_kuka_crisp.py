"""kuka_crisp's switch between REST, ARMED and GUIDED and its homing goal. No ROS graph."""

from __future__ import annotations

import kuka_crisp as kc
import numpy as np
import pytest
from rclpy.duration import Duration

REST = {
    kc.PASSTHROUGH: "active",
    kc.REST: "active",
    kc.ARMED: "inactive",
    kc.GUIDED: "inactive",
    "joint_state_broadcaster": "active",
}
ARMED = REST | {kc.REST: "inactive", kc.ARMED: "active"}
GUIDED = REST | {kc.REST: "inactive", kc.GUIDED: "active"}


def test_a_switch_activates_one_torque_controller_and_deactivates_the_other_at_once():
    assert kc.switch_request(REST, kc.ARMED) == ([kc.ARMED], [kc.REST])
    assert kc.switch_request(ARMED, kc.REST) == ([kc.REST], [kc.ARMED])
    assert kc.switch_request(REST, kc.GUIDED) == ([kc.GUIDED], [kc.REST])
    assert kc.switch_request(GUIDED, kc.REST) == ([kc.REST], [kc.GUIDED])


def test_armed_and_guided_pass_through_rest():
    with pytest.raises(RuntimeError, match=kc.REST):
        kc.switch_request(ARMED, kc.GUIDED)
    with pytest.raises(RuntimeError, match=kc.REST):
        kc.switch_request(GUIDED, kc.ARMED)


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


def test_only_the_three_torque_controllers_can_be_switched_to():
    with pytest.raises(ValueError):
        kc.switch_request(REST, "pose_broadcaster")


def test_the_cell_state_names_rest_armed_and_guided():
    assert kc.cell_state(REST) == "REST"
    assert kc.cell_state(ARMED) == "ARMED"
    assert kc.cell_state(GUIDED) == "GUIDED"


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
