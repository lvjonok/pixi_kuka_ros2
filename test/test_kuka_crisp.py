"""kuka_crisp's switch between REST and ARMED and its homing ramp. No ROS graph."""

from __future__ import annotations

import kuka_crisp as kc
import numpy as np
import pytest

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
        kc.switch_request(REST, "joint_trajectory_controller")


def test_the_cell_state_names_rest_and_armed():
    assert kc.cell_state(REST) == "REST"
    assert kc.cell_state(ARMED) == "ARMED"


def test_the_ramp_runs_straight_at_the_speed_and_ends_on_the_goal():
    start = np.deg2rad([0.0, 30.0, 0.0, -75.0, 0.0, 75.0, 0.0])
    goal = np.deg2rad([10.0, 20.0, -5.0, -90.0, 0.0, 60.0, 30.0])
    speed = np.deg2rad(10.0)
    duration = 3.0  # A7 has the farthest to go, 30 deg
    times = np.arange(0.0, duration + 1.0, 0.02)
    positions = np.array([kc.ramp(start, goal, speed, t)[0] for t in times])

    steps = np.abs(np.diff(positions, axis=0)) / 0.02
    assert steps.max() <= speed + 1e-9
    assert np.allclose(kc.ramp(start, goal, speed, 0.0)[0], start)
    assert np.allclose(kc.ramp(start, goal, speed, duration / 2)[0], (start + goal) / 2)
    for t in (duration, duration + 0.5):
        position, velocity = kc.ramp(start, goal, speed, t)
        assert np.array_equal(position, goal)
        assert not velocity.any()
    _, velocity = kc.ramp(start, goal, speed, 1.0)
    assert np.allclose(velocity, (goal - start) / duration)


def test_a_home_where_the_arm_stands_is_reached_at_once():
    q = np.deg2rad(kc.HOME_DEGREES)
    position, velocity = kc.ramp(q, q, np.deg2rad(10.0), 0.0)
    assert np.array_equal(position, q)
    assert not velocity.any()


def test_a_home_past_a_joint_limit_is_refused():
    with pytest.raises(ValueError, match="lbr_A4"):
        kc.check_within_limits([0.0, 30.0, 0.0, -125.0, 0.0, 75.0, 0.0])
