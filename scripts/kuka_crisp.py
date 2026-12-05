"""This cell from Python: its controllers, the switch between REST, ARMED and GUIDED, and homing.

REST is fri_position_passthrough_controller with joint_trajectory_controller, ARMED the passthrough
with cartesian_impedance_controller, GUIDED the passthrough with free_drive_controller. The
passthrough is always active: FRI takes a position every cycle. Sunrise's joint stiffness is zero,
so one torque controller holds the arm at every moment, and a switch activates one and deactivates
the other in one STRICT request. ARMED and GUIDED are switched only to and from REST.
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

NS = "/lbr"
JOINTS = [f"lbr_A{i}" for i in range(1, 8)]

PASSTHROUGH = "fri_position_passthrough_controller"
REST = "joint_trajectory_controller"
ARMED = "cartesian_impedance_controller"
GUIDED = "free_drive_controller"
STATES = {REST: "REST", ARMED: "ARMED", GUIDED: "GUIDED"}

# Every joint at least 45 deg from its limit; the all-zeros pose is singular.
HOME_DEGREES = [0.0, 30.0, 0.0, -75.0, 0.0, 75.0, 0.0]
# iiwa14 R820 axis limits.
JOINT_LIMITS_DEG = [170.0, 120.0, 170.0, 120.0, 170.0, 120.0, 175.0]
# lbr_fri_ros2's command guard ends the FRI session when a measured joint velocity passes the
# description's limit.
HOME_SPEED_DEG_S = 10.0
HOME_TOLERANCE_DEG = 1.0
# Past the move's time: joint_trajectory_controller's goal_time is 5 s.
HOME_RESULT_MARGIN_S = 10.0


def call(node: Node, service_type, name: str, request, timeout_s: float = 10.0):
    """The answer of one service call."""
    client = node.create_client(service_type, name)
    try:
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise RuntimeError(f"{name} is not available: is the stack up?")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
        if not future.done():
            raise RuntimeError(f"{name} did not answer in {timeout_s:g} s")
        return future.result()
    finally:
        node.destroy_client(client)


def controller_states(node: Node) -> dict[str, str]:
    answer = call(
        node, ListControllers, f"{NS}/controller_manager/list_controllers", ListControllers.Request()
    )
    return {controller.name: controller.state for controller in answer.controller}


def cell_state(states: dict[str, str]) -> str:
    """REST, ARMED, GUIDED, or what is active instead."""
    active = {name for name, state in states.items() if state == "active"}
    owners = [controller for controller in STATES if controller in active]
    if PASSTHROUGH in active and len(owners) == 1:
        return STATES[owners[0]]
    shown = ", ".join(sorted({PASSTHROUGH, *STATES} & active)) or "none of the four"
    return f"neither REST, ARMED nor GUIDED (active: {shown})"


def switch_request(states: dict[str, str], controller: str) -> tuple[list[str], list[str]]:
    """(activate, deactivate) of the one switch that leaves ``controller`` holding the arm."""
    if controller not in STATES:
        named = ", ".join(f"{name} ({state})" for name, state in STATES.items())
        raise ValueError(f"{controller} is none of {named}")
    active = {name for name, state in states.items() if state == "active"}
    if PASSTHROUGH not in active:
        raise RuntimeError(
            f"refusing to switch: {PASSTHROUGH} is not active, so nothing writes the FRI position. "
            f"Active: {sorted(active)}"
        )
    if controller in active:
        return [], []
    others = [other for other in STATES if other in active]
    if {controller, *others} == {ARMED, GUIDED}:
        raise RuntimeError(
            f"refusing to switch from {STATES[others[0]]} to {STATES[controller]}: "
            f"switch to {REST} (REST) first"
        )
    return [controller], others


def safe_switch(node: Node, controller: str) -> None:
    """Make ``controller`` the one that holds the arm, in one STRICT switch."""
    activate, deactivate = switch_request(controller_states(node), controller)
    if not activate:
        print(f"{controller} is already active: nothing to switch")
        return
    request = SwitchController.Request(
        activate_controllers=activate,
        deactivate_controllers=deactivate,
        strictness=SwitchController.Request.STRICT,
        activate_asap=True,
        timeout=Duration(seconds=10).to_msg(),
    )
    if not call(node, SwitchController, f"{NS}/controller_manager/switch_controller", request).ok:
        raise RuntimeError(f"STRICT switch failed: activate {activate}, deactivate {deactivate}")


def check_within_limits(degrees: list[float]) -> None:
    for joint, value, limit in zip(JOINTS, degrees, JOINT_LIMITS_DEG):
        if abs(value) > limit:
            raise ValueError(f"{joint} target {value:.1f} deg exceeds the +/-{limit:.0f} deg limit")


def home_goal(start: np.ndarray, goal: np.ndarray, speed: float) -> FollowJointTrajectory.Goal:
    """One point at ``goal``, timed so that the joint with the farthest to go moves at ``speed``.
    It carries positions only, so the controller interpolates linearly from the measured joints."""
    duration = float(np.max(np.abs(goal - start))) / speed
    point = JointTrajectoryPoint(
        positions=goal.tolist(), time_from_start=Duration(seconds=duration).to_msg()
    )
    trajectory = JointTrajectory(joint_names=JOINTS, points=[point])
    return FollowJointTrajectory.Goal(trajectory=trajectory)


def home(node: Node, degrees: list[float], speed_deg_s: float = HOME_SPEED_DEG_S) -> np.ndarray:
    """MOVES THE ARM: send joint_trajectory_controller one point at ``degrees`` at REST and wait for
    its result. The arm stays at REST, held on the home or, after an aborted goal, where it stood.
    Returns the error per joint when the controller answers or the wait ends, degrees."""
    check_within_limits(degrees)
    state = cell_state(controller_states(node))
    if state != "REST":
        raise RuntimeError(f"refusing to move: the cell is {state}, and homing runs at REST")

    latest: dict[str, float] = {}
    subscription = node.create_subscription(
        JointState,
        f"{NS}/joint_states",
        lambda message: latest.update(zip(message.name, message.position)),
        qos_profile_sensor_data,
    )
    action = f"{NS}/{REST}/follow_joint_trajectory"
    client = ActionClient(node, FollowJointTrajectory, action)
    try:
        deadline = time.monotonic() + 10.0
        while not set(JOINTS) <= latest.keys():
            if time.monotonic() > deadline:
                raise RuntimeError(f"no {NS}/joint_states within 10 s: is the stack up?")
            rclpy.spin_once(node, timeout_sec=0.1)

        def measured() -> np.ndarray:
            return np.array([latest[joint] for joint in JOINTS])

        start = measured()
        goal = np.deg2rad(degrees)
        request = home_goal(start, goal, np.deg2rad(speed_deg_s))
        duration = Duration.from_msg(request.trajectory.points[0].time_from_start).nanoseconds / 1e9
        print(
            f"largest joint delta {np.rad2deg(np.max(np.abs(goal - start))):.1f} deg, "
            f"move over {duration:.1f} s at {speed_deg_s:g} deg/s"
        )
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f"{action} is not available: is {REST} loaded?")
        sent = client.send_goal_async(request)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
        if not sent.done() or not sent.result().accepted:
            raise RuntimeError(f"{REST} did not accept the goal")
        answer = sent.result().get_result_async()
        timeout = duration + HOME_RESULT_MARGIN_S
        rclpy.spin_until_future_complete(node, answer, timeout_sec=timeout)
        if answer.done():
            result = answer.result().result
            print(f"{REST}: {result.error_string or f'error code {result.error_code}'}")
        else:
            print(f"no result from {REST} within {timeout:.1f} s")
        return np.rad2deg(measured() - goal)
    finally:
        client.destroy()
        node.destroy_subscription(subscription)
