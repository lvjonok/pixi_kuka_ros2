"""One arm from Python: its controllers, the switch between REST and ARMED, free drive, homing.

Every function takes a node in the arm's namespace.

REST is fri_position_passthrough_controller with joint_trajectory_controller, ARMED the passthrough
with cartesian_impedance_controller. The passthrough is always active: FRI takes a position every
cycle. Sunrise's joint stiffness is zero, so one of the two torque controllers holds the arm at
every moment, and a switch activates one and deactivates the other in one STRICT request.

Free drive is ARMED with config/free_drive.yaml's parameters on cartesian_impedance_controller.
They are set at REST before arming, and every switch to REST sets controllers.yaml's values back
for the same keys.

The follower of a pair has a third state, FOLLOWING: the passthrough with joint_follow_controller.
"""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any

import numpy as np
import rclpy
import yaml
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = [f"lbr_A{i}" for i in range(1, 8)]

PASSTHROUGH = "fri_position_passthrough_controller"
REST = "joint_trajectory_controller"
ARMED = "cartesian_impedance_controller"
FOLLOWING = "joint_follow_controller"
# The controllers that hold the arm, one at a time, and the state each makes.
STATES = {REST: "REST", ARMED: "ARMED", FOLLOWING: "FOLLOWING"}
FREE_DRIVE = "ARMED, free drive"

CONFIG = Path(__file__).resolve().parent.parent / "config"
DEFAULT_GAINS = CONFIG / "controllers.yaml"
FREE_DRIVE_GAINS = CONFIG / "free_drive.yaml"

# Every joint at least 45 deg from its limit; the all-zeros pose is singular.
HOME_DEGREES = [0.0, 30.0, 0.0, -75.0, 0.0, 75.0, 0.0]
# iiwa14 R820 axis limits.
JOINT_LIMITS_DEG = [170.0, 120.0, 170.0, 120.0, 170.0, 120.0, 175.0]
# lbr_fri_ros2's command guard ends the FRI session when a measured joint velocity passes the
# description's limit.
HOME_SPEED_DEG_S = 10.0
# A hand on the tool holds the arm a few degrees off.
HOME_TOLERANCE_DEG = 5.0
# Past the move's time: joint_trajectory_controller's goal_time is 5 s.
HOME_RESULT_MARGIN_S = 10.0


def call(node: Node, service_type, name: str, request, timeout_s: float = 10.0):
    """The answer of one service call."""
    client = node.create_client(service_type, name)
    try:
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise RuntimeError(f"{client.srv_name} is not available: is the stack up?")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
        if not future.done():
            raise RuntimeError(f"{client.srv_name} did not answer in {timeout_s:g} s")
        return future.result()
    finally:
        node.destroy_client(client)


def controller_states(node: Node) -> dict[str, str]:
    answer = call(
        node, ListControllers, "controller_manager/list_controllers", ListControllers.Request()
    )
    return {controller.name: controller.state for controller in answer.controller}


def cell_state(states: dict[str, str]) -> str:
    """REST, ARMED, FOLLOWING, or what is active instead."""
    active = {name for name, state in states.items() if state == "active"}
    if PASSTHROUGH in active:
        for controller, state in STATES.items():
            if controller in active:
                return state
    owners = sorted({PASSTHROUGH, *STATES} & active)
    return f"not held (active: {', '.join(owners) or 'none of its controllers'})"


def switch_request(states: dict[str, str], controller: str) -> tuple[list[str], list[str]]:
    """(activate, deactivate) of the one switch that leaves ``controller`` holding the arm."""
    if controller not in STATES:
        raise ValueError(f"{controller} is none of {', '.join(STATES)}")
    active = {name for name, state in states.items() if state == "active"}
    if PASSTHROUGH not in active:
        raise RuntimeError(
            f"refusing to switch: {PASSTHROUGH} is not active, so nothing writes the FRI position. "
            f"Active: {sorted(active)}"
        )
    if controller in active:
        return [], []
    return [controller], [other for other in STATES if other in active]


def safe_switch(node: Node, controller: str) -> None:
    """Make ``controller`` the one that holds the arm, in one STRICT switch. At REST,
    cartesian_impedance_controller then takes controllers.yaml's values for the keys
    free_drive.yaml sets."""
    activate, deactivate = switch_request(controller_states(node), controller)
    if activate:
        request = SwitchController.Request(
            activate_controllers=activate,
            deactivate_controllers=deactivate,
            strictness=SwitchController.Request.STRICT,
            activate_asap=True,
            timeout=Duration(seconds=10).to_msg(),
        )
        service = "controller_manager/switch_controller"
        if not call(node, SwitchController, service, request).ok:
            raise RuntimeError(
                f"STRICT switch failed: activate {activate}, deactivate {deactivate}"
            )
    else:
        print(f"{controller} is already active: nothing to switch")
    if controller == REST:
        defaults, _ = load_gains(DEFAULT_GAINS)
        set_gains(node, {name: defaults[name] for name in load_gains(FREE_DRIVE_GAINS)[0]})


def _flatten(tree: dict[str, Any], prefix: str = "") -> dict[str, Any]:
    out: dict[str, Any] = {}
    for key, value in tree.items():
        if isinstance(value, dict):
            out |= _flatten(value, f"{prefix}{key}.")
        else:
            out[f"{prefix}{key}"] = value
    return out


def load_gains(path: Path) -> tuple[dict[str, Any], dict[str, Any]]:
    """``(parameters, replay options)`` of cartesian_impedance_controller in a ros2-param-load
    file: the file's only block, or the one named for the controller. Nested keys are joined
    with dots."""
    doc = yaml.safe_load(Path(path).expanduser().read_text())
    (node,) = [block for name, block in doc.items() if len(doc) == 1 or name.endswith(ARMED)]
    return _flatten(node["ros__parameters"]), node.get("replay") or {}


def parameters_request(gains: dict[str, float]) -> SetParameters.Request:
    double = ParameterType.PARAMETER_DOUBLE
    return SetParameters.Request(
        parameters=[
            Parameter(name=name, value=ParameterValue(type=double, double_value=float(value)))
            for name, value in gains.items()
        ]
    )


def set_gains(node: Node, gains: dict[str, float]) -> None:
    request = parameters_request(gains)
    answer = call(node, SetParameters, f"{ARMED}/set_parameters", request)
    params, results = request.parameters, answer.results
    if refused := [(p.name, r.reason) for p, r in zip(params, results) if not r.successful]:
        raise RuntimeError(f"{ARMED} refused {refused}")


def full_state(node: Node, states: dict[str, str]) -> str:
    """cell_state, and FREE_DRIVE when ARMED with no task stiffness."""
    state = cell_state(states)
    if state != "ARMED":
        return state
    request = GetParameters.Request(names=["task.k_pos_x"])
    answer = call(node, GetParameters, f"{ARMED}/get_parameters", request)
    return FREE_DRIVE if answer.values[0].double_value == 0.0 else state


def free_drive(node: Node) -> None:
    """From REST: free_drive.yaml's parameters, then the switch to ARMED."""
    state = cell_state(controller_states(node))
    if state != "REST":
        raise RuntimeError(f"refusing free drive: the cell is {state}; it starts from REST")
    set_gains(node, load_gains(FREE_DRIVE_GAINS)[0])
    safe_switch(node, ARMED)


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
    Ctrl-C cancels the move.
    Returns the error per joint when the controller answers or the wait ends, degrees."""
    check_within_limits(degrees)
    state = cell_state(controller_states(node))
    if state != "REST":
        raise RuntimeError(f"refusing to move: the cell is {state}, and homing runs at REST")

    latest: dict[str, float] = {}
    subscription = node.create_subscription(
        JointState,
        "joint_states",
        lambda message: latest.update(zip(message.name, message.position)),
        qos_profile_sensor_data,
    )
    action = f"{REST}/follow_joint_trajectory"
    client = ActionClient(node, FollowJointTrajectory, action)
    try:
        deadline = time.monotonic() + 10.0
        while not set(JOINTS) <= latest.keys():
            if time.monotonic() > deadline:
                raise RuntimeError(f"no {subscription.topic_name} within 10 s: is the stack up?")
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
        try:
            rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
            if not sent.done() or not sent.result().accepted:
                raise RuntimeError(f"{REST} did not accept the goal")
            answer = sent.result().get_result_async()
            timeout = duration + HOME_RESULT_MARGIN_S
            rclpy.spin_until_future_complete(node, answer, timeout_sec=timeout)
        except KeyboardInterrupt:
            rclpy.spin_until_future_complete(node, sent, timeout_sec=2.0)
            if sent.done() and sent.result().accepted:
                cancelled = sent.result().cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancelled, timeout_sec=2.0)
            raise
        if answer.done():
            result = answer.result().result
            print(f"{REST}: {result.error_string or f'error code {result.error_code}'}")
        else:
            print(f"no result from {REST} within {timeout:.1f} s")
        return np.rad2deg(measured() - goal)
    finally:
        client.destroy()
        node.destroy_subscription(subscription)
