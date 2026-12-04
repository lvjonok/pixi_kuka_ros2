"""This cell from Python: its controllers, the switch between REST and ARMED, and homing.

REST is fri_position_passthrough_controller with joint_impedance_controller, ARMED the passthrough
with cartesian_impedance_controller. The passthrough is always active: FRI takes a position every
cycle. Sunrise's joint stiffness is zero, so one of the two crisp controllers holds the arm at
every moment, and a switch activates one and deactivates the other in one STRICT request.
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

NS = "/lbr"
JOINTS = [f"lbr_A{i}" for i in range(1, 8)]

PASSTHROUGH = "fri_position_passthrough_controller"
REST = "joint_impedance_controller"
ARMED = "cartesian_impedance_controller"

# Every joint at least 45 deg from its limit; the all-zeros pose is singular.
HOME_DEGREES = [0.0, 30.0, 0.0, -75.0, 0.0, 75.0, 0.0]
# iiwa14 R820 axis limits.
JOINT_LIMITS_DEG = [170.0, 120.0, 170.0, 120.0, 170.0, 120.0, 175.0]
# lbr_fri_ros2's command guard ends the FRI session when a measured joint velocity passes the
# description's limit.
HOME_SPEED_DEG_S = 10.0
HOME_TOLERANCE_DEG = 1.0
HOME_SETTLE_S = 5.0
TARGET_RATE_HZ = 50.0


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
    """REST, ARMED, or what is active instead."""
    active = {name for name, state in states.items() if state == "active"}
    if PASSTHROUGH in active and REST in active:
        return "REST"
    if PASSTHROUGH in active and ARMED in active:
        return "ARMED"
    owners = sorted({PASSTHROUGH, REST, ARMED} & active)
    return f"neither REST nor ARMED (active: {', '.join(owners) or 'none of the three'})"


def switch_request(states: dict[str, str], controller: str) -> tuple[list[str], list[str]]:
    """(activate, deactivate) of the one switch that leaves ``controller`` holding the arm."""
    if controller not in (REST, ARMED):
        raise ValueError(f"{controller} is neither {REST} (REST) nor {ARMED} (ARMED)")
    active = {name for name, state in states.items() if state == "active"}
    if PASSTHROUGH not in active:
        raise RuntimeError(
            f"refusing to switch: {PASSTHROUGH} is not active, so nothing writes the FRI position. "
            f"Active: {sorted(active)}"
        )
    if controller in active:
        return [], []
    other = ARMED if controller == REST else REST
    return [controller], [other] if other in active else []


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
        timeout=rclpy.duration.Duration(seconds=10).to_msg(),
    )
    if not call(node, SwitchController, f"{NS}/controller_manager/switch_controller", request).ok:
        raise RuntimeError(f"STRICT switch failed: activate {activate}, deactivate {deactivate}")


def check_within_limits(degrees: list[float]) -> None:
    for joint, value, limit in zip(JOINTS, degrees, JOINT_LIMITS_DEG):
        if abs(value) > limit:
            raise ValueError(f"{joint} target {value:.1f} deg exceeds the +/-{limit:.0f} deg limit")


def ramp(
    start: np.ndarray, goal: np.ndarray, speed: float, t: float
) -> tuple[np.ndarray, np.ndarray]:
    """(position, velocity) at ``t`` seconds of a straight line from ``start`` to ``goal`` on
    which the joint with the farthest to go moves at ``speed``; ``goal`` and zero once there."""
    duration = float(np.max(np.abs(goal - start))) / speed
    if t >= duration:
        return goal, np.zeros_like(goal)
    velocity = (goal - start) / duration
    return start + velocity * t, velocity


def home(node: Node, degrees: list[float], speed_deg_s: float = HOME_SPEED_DEG_S) -> np.ndarray:
    """MOVES THE ARM: ramp crisp's joint target from the measured joints to ``degrees`` at REST, then
    hold it until every joint is within HOME_TOLERANCE_DEG or HOME_SETTLE_S pass. The arm stays at
    REST on that target. Returns the last error per joint, degrees."""
    check_within_limits(degrees)
    state = cell_state(controller_states(node))
    if state != "REST":
        raise RuntimeError(f"refusing to move: the cell is {state}, and homing runs at REST")

    topic = f"{NS}/target_joint"
    publisher = node.create_publisher(JointState, topic, 10)
    latest: dict[str, float] = {}
    subscription = node.create_subscription(
        JointState,
        f"{NS}/joint_states",
        lambda message: latest.update(zip(message.name, message.position)),
        qos_profile_sensor_data,
    )
    try:
        if node.count_publishers(topic) > 1:
            raise RuntimeError(
                f"refusing to move: another node publishes {topic}, and crisp ignores a target "
                "topic with more than one publisher"
            )
        deadline = time.monotonic() + 10.0
        while not set(JOINTS) <= latest.keys():
            if time.monotonic() > deadline:
                raise RuntimeError(f"no {NS}/joint_states within 10 s: is the stack up?")
            rclpy.spin_once(node, timeout_sec=0.1)

        def measured() -> np.ndarray:
            return np.array([latest[joint] for joint in JOINTS])

        start = measured()
        goal = np.deg2rad(degrees)
        speed = np.deg2rad(speed_deg_s)
        duration = float(np.max(np.abs(goal - start))) / speed
        print(
            f"largest joint delta {np.rad2deg(np.max(np.abs(goal - start))):.1f} deg, "
            f"ramp over {duration:.1f} s at {speed_deg_s:g} deg/s"
        )
        began = time.monotonic()
        tick = 0
        while True:
            t = time.monotonic() - began
            position, velocity = ramp(start, goal, speed, t)
            message = JointState(name=JOINTS, position=position.tolist(), velocity=velocity.tolist())
            message.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(message)
            error = np.rad2deg(measured() - goal)
            if t >= duration and (
                np.max(np.abs(error)) <= HOME_TOLERANCE_DEG or t >= duration + HOME_SETTLE_S
            ):
                return error
            tick += 1
            while (left := began + tick / TARGET_RATE_HZ - time.monotonic()) > 0:
                rclpy.spin_once(node, timeout_sec=left)
    finally:
        node.destroy_subscription(subscription)
        node.destroy_publisher(publisher)
