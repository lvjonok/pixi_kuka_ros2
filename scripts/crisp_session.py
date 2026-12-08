"""Print the cell's controllers, state, joints and pose; the options switch, --home moves.

    python scripts/crisp_session.py                                          # prints only
    python scripts/crisp_session.py --switch cartesian_impedance_controller  # REST -> ARMED
    python scripts/crisp_session.py --free-drive                             # REST -> free drive
    python scripts/crisp_session.py --switch joint_trajectory_controller     # ARMED -> REST
    python scripts/crisp_session.py --home                 # MOVES THE ARM to HOME_DEGREES
    python scripts/crisp_session.py --home --home-file F   # MOVES THE ARM to the joints in F
    python scripts/crisp_session.py --home --free-drive    # MOVES THE ARM to its home -> free drive
    python scripts/crisp_session.py --home --jitter 5      # MOVES THE ARM to within 5 deg a joint of its home

--free-drive sets config/free_drive.yaml on cartesian_impedance_controller and arms: no stiffness, a
little damping, the arm moved by hand. Every switch to REST sets controllers.yaml's values back.
--home runs in T1 with the enabling switch held. From ARMED it goes to REST first, then sends
joint_trajectory_controller one point at the home, waits for its result, and prints the error left.
The arm stays at REST on the home; with --free-drive, free drive follows. Ctrl-C stops the move, and
the arm stays at REST there. F is a file of scripts/capture_home.py: joint_names and position in
radians. --jitter DEG adds to each joint of the home a random offset in [-DEG, DEG], clamped to the
joint's limit.
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from kuka_crisp import (
    HOME_DEGREES,
    HOME_SPEED_DEG_S,
    HOME_TOLERANCE_DEG,
    JOINT_LIMITS_DEG,
    JOINTS,
    REST,
    controller_states,
    free_drive,
    full_state,
    home,
    safe_switch,
)
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState


def one_message(node: Node, message_type, topic: str):
    heard: list = []
    subscription = node.create_subscription(
        message_type, topic, heard.append, qos_profile_sensor_data
    )
    deadline = time.monotonic() + 10.0
    while not heard and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    name = subscription.topic_name
    node.destroy_subscription(subscription)
    if not heard:
        raise RuntimeError(f"no message on {name} within 10 s: is the stack up?")
    return heard[0]


def joint_positions(node: Node) -> np.ndarray:
    """The measured joints, degrees."""
    message = one_message(node, JointState, "joint_states")
    position = dict(zip(message.name, message.position))
    return np.rad2deg([position[joint] for joint in JOINTS])


def show_active(node: Node) -> None:
    states = controller_states(node)
    for name, state in sorted(states.items()):
        if state == "active":
            print(f"  ACTIVE   {name}")
    print(f"cell: {full_state(node, states)}")


def run(node: Node, args: argparse.Namespace, home_degrees: list[float]) -> int:
    states = controller_states(node)
    print("controllers:")
    for name, state in sorted(states.items()):
        print(f"    {'ACTIVE  ' if state == 'active' else f'{state:<8}'} {name}")
    state = full_state(node, states)
    print(f"\ncell: {state}")

    degrees = joint_positions(node)
    print("\njoint positions [deg]:", np.array2string(degrees, precision=1))
    print("home target     [deg]:", np.array2string(np.asarray(home_degrees), precision=1))
    print("delta from home [deg]:", np.array2string(degrees - home_degrees, precision=1))
    pose = one_message(node, PoseStamped, "current_pose").pose
    xyz = np.array([pose.position.x, pose.position.y, pose.position.z])
    print("\nEE position [m]:", np.array2string(xyz, precision=3))

    if args.switch:
        print(f"\nswitching to {args.switch} ...")
        safe_switch(node, args.switch)
        show_active(node)
    if args.home:
        if state != "REST":
            print(f"\nswitching to {REST} (REST)")
            safe_switch(node, REST)
        print("\nmoving to home. Keep the enabling switch held.")
        error = home(node, home_degrees, args.speed)
        print("error to home   [deg]:", np.array2string(error, precision=2))
        show_active(node)
        if np.max(np.abs(error)) > HOME_TOLERANCE_DEG:
            print(f"not within {HOME_TOLERANCE_DEG:g} deg of the home")
            return 1
    if args.free_drive:
        print("\nfree drive: config/free_drive.yaml, then ARMED ...")
        free_drive(node)
        show_active(node)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--home", action="store_true", help="MOVES THE ARM to the home joints")
    parser.add_argument(
        "--speed",
        type=float,
        default=HOME_SPEED_DEG_S,
        help=f"deg/s of the joint with the farthest to go (default {HOME_SPEED_DEG_S:g})",
    )
    parser.add_argument(
        "--home-file",
        type=Path,
        help="JSON with joint_names and position (rad): the --home target in place of HOME_DEGREES",
    )
    parser.add_argument(
        "--jitter",
        type=float,
        default=0.0,
        metavar="DEG",
        help="a uniform random offset in [-DEG, DEG] on each joint of the home (default 0)",
    )
    parser.add_argument(
        "--switch",
        metavar="CONTROLLER",
        help="cartesian_impedance_controller (ARMED) or joint_trajectory_controller (REST)",
    )
    parser.add_argument(
        "--free-drive",
        action="store_true",
        help="config/free_drive.yaml on cartesian_impedance_controller, then ARMED; from REST",
    )
    args = parser.parse_args()
    if args.switch and (args.home or args.free_drive):
        parser.error("--switch is a step of its own.")
    if args.speed <= 0.0:
        parser.error("--speed must be above 0.")
    if args.jitter and not args.home:
        parser.error("--jitter goes with --home.")

    home_degrees = list(HOME_DEGREES)
    if args.home_file is not None:
        captured = json.loads(args.home_file.expanduser().read_text())
        names = [name.removesuffix(".pos") for name in captured["joint_names"]]
        if names != JOINTS:
            parser.error(f"{args.home_file} names {names}, not {', '.join(JOINTS)}")
        home_degrees = [float(np.degrees(value)) for value in captured["position"]]
        print(f"home from {args.home_file}: {np.round(home_degrees, 2).tolist()} deg")
    if args.jitter:
        offset = np.random.default_rng().uniform(-args.jitter, args.jitter, len(JOINTS))
        limits = np.array(JOINT_LIMITS_DEG)
        home_degrees = np.clip(np.add(home_degrees, offset), -limits, limits).tolist()

    # rclpy's own handler would end the context that cancels the move. A background job of a shell
    # script starts with SIGINT ignored.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = rclpy.create_node("crisp_session", namespace="/lbr")
    try:
        return run(node, args, home_degrees)
    except (RuntimeError, ValueError) as why:
        print(f"\n{why}")
        return 1
    except KeyboardInterrupt:
        print("\nstopped")
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
